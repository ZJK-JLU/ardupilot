#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_ADRC_ENABLED

#include "AC_CustomControl_ADRC.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

// table of user settable parameters
const AP_Param::GroupInfo AC_CustomControl_ADRC::var_info[] = {
    // @Param: OUT_MAX_RP
    // @DisplayName: Custom rate-loop roll/pitch output limit
    // @Description: Maximum absolute normalized roll and pitch mixer command sent by the custom rate controller. Zero or negative uses the official attitude-controller maximum. Final output is always constrained to the official maximum.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("OUT_MAX_RP", 1, AC_CustomControl_ADRC, _out_max_rp, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX),

    // @Param: OUT_MAX_Y
    // @DisplayName: Custom rate-loop yaw output limit
    // @Description: Maximum absolute normalized yaw mixer command sent by the custom rate controller. Zero or negative uses the official attitude-controller maximum. Final output is always constrained to the official maximum.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("OUT_MAX_Y", 2, AC_CustomControl_ADRC, _out_max_yaw, AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX),

    // @Param: SPOOL_SCL
    // @DisplayName: Custom rate-loop spooling output scale
    // @Description: Output multiplier during SPOOLING_UP and SPOOLING_DOWN when CC3_OPTIONS bit 2 is enabled. Default zero keeps custom rate-loop output inhibited until THROTTLE_UNLIMITED.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("SPOOL_SCL", 3, AC_CustomControl_ADRC, _spool_output_scale, 0.0f),

    // @Param: OPTIONS
    // @DisplayName: Custom rate-loop controller options
    // @Description: Bit 2 allows active-controller update/output during spooling; output is scaled by CC3_SPOOL_SCL. Bit 4 enables active ADRC diagnostic logging. Bit 5 enables shadow ADRC diagnostic logging. Bits 0 and 1 are unused in this rate-loop-only backend.
    // @Bitmask: 2:RunWhileSpooling,4:LogADRC,5:LogShadowADRC
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 4, AC_CustomControl_ADRC, _options, 0),

    // @Param: USR1
    // @DisplayName: Custom rate-loop user parameter 1
    // @Description: General custom-controller parameter. The interface layer does not consume this value; use it inside run_user_controller().
    // @User: Advanced
    AP_GROUPINFO("USR1", 5, AC_CustomControl_ADRC, _user_param1, 0.0f),

    // @Param: USR2
    // @DisplayName: Custom rate-loop user parameter 2
    // @Description: General custom-controller parameter. The interface layer does not consume this value; use it inside run_user_controller().
    // @User: Advanced
    AP_GROUPINFO("USR2", 6, AC_CustomControl_ADRC, _user_param2, 0.0f),

    // @Param: USR3
    // @DisplayName: Custom rate-loop user parameter 3
    // @Description: General custom-controller parameter. The interface layer does not consume this value; use it inside run_user_controller().
    // @User: Advanced
    AP_GROUPINFO("USR3", 7, AC_CustomControl_ADRC, _user_param3, 0.0f),

    // @Param: RAT_RLL_WC
    // @DisplayName: ADRC roll axis control bandwidth(rad/s)
    // @User: Advanced

    // @Param: RAT_RLL_WO
    // @DisplayName: RAT_RLL first-order ESO bandwidth (rad/s)
    // @User: Advanced

    // @Param: RAT_RLL_B0
    // @DisplayName: ADRC roll axis control input gain
    // @User: Advanced

    // @Param: RAT_RLL_DELT
    // @DisplayName: ADRC roll axis control linear zone length
    // @User: Advanced

    // @Param: RAT_RLL_ORDR
    // @DisplayName: ADRC roll axis control model order
    // @User: Advanced

    // @Param: RAT_RLL_LM
    // @DisplayName: ADRC roll axis local output limit
    // @User: Advanced

    // @Param: RAT_RLL_FF
    // @DisplayName: ADRC roll axis rate feed-forward
    // @User: Advanced

    // @Param: RAT_RLL_DFF
    // @DisplayName: ADRC roll axis target derivative feed-forward
    // @User: Advanced

    // @Param: RAT_RLL_FLTT
    // @DisplayName: ADRC roll axis target filter frequency
    // @User: Advanced

    // @Param: RAT_RLL_FLTG
    // @DisplayName: ADRC roll axis gyro filter frequency
    // @User: Advanced

    // @Param: RAT_RLL_NFRQ
    // @DisplayName: ADRC roll axis gyro notch center frequency
    // @User: Advanced

    // @Param: RAT_RLL_NBW
    // @DisplayName: ADRC roll axis gyro notch bandwidth
    // @User: Advanced

    // @Param: RAT_RLL_SMAX
    // @DisplayName: ADRC roll axis output slew limit
    // @User: Advanced

    // @Param: RAT_RLL_AWLK
    // @DisplayName: ADRC roll axis anti-windup leak
    // @User: Advanced
    // @Param: RAT_RLL_TDR
    // @DisplayName: RAT_RLL second-order TD fst r
    // @User: Advanced
    // @Param: RAT_RLL_TDH0
    // @DisplayName: RAT_RLL second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: RAT_RLL_KP
    // @DisplayName: RAT_RLL second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: RAT_RLL_KD
    // @DisplayName: RAT_RLL second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: RAT_RLL_ALP1
    // @DisplayName: RAT_RLL second-order fal alpha1
    // @User: Advanced
    // @Param: RAT_RLL_ALP2
    // @DisplayName: RAT_RLL second-order fal alpha2
    // @User: Advanced
    // @Param: RAT_RLL_B1
    // @DisplayName: RAT_RLL independent second-order ESO beta1
    // @User: Advanced
    // @Param: RAT_RLL_B2
    // @DisplayName: RAT_RLL independent second-order ESO beta2
    // @User: Advanced
    // @Param: RAT_RLL_B3
    // @DisplayName: RAT_RLL independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_rate_roll_adrc, "RAT_RLL_", 8, AC_CustomControl_ADRC, AC_ADRC),

    // @Param: RAT_PIT_WC
    // @DisplayName: ADRC pitch axis control bandwidth(rad/s)
    // @User: Advanced

    // @Param: RAT_PIT_WO
    // @DisplayName: RAT_PIT first-order ESO bandwidth (rad/s)
    // @User: Advanced

    // @Param: RAT_PIT_B0
    // @DisplayName: ADRC pitch axis control input gain
    // @User: Advanced

    // @Param: RAT_PIT_DELT
    // @DisplayName: ADRC pitch axis control linear zone length
    // @User: Advanced

    // @Param: RAT_PIT_ORDR
    // @DisplayName: ADRC pitch axis control model order
    // @User: Advanced

    // @Param: RAT_PIT_LM
    // @DisplayName: ADRC pitch axis local output limit
    // @User: Advanced

    // @Param: RAT_PIT_FF
    // @DisplayName: ADRC pitch axis rate feed-forward
    // @User: Advanced

    // @Param: RAT_PIT_DFF
    // @DisplayName: ADRC pitch axis target derivative feed-forward
    // @User: Advanced

    // @Param: RAT_PIT_FLTT
    // @DisplayName: ADRC pitch axis target filter frequency
    // @User: Advanced

    // @Param: RAT_PIT_FLTG
    // @DisplayName: ADRC pitch axis gyro filter frequency
    // @User: Advanced

    // @Param: RAT_PIT_NFRQ
    // @DisplayName: ADRC pitch axis gyro notch center frequency
    // @User: Advanced

    // @Param: RAT_PIT_NBW
    // @DisplayName: ADRC pitch axis gyro notch bandwidth
    // @User: Advanced

    // @Param: RAT_PIT_SMAX
    // @DisplayName: ADRC pitch axis output slew limit
    // @User: Advanced

    // @Param: RAT_PIT_AWLK
    // @DisplayName: ADRC pitch axis anti-windup leak
    // @User: Advanced
    // @Param: RAT_PIT_TDR
    // @DisplayName: RAT_PIT second-order TD fst r
    // @User: Advanced
    // @Param: RAT_PIT_TDH0
    // @DisplayName: RAT_PIT second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: RAT_PIT_KP
    // @DisplayName: RAT_PIT second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: RAT_PIT_KD
    // @DisplayName: RAT_PIT second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: RAT_PIT_ALP1
    // @DisplayName: RAT_PIT second-order fal alpha1
    // @User: Advanced
    // @Param: RAT_PIT_ALP2
    // @DisplayName: RAT_PIT second-order fal alpha2
    // @User: Advanced
    // @Param: RAT_PIT_B1
    // @DisplayName: RAT_PIT independent second-order ESO beta1
    // @User: Advanced
    // @Param: RAT_PIT_B2
    // @DisplayName: RAT_PIT independent second-order ESO beta2
    // @User: Advanced
    // @Param: RAT_PIT_B3
    // @DisplayName: RAT_PIT independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_rate_pitch_adrc, "RAT_PIT_", 9, AC_CustomControl_ADRC, AC_ADRC),

    // @Param: RAT_YAW_WC
    // @DisplayName: ADRC yaw axis control bandwidth(rad/s)
    // @User: Advanced

    // @Param: RAT_YAW_WO
    // @DisplayName: RAT_YAW first-order ESO bandwidth (rad/s)
    // @User: Advanced

    // @Param: RAT_YAW_B0
    // @DisplayName: ADRC yaw axis control input gain
    // @User: Advanced

    // @Param: RAT_YAW_DELT
    // @DisplayName: ADRC yaw axis control linear zone length
    // @User: Advanced

    // @Param: RAT_YAW_ORDR
    // @DisplayName: ADRC yaw axis control model order
    // @User: Advanced

    // @Param: RAT_YAW_LM
    // @DisplayName: ADRC yaw axis local output limit
    // @User: Advanced

    // @Param: RAT_YAW_FF
    // @DisplayName: ADRC yaw axis rate feed-forward
    // @User: Advanced

    // @Param: RAT_YAW_DFF
    // @DisplayName: ADRC yaw axis target derivative feed-forward
    // @User: Advanced

    // @Param: RAT_YAW_FLTT
    // @DisplayName: ADRC yaw axis target filter frequency
    // @User: Advanced

    // @Param: RAT_YAW_FLTG
    // @DisplayName: ADRC yaw axis gyro filter frequency
    // @User: Advanced

    // @Param: RAT_YAW_NFRQ
    // @DisplayName: ADRC yaw axis gyro notch center frequency
    // @User: Advanced

    // @Param: RAT_YAW_NBW
    // @DisplayName: ADRC yaw axis gyro notch bandwidth
    // @User: Advanced

    // @Param: RAT_YAW_SMAX
    // @DisplayName: ADRC yaw axis output slew limit
    // @User: Advanced

    // @Param: RAT_YAW_AWLK
    // @DisplayName: ADRC yaw axis anti-windup leak
    // @User: Advanced
    // @Param: RAT_YAW_TDR
    // @DisplayName: RAT_YAW second-order TD fst r
    // @User: Advanced
    // @Param: RAT_YAW_TDH0
    // @DisplayName: RAT_YAW second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: RAT_YAW_KP
    // @DisplayName: RAT_YAW second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: RAT_YAW_KD
    // @DisplayName: RAT_YAW second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: RAT_YAW_ALP1
    // @DisplayName: RAT_YAW second-order fal alpha1
    // @User: Advanced
    // @Param: RAT_YAW_ALP2
    // @DisplayName: RAT_YAW second-order fal alpha2
    // @User: Advanced
    // @Param: RAT_YAW_B1
    // @DisplayName: RAT_YAW independent second-order ESO beta1
    // @User: Advanced
    // @Param: RAT_YAW_B2
    // @DisplayName: RAT_YAW independent second-order ESO beta2
    // @User: Advanced
    // @Param: RAT_YAW_B3
    // @DisplayName: RAT_YAW independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_rate_yaw_adrc, "RAT_YAW_", 10, AC_CustomControl_ADRC, AC_ADRC),

    // @Param: PIRO_COMP
    // @DisplayName: Custom ADRC piro compensation
    // @Description: First-order pair rotates legacy z2 states. Second-order pair rotates only equivalent residual disturbance offsets, not angular acceleration z2. Mixed orders are not rotated. Optional, not required for the SITL rotor model.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("PIRO_COMP", 11, AC_CustomControl_ADRC, _piro_comp_enabled, 0),

    // @Param: SW_TIME
    // @DisplayName: Custom ADRC switch blend time
    // @Description: Time in seconds used to blend between native Heli rate-controller output and ADRC output when enabling or disabling custom control in flight. Zero disables the time ramp.
    // @Range: 0 5
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("SW_TIME", 12, AC_CustomControl_ADRC, _switch_blend_time, 0.5f),

    // @Param: SHADOW
    // @DisplayName: Enable independent shadow ADRC
    // @Description: Runs a separate three-axis ADRC observer/controller for logging only. It never writes motor outputs or changes native PID state. Requires CC_TYPE=3 and a reboot after changing CC_TYPE.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("SHADOW", 13, AC_CustomControl_ADRC, _shadow_enabled, 0),

    // Independent shadow ADRC parameters. These are separate from RAT_RLL/PIT/YAW and
    // can be tuned without changing the active custom ADRC parameter set.
    // @Param: SHD_RLL_WC
    // @DisplayName: Shadow rll control bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_RLL_WO
    // @DisplayName: SHD_RLL first-order ESO bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_RLL_B0
    // @DisplayName: Shadow rll control input gain
    // @User: Advanced
    // @Param: SHD_RLL_DELT
    // @DisplayName: Shadow rll fal linear-zone length
    // @User: Advanced
    // @Param: SHD_RLL_ORDR
    // @DisplayName: Shadow rll model order
    // @User: Advanced
    // @Param: SHD_RLL_LM
    // @DisplayName: Shadow rll local output limit (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_RLL_FF
    // @DisplayName: Shadow rll rate feed-forward
    // @User: Advanced
    // @Param: SHD_RLL_DFF
    // @DisplayName: Shadow rll target derivative feed-forward
    // @User: Advanced
    // @Param: SHD_RLL_FLTT
    // @DisplayName: Shadow rll target low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_RLL_FLTG
    // @DisplayName: Shadow rll gyro low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_RLL_NFRQ
    // @DisplayName: Shadow rll gyro notch center frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_RLL_NBW
    // @DisplayName: Shadow rll gyro notch bandwidth
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_RLL_SMAX
    // @DisplayName: Shadow rll output slew parameter (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_RLL_AWLK
    // @DisplayName: Shadow rll ESO slow-state leak rate
    // @User: Advanced
    // @Param: SHD_RLL_TDR
    // @DisplayName: SHD_RLL second-order TD fst r
    // @User: Advanced
    // @Param: SHD_RLL_TDH0
    // @DisplayName: SHD_RLL second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: SHD_RLL_KP
    // @DisplayName: SHD_RLL second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: SHD_RLL_KD
    // @DisplayName: SHD_RLL second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: SHD_RLL_ALP1
    // @DisplayName: SHD_RLL second-order fal alpha1
    // @User: Advanced
    // @Param: SHD_RLL_ALP2
    // @DisplayName: SHD_RLL second-order fal alpha2
    // @User: Advanced
    // @Param: SHD_RLL_B1
    // @DisplayName: SHD_RLL independent second-order ESO beta1
    // @User: Advanced
    // @Param: SHD_RLL_B2
    // @DisplayName: SHD_RLL independent second-order ESO beta2
    // @User: Advanced
    // @Param: SHD_RLL_B3
    // @DisplayName: SHD_RLL independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_shadow_rate_roll_adrc, "SHD_RLL_", 14, AC_CustomControl_ADRC, AC_ADRC),
    // @Param: SHD_PIT_WC
    // @DisplayName: Shadow pit control bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_PIT_WO
    // @DisplayName: SHD_PIT first-order ESO bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_PIT_B0
    // @DisplayName: Shadow pit control input gain
    // @User: Advanced
    // @Param: SHD_PIT_DELT
    // @DisplayName: Shadow pit fal linear-zone length
    // @User: Advanced
    // @Param: SHD_PIT_ORDR
    // @DisplayName: Shadow pit model order
    // @User: Advanced
    // @Param: SHD_PIT_LM
    // @DisplayName: Shadow pit local output limit (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_PIT_FF
    // @DisplayName: Shadow pit rate feed-forward
    // @User: Advanced
    // @Param: SHD_PIT_DFF
    // @DisplayName: Shadow pit target derivative feed-forward
    // @User: Advanced
    // @Param: SHD_PIT_FLTT
    // @DisplayName: Shadow pit target low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_PIT_FLTG
    // @DisplayName: Shadow pit gyro low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_PIT_NFRQ
    // @DisplayName: Shadow pit gyro notch center frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_PIT_NBW
    // @DisplayName: Shadow pit gyro notch bandwidth
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_PIT_SMAX
    // @DisplayName: Shadow pit output slew parameter (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_PIT_AWLK
    // @DisplayName: Shadow pit ESO slow-state leak rate
    // @User: Advanced
    // @Param: SHD_PIT_TDR
    // @DisplayName: SHD_PIT second-order TD fst r
    // @User: Advanced
    // @Param: SHD_PIT_TDH0
    // @DisplayName: SHD_PIT second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: SHD_PIT_KP
    // @DisplayName: SHD_PIT second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: SHD_PIT_KD
    // @DisplayName: SHD_PIT second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: SHD_PIT_ALP1
    // @DisplayName: SHD_PIT second-order fal alpha1
    // @User: Advanced
    // @Param: SHD_PIT_ALP2
    // @DisplayName: SHD_PIT second-order fal alpha2
    // @User: Advanced
    // @Param: SHD_PIT_B1
    // @DisplayName: SHD_PIT independent second-order ESO beta1
    // @User: Advanced
    // @Param: SHD_PIT_B2
    // @DisplayName: SHD_PIT independent second-order ESO beta2
    // @User: Advanced
    // @Param: SHD_PIT_B3
    // @DisplayName: SHD_PIT independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_shadow_rate_pitch_adrc, "SHD_PIT_", 15, AC_CustomControl_ADRC, AC_ADRC),
    // @Param: SHD_YAW_WC
    // @DisplayName: Shadow yaw control bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_YAW_WO
    // @DisplayName: SHD_YAW first-order ESO bandwidth (rad/s)
    // @User: Advanced
    // @Param: SHD_YAW_B0
    // @DisplayName: Shadow yaw control input gain
    // @User: Advanced
    // @Param: SHD_YAW_DELT
    // @DisplayName: Shadow yaw fal linear-zone length
    // @User: Advanced
    // @Param: SHD_YAW_ORDR
    // @DisplayName: Shadow yaw model order
    // @User: Advanced
    // @Param: SHD_YAW_LM
    // @DisplayName: Shadow yaw local output limit (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_YAW_FF
    // @DisplayName: Shadow yaw rate feed-forward
    // @User: Advanced
    // @Param: SHD_YAW_DFF
    // @DisplayName: Shadow yaw target derivative feed-forward
    // @User: Advanced
    // @Param: SHD_YAW_FLTT
    // @DisplayName: Shadow yaw target low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_YAW_FLTG
    // @DisplayName: Shadow yaw gyro low-pass frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_YAW_NFRQ
    // @DisplayName: Shadow yaw gyro notch center frequency
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_YAW_NBW
    // @DisplayName: Shadow yaw gyro notch bandwidth
    // @Units: Hz
    // @User: Advanced
    // @Param: SHD_YAW_SMAX
    // @DisplayName: Shadow yaw output slew parameter (not applied in shadow)
    // @User: Advanced
    // @Param: SHD_YAW_AWLK
    // @DisplayName: Shadow yaw ESO slow-state leak rate
    // @User: Advanced
    // @Param: SHD_YAW_TDR
    // @DisplayName: SHD_YAW second-order TD fst r
    // @User: Advanced
    // @Param: SHD_YAW_TDH0
    // @DisplayName: SHD_YAW second-order TD fst h0 (seconds)
    // @User: Advanced
    // @Param: SHD_YAW_KP
    // @DisplayName: SHD_YAW second-order NLSEF Kp (direct output gain)
    // @User: Advanced
    // @Param: SHD_YAW_KD
    // @DisplayName: SHD_YAW second-order NLSEF Kd (direct output gain)
    // @User: Advanced
    // @Param: SHD_YAW_ALP1
    // @DisplayName: SHD_YAW second-order fal alpha1
    // @User: Advanced
    // @Param: SHD_YAW_ALP2
    // @DisplayName: SHD_YAW second-order fal alpha2
    // @User: Advanced
    // @Param: SHD_YAW_B1
    // @DisplayName: SHD_YAW independent second-order ESO beta1
    // @User: Advanced
    // @Param: SHD_YAW_B2
    // @DisplayName: SHD_YAW independent second-order ESO beta2
    // @User: Advanced
    // @Param: SHD_YAW_B3
    // @DisplayName: SHD_YAW independent second-order ESO beta3
    // @User: Advanced
    AP_SUBGROUPINFO(_shadow_rate_yaw_adrc, "SHD_YAW_", 16, AC_CustomControl_ADRC, AC_ADRC),
    // @Param: ESO_DLY
    // @DisplayName: Second-order roll/pitch observer command delay
    // @Description: Delay in milliseconds for previously selected normalized roll/pitch commands. Zero preserves the legacy current-command observer when RP_MODEL is disabled. Model mode requires a positive delay and sufficient history.
    // @Range: 0 100
    // @Units: ms
    // @User: Advanced
    AP_GROUPINFO("ESO_DLY", 17, AC_CustomControl_ADRC, _eso_delay_ms, 0.0f),

    // @Param: RP_MODEL
    // @DisplayName: Optional coupled conventional HELI SITL model
    // @Description: 0 legacy second-order ADRC; 1 uses the conventional ArduCopter 4.6.3 rotor model for the roll/pitch second-order pair. Not a generic real-aircraft model. Requires both active roll and pitch axes in ORDR=2.
    // @Values: 0:Legacy,1:Conventional HELI SITL
    // @User: Advanced
    AP_GROUPINFO("RP_MODEL", 18, AC_CustomControl_ADRC, _rp_model, 0),

    // @Param: RP_XRP
    // @DisplayName: Pitch input to roll model coefficient ratio
    // @Description: B_rp/B_rr. Only used with RP_MODEL=1.
    // @Range: -1 1
    // @User: Advanced
    AP_GROUPINFO("RP_XRP", 19, AC_CustomControl_ADRC, _rp_cross_rp, -0.34687f),

    // @Param: RP_XPR
    // @DisplayName: Roll input to pitch model coefficient ratio
    // @Description: B_pr/B_pp. Only used with RP_MODEL=1.
    // @Range: -1 1
    // @User: Advanced
    AP_GROUPINFO("RP_XPR", 20, AC_CustomControl_ADRC, _rp_cross_pr, 0.26994f),

    // @Param: RP_DCG
    // @DisplayName: Model residual disturbance compensation gain
    // @Description: Multiplier on -inverse(B)*z3. Independent ESO gains remain unchanged.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("RP_DCG", 21, AC_CustomControl_ADRC, _rp_dist_gain, 0.3f),

    // @Param: RP_DCL
    // @DisplayName: Model residual disturbance command limit
    // @Description: Maximum absolute normalized residual correction per axis. Zero disables residual compensation.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("RP_DCL", 22, AC_CustomControl_ADRC, _rp_dist_limit, 0.1f),

    AP_GROUPEND
};

// initialize in the constructor
AC_CustomControl_ADRC::AC_CustomControl_ADRC(AC_CustomControl& frontend, AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control, AP_Motors* motors, float dt) :
    AC_CustomControl_Backend(frontend, ahrs, att_control, motors, dt),
    _rate_roll_adrc(100.0f, dt),
    _rate_pitch_adrc(100.0f, dt),
    _rate_yaw_adrc(10.0f, dt),
    _shadow_rate_roll_adrc(100.0f, dt),
    _shadow_rate_pitch_adrc(100.0f, dt),
    _shadow_rate_yaw_adrc(10.0f, dt),
    _last_raw_out(NAN, NAN, NAN),
    _last_limited_out(NAN, NAN, NAN),
    _roll_debug{},
    _pitch_debug{},
    _yaw_debug{},
    _shadow_roll_debug{},
    _shadow_pitch_debug{},
    _shadow_yaw_debug{},
    _custom_blend(0.0f),
    _desired_enabled(false),
    _spool_inhibit_reset_done(false),
    _controller_has_run(false),
    _shadow_was_enabled(false),
    _shadow_spool_inhibit_reset_done(false)
{
    AP_Param::setup_object_defaults(this, var_info);
    _rate_roll_adrc.set_b0_default(100.0f);
    _rate_pitch_adrc.set_b0_default(100.0f);
    _rate_yaw_adrc.set_b0_default(10.0f);
    _shadow_rate_roll_adrc.set_b0_default(100.0f);
    _shadow_rate_pitch_adrc.set_b0_default(100.0f);
    _shadow_rate_yaw_adrc.set_b0_default(10.0f);
    reset_controller_state();
    reset_shadow_controller_state();
}

// update controller
// return normalized roll, pitch, yaw mixer input. NAN on an axis means "do not override official output".
Vector3f AC_CustomControl_ADRC::update(void)
{
    ControllerInput input;
    if (!build_controller_input(input)) {
        reset_controller_state();
        return no_override_output();
    }

    // Fuel helicopter safety: do not allow observer/integrator/adaptive-state buildup while the rotor
    // is shut down, idling, in a spooling transition, or before the Heli rotor has completed runup.
    if (is_spool_state_inhibited(input)) {
        reset_for_spool_inhibition();
        return no_override_output();
    }

    // If we were inhibited by a previous spool state, start the custom rate controller from a clean
    // state when the rotor reaches a state where custom rate output is allowed.
    if (_spool_inhibit_reset_done) {
        reset_controller_state();
        _spool_inhibit_reset_done = false;
    }

    input.custom_blend = update_custom_blend(input.dt_s);
    if (!_desired_enabled && input.custom_blend <= 0.0f) {
        reset_controller_state();
        return no_override_output();
    }

    ControllerOutput output;
    if (!run_user_controller(input, output)) {
        // Restart the blend if the delayed/model observer could not run.
        if (_eso_delay_ms.get() > 0.0f || rp_model_enabled()) {
            _custom_blend = 0.0f;
        }
        reset_controller_state();
        return no_override_output();
    }

    const Vector3f motor_out = finalize_output(input, output);
    log_adrc(input, output);
    return motor_out;
}

// Run the independent shadow observer after the active path (if any) has written
// its output. The shadow controller always evaluates all three axes, regardless of
// CC_AXIS_MASK, and its candidate output is used only for diagnostics.
void AC_CustomControl_ADRC::update_shadow(void)
{
    // The frontend calls this even with SHADOW=0 or native PID selected.
    // Read the old history in both paths; append the current actual command once.
    run_shadow_observer();
    record_rp_command();
}

void AC_CustomControl_ADRC::run_shadow_observer()
{
    if (!shadow_enabled()) {
        if (_shadow_was_enabled) {
            reset_shadow_controller_state();
        }
        _shadow_was_enabled = false;
        _shadow_spool_inhibit_reset_done = false;
        return;
    }

    if (!_shadow_was_enabled) {
        reset_shadow_controller_state();
        _shadow_was_enabled = true;
        _shadow_spool_inhibit_reset_done = false;
    }

    ControllerInput input;
    if (!build_controller_input(input)) {
        if (!_shadow_spool_inhibit_reset_done) {
            reset_shadow_controller_state();
        }
        _shadow_spool_inhibit_reset_done = true;
        return;
    }

    // Do not build observer state while the heli rotor is shut down, idling, spooling,
    // or below the Heli run-up authority threshold. This is observer initialization
    // hygiene, not an actuator-output restriction: the shadow path has no output path.
    if (is_shadow_state_inhibited(input)) {
        if (!_shadow_spool_inhibit_reset_done) {
            reset_shadow_controller_state();
        }
        _shadow_spool_inhibit_reset_done = true;
        return;
    }

    if (_shadow_spool_inhibit_reset_done) {
        reset_shadow_controller_state();
        _shadow_spool_inhibit_reset_done = false;
    }

    _shadow_rate_roll_adrc.set_dt(input.dt_s);
    _shadow_rate_pitch_adrc.set_dt(input.dt_s);
    _shadow_rate_yaw_adrc.set_dt(input.dt_s);

    // AC_CustomControl::update() clears this current-cycle vector before the active
    // path and motor_set() fills only axes actually overridden in this cycle. The
    // persistent last-applied vector remains untouched for the existing handover logic.
    const Vector3f custom_applied = _frontend.get_current_applied_motor_out();
    Vector3f actual_input = input.native_output_rpy;
    Vector3f custom_input_mask(0.0f, 0.0f, 0.0f);

    if (isfinite(custom_applied.x)) {
        actual_input.x = custom_applied.x;
        custom_input_mask.x = 1.0f;
    }
    if (isfinite(custom_applied.y)) {
        actual_input.y = custom_applied.y;
        custom_input_mask.y = 1.0f;
    }
    if (isfinite(custom_applied.z)) {
        actual_input.z = custom_applied.z;
        custom_input_mask.z = 1.0f;
    }

    Vector3f candidate_output(NAN, NAN, NAN);
    AC_ADRC::SecondOrderInput r_model, p_model;
    bool use_r = false, use_p = false;
    if (!prepare_rp_observer(input, _shadow_rate_roll_adrc, _shadow_rate_pitch_adrc,
                             true, true, r_model, p_model, use_r, use_p)) {
        reset_shadow_controller_state();
        return;
    }

    if (isfinite(actual_input.x)) {
        if (!_shadow_rate_roll_adrc.update_shadow(input.rate_target_body_radps.x,
                                                  input.gyro_latest_radps.x,
                                                  actual_input.x,
                                                  input.motor_roll_limited,
                                                  input.leaky_i_leak_rate,
                                                  candidate_output.x,
                                                  &_shadow_roll_debug, use_r ? &r_model : nullptr)) {
            _shadow_rate_roll_adrc.reset_eso(input.gyro_latest_radps.x);
            _shadow_rate_roll_adrc.reset_filter();
        }
    } else {
        _shadow_rate_roll_adrc.reset_eso(input.gyro_latest_radps.x);
        _shadow_rate_roll_adrc.reset_filter();
        _shadow_roll_debug = {};
    }

    if (isfinite(actual_input.y)) {
        if (!_shadow_rate_pitch_adrc.update_shadow(input.rate_target_body_radps.y,
                                                   input.gyro_latest_radps.y,
                                                   actual_input.y,
                                                   input.motor_pitch_limited,
                                                   input.leaky_i_leak_rate,
                                                   candidate_output.y,
                                                   &_shadow_pitch_debug, use_p ? &p_model : nullptr)) {
            _shadow_rate_pitch_adrc.reset_eso(input.gyro_latest_radps.y);
            _shadow_rate_pitch_adrc.reset_filter();
        }
    } else {
        _shadow_rate_pitch_adrc.reset_eso(input.gyro_latest_radps.y);
        _shadow_rate_pitch_adrc.reset_filter();
        _shadow_pitch_debug = {};
    }

    if (isfinite(actual_input.z)) {
        if (!_shadow_rate_yaw_adrc.update_shadow(input.rate_target_body_radps.z,
                                                 input.gyro_latest_radps.z,
                                                 actual_input.z,
                                                 input.motor_yaw_limited,
                                                 input.leaky_i_leak_rate,
                                                 candidate_output.z,
                                                 &_shadow_yaw_debug)) {
            _shadow_rate_yaw_adrc.reset_eso(input.gyro_latest_radps.z);
            _shadow_rate_yaw_adrc.reset_filter();
        }
    } else {
        _shadow_rate_yaw_adrc.reset_eso(input.gyro_latest_radps.z);
        _shadow_rate_yaw_adrc.reset_filter();
        _shadow_yaw_debug = {};
    }

    // Mirror the configured heli piro compensation on the shadow ESO states only.
    // It does not alter the native PID or the active ADRC instance.
    if (piro_comp_enabled() && _shadow_roll_debug.valid && _shadow_pitch_debug.valid) {
        rotate_rp_disturbance(_shadow_rate_roll_adrc, _shadow_rate_pitch_adrc, input.piro_cos, input.piro_sin);
    }

    log_shadow_adrc(input, actual_input, candidate_output, custom_input_mask);
}

void AC_CustomControl_ADRC::record_rp_command()
{
    if (_att_control == nullptr || (_eso_delay_ms.get() <= 0.0f && !rp_model_enabled())) {
        _rp_history_count = 0;
        _rp_history_last_us = 0;
        return;
    }
    const uint64_t now = AP_HAL::micros64();
    const float dt = is_positive(_dt) ? _dt : _att_control->get_dt();
    if (_rp_history_count > 0 && (now <= _rp_history_last_us ||
        float(now - _rp_history_last_us) > 2.5f * dt * 1.0e6f)) {
        _rp_history_count = 0;
    }
    _rp_history_last_us = now;
    const Vector3f native = _att_control->custom_rate_controller_native_output();
    const Vector3f selected = _frontend.get_current_applied_motor_out();
    const float r = isfinite(selected.x) ? selected.x : native.x;
    const float p = isfinite(selected.y) ? selected.y : native.y;
    if (!isfinite(r) || !isfinite(p)) {
        _rp_history_count = 0;
        return;
    }
    _rp_history[_rp_history_head] = {r, p};
    _rp_history_head = (_rp_history_head + 1U) % RP_HISTORY_SIZE;
    if (_rp_history_count < RP_HISTORY_SIZE) {
        _rp_history_count++;
    }
}

bool AC_CustomControl_ADRC::read_delayed_rp(float dt, float& roll, float& pitch) const
{
    const float delay_ms = _eso_delay_ms.get();
    if (!isfinite(delay_ms) || delay_ms <= 0.0f || delay_ms > 100.0f ||
        !isfinite(dt) || dt <= 0.0f) {
        return false;
    }
    // At the start of loop k, head-1 is u(k-1). Interpolate fractional
    // delays between committed samples; a positive sub-sample delay is
    // rounded up to one sample (the current output is not yet known).
    const uint64_t now = AP_HAL::micros64();
    if (_rp_history_count == 0 || now < _rp_history_last_us ||
        float(now - _rp_history_last_us) > 2.5f * dt * 1.0e6f) {
        return false;
    }
    const float lag = MAX(1.0f, delay_ms * 0.001f / dt);
    if (!isfinite(lag) || lag > float(RP_HISTORY_SIZE)) {
        return false;
    }
    const uint16_t low = uint16_t(floorf(lag));
    const float frac = lag - float(low);
    const uint16_t high = low + (frac > 1.0e-4f ? 1U : 0U);
    if (high > _rp_history_count || high > RP_HISTORY_SIZE) {
        return false;
    }
    const RPCommand& a = _rp_history[(_rp_history_head + RP_HISTORY_SIZE - low) % RP_HISTORY_SIZE];
    const RPCommand& b = _rp_history[(_rp_history_head + RP_HISTORY_SIZE - high) % RP_HISTORY_SIZE];
    roll = a.roll + frac * (b.roll - a.roll);
    pitch = a.pitch + frac * (b.pitch - a.pitch);
    return isfinite(roll) && isfinite(pitch);
}

bool AC_CustomControl_ADRC::prepare_rp_observer(const ControllerInput& input,
        const AC_ADRC& roll, const AC_ADRC& pitch, bool roll_enabled, bool pitch_enabled,
        AC_ADRC::SecondOrderInput& r, AC_ADRC::SecondOrderInput& p,
        bool& use_r, bool& use_p) const
{
    use_r = roll_enabled && roll.second_order_enabled();
    use_p = pitch_enabled && pitch.second_order_enabled();
    const float delay_ms = _eso_delay_ms.get();
    const int8_t mode = int8_t(_rp_model.get());
    if (!use_r && !use_p) {
        return true;
    }
    if (!isfinite(delay_ms) || delay_ms < 0.0f || delay_ms > 100.0f || (mode != 0 && mode != 1)) {
        return false;
    }
    // Model mode is defined only for a second-order pair. Refuse partial active use;
    // model-disabled delay-only operation may be used for either axis separately.
    // The hard-coded rotor model is for SITL only. Never activate it on hardware.
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    if (mode == 1) {
        return false;
    }
#endif
    if (mode == 1 && (!use_r || !use_p || delay_ms <= 0.0f)) {
        return false;
    }
    if (delay_ms == 0.0f) {
        use_r = use_p = false;
        return true;
    }
    float ur, up;
    if (!read_delayed_rp(input.dt_s, ur, up)) {
        return false;
    }
    const float br = roll.get_b0(), bp = pitch.get_b0();
    r.known_drive = br * ur;
    p.known_drive = bp * up;
    if (mode == 0) {
        return true;
    }
    // Conventional HELI (Copter-4.6.3) nominal model, body rates in rad/s.
    // From SIM_Helicopter.cpp update_rotor_dynamics() and conventional Lb1s/Ma1s.
    // H3-120 unsaturated cyclic mapping is approximately identity/7.2.
    // The ESO estimates the unmodelled remainder, rather than cancelling the
    // whole natural rotor stiffness and damping as if they were disturbances.
    constexpr float ar = 3588.6f, ap = 617.5f;
    constexpr float damping = 14.65588f, crp = 110.40926f, cpr = -3.379819f;
    const float xr = _rp_cross_rp.get(), xp = _rp_cross_pr.get();
    const float gain = _rp_dist_gain.get(), limit = _rp_dist_limit.get();
    if (!isfinite(br) || !isfinite(bp) || !is_positive(br) || !is_positive(bp) ||
        !isfinite(xr) || !isfinite(xp) || fabsf(xr) > 1.0f || fabsf(xp) > 1.0f ||
        !isfinite(gain) || gain < 0.0f || gain > 1.0f ||
        !isfinite(limit) || limit < 0.0f || limit > 1.0f) {
        return false;
    }
    const float b_rp = br * xr, b_pr = bp * xp;
    const float det = br * bp - b_rp * b_pr;
    if (!isfinite(det) || det < 0.1f * br * bp || det <= 0.0f) {
        return false;
    }
    r.model_based = p.model_based = true;
    // Snapshot both axes before either is updated: no axis-order dependence.
    r.known_drive += -ar * roll.get_z1() - damping * roll.get_z2() +
                     crp * pitch.get_z2() + b_rp * up;
    p.known_drive += -ap * pitch.get_z1() - damping * pitch.get_z2() +
                     cpr * roll.get_z2() + b_pr * ur;
    // Equilibrium feedforward F=-B^-1*A0, with the previous TD state (one sample old).
    // No cancellation of the natural plant poles. Additional FF/DFF remain optional.
    const float tr = ar * roll.get_td_v1(), tp = ap * pitch.get_td_v1();
    r.nominal_ff = (bp * tr - b_rp * tp) / det;
    p.nominal_ff = (br * tp - b_pr * tr) / det;
    // Coupled residual cancellation, attenuated and bounded in normalized command units.
    const float dr = roll.get_z3(), dp = pitch.get_z3();
    r.disturbance_output = constrain_float(-gain * (bp * dr - b_rp * dp) / det, -limit, limit);
    p.disturbance_output = constrain_float(-gain * (br * dp - b_pr * dr) / det, -limit, limit);
    return isfinite(r.known_drive) && isfinite(p.known_drive) &&
           isfinite(r.nominal_ff) && isfinite(p.nominal_ff) &&
           isfinite(r.disturbance_output) && isfinite(p.disturbance_output);
}

void AC_CustomControl_ADRC::rotate_rp_disturbance(AC_ADRC& roll, AC_ADRC& pitch, float c, float s) const
{
    const bool coupled = rp_model_enabled() && roll.second_order_enabled() && pitch.second_order_enabled();
    roll.rotate_slow_states_xy(pitch, c, s,
                               coupled ? roll.get_b0() * _rp_cross_rp.get() : 0.0f,
                               coupled ? pitch.get_b0() * _rp_cross_pr.get() : 0.0f);
}

bool AC_CustomControl_ADRC::build_controller_input(ControllerInput& input)
{
    if ((_ahrs == nullptr) || (_att_control == nullptr) || (_motors == nullptr)) {
        return false;
    }

    input.dt_s = is_positive(_dt) ? _dt : _att_control->get_dt();
    if (!is_positive(input.dt_s)) {
        return false;
    }

    input.axis_roll_enabled = _frontend.axis_enabled_roll();
    input.axis_pitch_enabled = _frontend.axis_enabled_pitch();
    input.axis_yaw_enabled = _frontend.axis_enabled_yaw();

    input.roll_pitch_output_limit = get_output_limit_rp();
    input.yaw_output_limit = get_output_limit_yaw();

    input.spool_state = _motors->get_spool_state();
    input.ground_or_idle = false;
    input.spool_transition = false;
    input.throttle_unlimited = false;

    switch (input.spool_state) {
        case AP_Motors::SpoolState::SHUT_DOWN:
        case AP_Motors::SpoolState::GROUND_IDLE:
            input.ground_or_idle = true;
            break;

        case AP_Motors::SpoolState::SPOOLING_UP:
        case AP_Motors::SpoolState::SPOOLING_DOWN:
            input.spool_transition = true;
            break;

        case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
            input.throttle_unlimited = true;
            break;
    }

    input.output_scale = input.spool_transition ? get_spool_output_scale() : 1.0f;

    // Use the vehicle-specific authority hook.  AC_AttitudeControl_Heli overrides this with
    // !AP_MotorsHeli::rotor_runup_complete(), matching the native Heli yaw-rate protection.
    input.low_control_authority = _att_control->custom_rate_controller_low_authority();

    const bool spool_state_allows_custom = input.throttle_unlimited ||
                                           (input.spool_transition && option_enabled(OPTION_RUN_WHILE_SPOOLING) && is_positive(input.output_scale));

    // Even if the public spool state would otherwise allow output, do not update ADRC ESO or override
    // motors until the vehicle-specific authority hook reports enough control authority.
    input.allow_controller_update = spool_state_allows_custom && !input.low_control_authority;
    input.allow_motor_output = spool_state_allows_custom && !input.low_control_authority;

    // Official native angle-loop output.  AC_AttitudeControl / AC_AttitudeControl_Heli has already
    // generated this value from target attitude, thrust-heading error, angle P/sqrt-controller,
    // acceleration limiting, feed-forward and Heli-specific input wrappers.  This backend must not
    // recompute attitude error or angle-loop rate demand when operating in rate-loop-only mode.
    input.rate_target_body_radps = _att_control->rate_bf_targets();

    // Latest angular-rate feedback.
    input.gyro_latest_radps = _ahrs->get_gyro_latest();

    // Native official output from AC_AttitudeControl_Heli::rate_controller_run().  During switching,
    // ADRC blends against this value and updates its ESO with the blended output that reaches motors.
    input.native_output_rpy = _att_control->custom_rate_controller_native_output();
    input.custom_blend = _custom_blend;
    input.leaky_i_leak_rate = _att_control->custom_rate_controller_rate_leak_rate();

    if (!isfinite(input.rate_target_body_radps.x) || !isfinite(input.rate_target_body_radps.y) || !isfinite(input.rate_target_body_radps.z) ||
        !isfinite(input.gyro_latest_radps.x) || !isfinite(input.gyro_latest_radps.y) || !isfinite(input.gyro_latest_radps.z)) {
        return false;
    }

    if ((input.custom_blend < 1.0f) &&
        ((input.axis_roll_enabled && !isfinite(input.native_output_rpy.x)) ||
         (input.axis_pitch_enabled && !isfinite(input.native_output_rpy.y)) ||
         (input.axis_yaw_enabled && !isfinite(input.native_output_rpy.z)))) {
        return false;
    }

    if (!isfinite(input.leaky_i_leak_rate) || (input.leaky_i_leak_rate < 0.0f)) {
        input.leaky_i_leak_rate = 0.0f;
    }

    // Custom rate-loop error.  This is available for logging and for future custom-rate-law changes.
    input.rate_error_body_radps = input.rate_target_body_radps - input.gyro_latest_radps;

    input.motor_roll_limited = _motors->limit.roll;
    input.motor_pitch_limited = _motors->limit.pitch;
    input.motor_yaw_limited = _motors->limit.yaw;

    // Piro-compensation interface for Heli roll/pitch slow states.
    input.piro_delta_angle_rad = -input.gyro_latest_radps.z * input.dt_s;
    input.piro_cos = cosf(input.piro_delta_angle_rad);
    input.piro_sin = sinf(input.piro_delta_angle_rad);
    if (!isfinite(input.piro_cos) || !isfinite(input.piro_sin)) {
        input.piro_delta_angle_rad = 0.0f;
        input.piro_cos = 1.0f;
        input.piro_sin = 0.0f;
    }

    return true;
}

// This is the only function that should contain the custom rate control law.
// The surrounding update path has already preserved the official angle loop, target generation,
// input shaping, thrust-vector priority, Heli spool-state protection, motor saturation flags and
// output limiting.
bool AC_CustomControl_ADRC::run_user_controller(const ControllerInput& input, ControllerOutput& output)
{
    output.normalized_rpy = no_override_output();

    if (!input.allow_controller_update || !input.allow_motor_output) {
        return true;
    }

    reset_axis_state_if_disabled(input);

    _rate_roll_adrc.set_dt(input.dt_s);
    _rate_pitch_adrc.set_dt(input.dt_s);
    _rate_yaw_adrc.set_dt(input.dt_s);

    bool valid = true;
    AC_ADRC::SecondOrderInput r_model, p_model;
    bool use_r = false, use_p = false;
    if (!prepare_rp_observer(input, _rate_roll_adrc, _rate_pitch_adrc,
                             input.axis_roll_enabled, input.axis_pitch_enabled,
                             r_model, p_model, use_r, use_p)) {
        // Invalid or unfilled history: return native output, never inject a false command.
        return false;
    }

    if (input.axis_roll_enabled) {
        valid &= _rate_roll_adrc.update_all(input.rate_target_body_radps.x,
                                            input.gyro_latest_radps.x,
                                            input.motor_roll_limited,
                                            input.roll_pitch_output_limit,
                                            input.output_scale,
                                            input.native_output_rpy.x,
                                            input.custom_blend,
                                            input.leaky_i_leak_rate,
                                            output.normalized_rpy.x,
                                            &_roll_debug, use_r ? &r_model : nullptr);
    }

    if (input.axis_pitch_enabled) {
        valid &= _rate_pitch_adrc.update_all(input.rate_target_body_radps.y,
                                             input.gyro_latest_radps.y,
                                             input.motor_pitch_limited,
                                             input.roll_pitch_output_limit,
                                             input.output_scale,
                                             input.native_output_rpy.y,
                                             input.custom_blend,
                                             input.leaky_i_leak_rate,
                                             output.normalized_rpy.y,
                                             &_pitch_debug, use_p ? &p_model : nullptr);
    }

    if (input.axis_yaw_enabled) {
        valid &= _rate_yaw_adrc.update_all(input.rate_target_body_radps.z,
                                           input.gyro_latest_radps.z,
                                           input.motor_yaw_limited,
                                           input.yaw_output_limit,
                                           input.output_scale,
                                           input.native_output_rpy.z,
                                           input.custom_blend,
                                           input.leaky_i_leak_rate,
                                           output.normalized_rpy.z,
                                           &_yaw_debug);
    }

    if (!valid) {
        return false;
    }

    if ((use_r || use_p) && option_enabled(OPTION_LOG_ADRC)) {
        float ur = NAN, up = NAN;
        if (read_delayed_rp(input.dt_s, ur, up)) {
            AP::logger().Write("CCDM", "TimeUS,UR,UP,DR,DP,FFR,FFP,CR,CP", "Qffffffff",
                               AP_HAL::micros64(), ur, up,
                               use_r ? r_model.known_drive : NAN, use_p ? p_model.known_drive : NAN,
                               use_r ? r_model.nominal_ff : NAN, use_p ? p_model.nominal_ff : NAN,
                               use_r ? r_model.disturbance_output : NAN, use_p ? p_model.disturbance_output : NAN);
        }
    }

    // Match the official Heli timing: native Heli computes roll/pitch output first,
    // then rotates the slow I-state for the next loop.  ADRC now does the same by
    // rotating only equivalent slow disturbance states after update_all().
    if (piro_comp_enabled() && input.axis_roll_enabled && input.axis_pitch_enabled) {
        rotate_rp_disturbance(_rate_roll_adrc, _rate_pitch_adrc, input.piro_cos, input.piro_sin);
    }

    _last_raw_out.x = input.axis_roll_enabled ? _roll_debug.raw_output : NAN;
    _last_raw_out.y = input.axis_pitch_enabled ? _pitch_debug.raw_output : NAN;
    _last_raw_out.z = input.axis_yaw_enabled ? _yaw_debug.raw_output : NAN;
    _controller_has_run = true;

    return true;
}

Vector3f AC_CustomControl_ADRC::finalize_output(const ControllerInput& input, const ControllerOutput& output)
{
    Vector3f motor_out = output.normalized_rpy;

    if (!input.allow_motor_output) {
        _last_limited_out = no_override_output();
        return no_override_output();
    }

    // Validate only the axes that are actually enabled. Disabled axes intentionally remain NAN so
    // AC_CustomControl::motor_set() leaves the official Heli rate controller output untouched.
    if ((input.axis_roll_enabled && !isfinite(motor_out.x)) ||
        (input.axis_pitch_enabled && !isfinite(motor_out.y)) ||
        (input.axis_yaw_enabled && !isfinite(motor_out.z))) {
        reset_controller_state();
        return no_override_output();
    }

    if (input.axis_roll_enabled) {
        motor_out.x = constrain_float(motor_out.x, -input.roll_pitch_output_limit, input.roll_pitch_output_limit);
    } else {
        motor_out.x = NAN;
    }

    if (input.axis_pitch_enabled) {
        motor_out.y = constrain_float(motor_out.y, -input.roll_pitch_output_limit, input.roll_pitch_output_limit);
    } else {
        motor_out.y = NAN;
    }

    if (input.axis_yaw_enabled) {
        motor_out.z = constrain_float(motor_out.z, -input.yaw_output_limit, input.yaw_output_limit);
    } else {
        motor_out.z = NAN;
    }

    _last_limited_out = motor_out;
    return motor_out;
}

Vector3f AC_CustomControl_ADRC::zero_output() const
{
    return Vector3f(0.0f, 0.0f, 0.0f);
}

Vector3f AC_CustomControl_ADRC::no_override_output() const
{
    return Vector3f(NAN, NAN, NAN);
}

void AC_CustomControl_ADRC::reset(void)
{
    reset_controller_state();
    _custom_blend = 0.0f;
    _desired_enabled = false;
    _spool_inhibit_reset_done = false;
}

void AC_CustomControl_ADRC::set_enabled(bool enabled)
{
    _desired_enabled = enabled;
    if (enabled) {
        // Begin a native->ADRC handover.  update_all() blends from the latest official
        // Heli output and also seeds the SMAX state from that native output.
        _custom_blend = 0.0f;
        _spool_inhibit_reset_done = false;
    }
}

bool AC_CustomControl_ADRC::is_transition_active() const
{
    return _desired_enabled || (_custom_blend > 0.0f);
}

bool AC_CustomControl_ADRC::suppress_main_rate_integrators() const
{
    // Suppress native PID I only when ADRC has full authority.  During switch-on/off
    // blends, the native output is still part of the applied command and its integrator
    // should not be zeroed.
    return _desired_enabled && (_custom_blend >= 0.999f) && _controller_has_run;
}

void AC_CustomControl_ADRC::set_notch_sample_rate(float sample_rate)
{
    _rate_roll_adrc.set_notch_sample_rate(sample_rate);
    _rate_pitch_adrc.set_notch_sample_rate(sample_rate);
    _rate_yaw_adrc.set_notch_sample_rate(sample_rate);
    _shadow_rate_roll_adrc.set_notch_sample_rate(sample_rate);
    _shadow_rate_pitch_adrc.set_notch_sample_rate(sample_rate);
    _shadow_rate_yaw_adrc.set_notch_sample_rate(sample_rate);
}

void AC_CustomControl_ADRC::reset_controller_state()
{
    Vector3f gyro_latest(0.0f, 0.0f, 0.0f);
    if (_ahrs != nullptr) {
        gyro_latest = _ahrs->get_gyro_latest();
    }

    _rate_roll_adrc.reset_eso(gyro_latest.x);
    _rate_pitch_adrc.reset_eso(gyro_latest.y);
    _rate_yaw_adrc.reset_eso(gyro_latest.z);
    _rate_roll_adrc.reset_filter();
    _rate_pitch_adrc.reset_filter();
    _rate_yaw_adrc.reset_filter();

    _last_raw_out = no_override_output();
    _last_limited_out = no_override_output();
    _roll_debug = {};
    _pitch_debug = {};
    _yaw_debug = {};
    _controller_has_run = false;
}

void AC_CustomControl_ADRC::reset_for_spool_inhibition()
{
    if (!_spool_inhibit_reset_done) {
        reset_controller_state();
        _custom_blend = 0.0f;
        _spool_inhibit_reset_done = true;
    }
}

void AC_CustomControl_ADRC::reset_axis_state_if_disabled(const ControllerInput& input)
{
    if (!input.axis_roll_enabled) {
        _rate_roll_adrc.reset_eso(input.gyro_latest_radps.x);
        _rate_roll_adrc.reset_filter();
    }
    if (!input.axis_pitch_enabled) {
        _rate_pitch_adrc.reset_eso(input.gyro_latest_radps.y);
        _rate_pitch_adrc.reset_filter();
    }
    if (!input.axis_yaw_enabled) {
        _rate_yaw_adrc.reset_eso(input.gyro_latest_radps.z);
        _rate_yaw_adrc.reset_filter();
    }
}

void AC_CustomControl_ADRC::log_adrc(const ControllerInput& input, const ControllerOutput& output) const
{
    if (!option_enabled(OPTION_LOG_ADRC) || !_controller_has_run) {
        return;
    }

    uint32_t flags = 0;
    flags |= input.motor_roll_limited ? (1U << 0) : 0U;
    flags |= input.motor_pitch_limited ? (1U << 1) : 0U;
    flags |= input.motor_yaw_limited ? (1U << 2) : 0U;
    flags |= _roll_debug.output_limited ? (1U << 3) : 0U;
    flags |= _pitch_debug.output_limited ? (1U << 4) : 0U;
    flags |= _yaw_debug.output_limited ? (1U << 5) : 0U;
    flags |= _roll_debug.slew_limited ? (1U << 6) : 0U;
    flags |= _pitch_debug.slew_limited ? (1U << 7) : 0U;
    flags |= _yaw_debug.slew_limited ? (1U << 8) : 0U;
    flags |= _roll_debug.antiwindup_active ? (1U << 9) : 0U;
    flags |= _pitch_debug.antiwindup_active ? (1U << 10) : 0U;
    flags |= _yaw_debug.antiwindup_active ? (1U << 11) : 0U;
    flags |= piro_comp_enabled() ? (1U << 12) : 0U;
    flags |= input.spool_transition ? (1U << 13) : 0U;
    flags |= input.low_control_authority ? (1U << 14) : 0U;
    flags |= input.allow_motor_output ? (1U << 15) : 0U;
    flags |= is_positive(input.leaky_i_leak_rate) ? (1U << 16) : 0U;
    flags |= (input.custom_blend < 0.999f) ? (1U << 17) : 0U;

    AP::logger().Write("CCAR", "TimeUS,TR,TP,TY,GR,GP,GY,RR,RP,RY,OR,OP,OY,Flg", "QffffffffffffI",
                       AP_HAL::micros64(),
                       input.rate_target_body_radps.x,
                       input.rate_target_body_radps.y,
                       input.rate_target_body_radps.z,
                       input.gyro_latest_radps.x,
                       input.gyro_latest_radps.y,
                       input.gyro_latest_radps.z,
                       _last_raw_out.x,
                       _last_raw_out.y,
                       _last_raw_out.z,
                       _last_limited_out.x,
                       _last_limited_out.y,
                       _last_limited_out.z,
                       flags);

    AP::logger().Write("CCAS", "TimeUS,Z1R,Z2R,Z3R,Z1P,Z2P,Z3P,Z1Y,Z2Y,Z3Y,FR,FP,FY", "Qffffffffffff",
                       AP_HAL::micros64(),
                       _rate_roll_adrc.get_z1(),
                       _rate_roll_adrc.get_z2(),
                       _rate_roll_adrc.get_z3(),
                       _rate_pitch_adrc.get_z1(),
                       _rate_pitch_adrc.get_z2(),
                       _rate_pitch_adrc.get_z3(),
                       _rate_yaw_adrc.get_z1(),
                       _rate_yaw_adrc.get_z2(),
                       _rate_yaw_adrc.get_z3(),
                       _roll_debug.ff_output,
                       _pitch_debug.ff_output,
                       _yaw_debug.ff_output);

    (void)output;
}

void AC_CustomControl_ADRC::log_shadow_adrc(const ControllerInput& input,
                                               const Vector3f& actual_input,
                                               const Vector3f& candidate_output,
                                               const Vector3f& custom_input_mask) const
{
    if (!option_enabled(OPTION_LOG_SHADOW_ADRC) ||
        !(_shadow_roll_debug.valid || _shadow_pitch_debug.valid || _shadow_yaw_debug.valid)) {
        return;
    }

    uint32_t flags = 0;
    flags |= input.motor_roll_limited ? (1U << 0) : 0U;
    flags |= input.motor_pitch_limited ? (1U << 1) : 0U;
    flags |= input.motor_yaw_limited ? (1U << 2) : 0U;
    flags |= _shadow_roll_debug.valid ? (1U << 3) : 0U;
    flags |= _shadow_pitch_debug.valid ? (1U << 4) : 0U;
    flags |= _shadow_yaw_debug.valid ? (1U << 5) : 0U;
    flags |= _shadow_roll_debug.antiwindup_active ? (1U << 6) : 0U;
    flags |= _shadow_pitch_debug.antiwindup_active ? (1U << 7) : 0U;
    flags |= _shadow_yaw_debug.antiwindup_active ? (1U << 8) : 0U;
    flags |= _shadow_roll_debug.external_leak_active ? (1U << 9) : 0U;
    flags |= _shadow_pitch_debug.external_leak_active ? (1U << 10) : 0U;
    flags |= _shadow_yaw_debug.external_leak_active ? (1U << 11) : 0U;
    flags |= (custom_input_mask.x > 0.5f) ? (1U << 12) : 0U;
    flags |= (custom_input_mask.y > 0.5f) ? (1U << 13) : 0U;
    flags |= (custom_input_mask.z > 0.5f) ? (1U << 14) : 0U;
    flags |= piro_comp_enabled() ? (1U << 15) : 0U;

    const uint64_t time_us = AP_HAL::micros64();

    // Dynamic AP_Logger formats support up to 16 fields and 63 label characters.
    // Split the original oversized CCSR/CCSS records into four synchronized messages.
    // All four records share one timestamp so their samples can be joined offline.
    // CCSR: target rates, measured rates, official Heli PID output and the actual
    // normalized controller command used by the independent shadow ESO.
    AP::logger().Write("CCSR", "TimeUS,TR,TP,TY,GR,GP,GY,NR,NP,NY,UR,UP,UY,Flg",
                       "QffffffffffffI",
                       time_us,
                       input.rate_target_body_radps.x,
                       input.rate_target_body_radps.y,
                       input.rate_target_body_radps.z,
                       input.gyro_latest_radps.x,
                       input.gyro_latest_radps.y,
                       input.gyro_latest_radps.z,
                       input.native_output_rpy.x,
                       input.native_output_rpy.y,
                       input.native_output_rpy.z,
                       actual_input.x,
                       actual_input.y,
                       actual_input.z,
                       flags);

    // CCSC: unconstrained shadow ADRC candidate outputs (diagnostics only).
    // These values are never applied to the motors by the shadow path.
    AP::logger().Write("CCSC", "TimeUS,CR,CP,CY", "Qfff",
                       time_us,
                       candidate_output.x,
                       candidate_output.y,
                       candidate_output.z);

    // CCSS: independent shadow ESO states and diagnostic flags.
    AP::logger().Write("CCSS", "TimeUS,Z1R,Z2R,Z3R,Z1P,Z2P,Z3P,Z1Y,Z2Y,Z3Y,Flg",
                       "QfffffffffI",
                       time_us,
                       _shadow_rate_roll_adrc.get_z1(),
                       _shadow_rate_roll_adrc.get_z2(),
                       _shadow_rate_roll_adrc.get_z3(),
                       _shadow_rate_pitch_adrc.get_z1(),
                       _shadow_rate_pitch_adrc.get_z2(),
                       _shadow_rate_pitch_adrc.get_z3(),
                       _shadow_rate_yaw_adrc.get_z1(),
                       _shadow_rate_yaw_adrc.get_z2(),
                       _shadow_rate_yaw_adrc.get_z3(),
                       flags);

    // CCSF: FTR/FTP/FTY = TD v1 for ORDR=2, LPF target for ORDR=1.
    // FGR/FGP/FGY retain filtered gyro; FF* retain optional feedforward.
    AP::logger().Write("CCSF", "TimeUS,FTR,FTP,FTY,FGR,FGP,FGY,FFR,FFP,FFY",
                       "Qfffffffff",
                       time_us,
                       _shadow_roll_debug.target_filtered,
                       _shadow_pitch_debug.target_filtered,
                       _shadow_yaw_debug.target_filtered,
                       _shadow_roll_debug.measurement_filtered,
                       _shadow_pitch_debug.measurement_filtered,
                       _shadow_yaw_debug.measurement_filtered,
                       _shadow_roll_debug.ff_output,
                       _shadow_pitch_debug.ff_output,
                       _shadow_yaw_debug.ff_output);
}

bool AC_CustomControl_ADRC::shadow_enabled() const
{
    return int8_t(_shadow_enabled.get()) != 0;
}

bool AC_CustomControl_ADRC::is_shadow_state_inhibited(const ControllerInput& input) const
{
    return input.ground_or_idle || input.spool_transition ||
           !input.throttle_unlimited || input.low_control_authority;
}

void AC_CustomControl_ADRC::reset_shadow_controller_state()
{
    Vector3f gyro_latest(0.0f, 0.0f, 0.0f);
    if (_ahrs != nullptr) {
        gyro_latest = _ahrs->get_gyro_latest();
    }

    _shadow_rate_roll_adrc.reset_eso(gyro_latest.x);
    _shadow_rate_pitch_adrc.reset_eso(gyro_latest.y);
    _shadow_rate_yaw_adrc.reset_eso(gyro_latest.z);
    _shadow_rate_roll_adrc.reset_filter();
    _shadow_rate_pitch_adrc.reset_filter();
    _shadow_rate_yaw_adrc.reset_filter();

    _shadow_roll_debug = {};
    _shadow_pitch_debug = {};
    _shadow_yaw_debug = {};
}

bool AC_CustomControl_ADRC::option_enabled(uint8_t option) const
{
    return (uint8_t(_options.get()) & option) != 0;
}

bool AC_CustomControl_ADRC::piro_comp_enabled() const
{
    return int8_t(_piro_comp_enabled.get()) != 0;
}

float AC_CustomControl_ADRC::get_switch_blend_time() const
{
    return constrain_float(_switch_blend_time.get(), 0.0f, 5.0f);
}

float AC_CustomControl_ADRC::update_custom_blend(float dt_s)
{
    const float blend_time = get_switch_blend_time();
    if (!is_positive(blend_time)) {
        _custom_blend = _desired_enabled ? 1.0f : 0.0f;
        return _custom_blend;
    }

    const float delta = constrain_float(dt_s / blend_time, 0.0f, 1.0f);
    if (_desired_enabled) {
        _custom_blend = constrain_float(_custom_blend + delta, 0.0f, 1.0f);
    } else {
        _custom_blend = constrain_float(_custom_blend - delta, 0.0f, 1.0f);
    }
    return _custom_blend;
}

float AC_CustomControl_ADRC::get_output_limit_rp() const
{
    const float out_max_rp = _out_max_rp.get();
    if (!is_positive(out_max_rp)) {
        return AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX;
    }
    return constrain_float(out_max_rp, 0.0f, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX);
}

float AC_CustomControl_ADRC::get_output_limit_yaw() const
{
    const float out_max_yaw = _out_max_yaw.get();
    if (!is_positive(out_max_yaw)) {
        return AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX;
    }
    return constrain_float(out_max_yaw, 0.0f, AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX);
}

float AC_CustomControl_ADRC::get_spool_output_scale() const
{
    return constrain_float(_spool_output_scale.get(), 0.0f, 1.0f);
}

bool AC_CustomControl_ADRC::is_spool_state_inhibited(const ControllerInput& input) const
{
    if (input.ground_or_idle) {
        return true;
    }

    if (input.spool_transition && !option_enabled(OPTION_RUN_WHILE_SPOOLING)) {
        return true;
    }

    if (input.low_control_authority) {
        return true;
    }

    return false;
}

#endif  // AP_CUSTOMCONTROL_ADRC_ENABLED
