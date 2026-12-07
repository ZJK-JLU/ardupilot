#pragma once

#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_ADRC_ENABLED

#include "AC_CustomControl_Backend.h"
#include "AC_ADRC.h"

class AC_CustomControl_ADRC : public AC_CustomControl_Backend {
public:
    AC_CustomControl_ADRC(AC_CustomControl& frontend, AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control, AP_Motors* motors, float dt);

    Vector3f update(void) override;
    void update_shadow(void) override;
    void reset(void) override;
    void set_enabled(bool enabled) override;
    bool is_transition_active() const override;
    bool suppress_main_rate_integrators() const override;
    void set_notch_sample_rate(float sample_rate) override;

    // user settable parameters
    static const struct AP_Param::GroupInfo var_info[];

protected:
    // Rate-loop custom-controller input interface.
    // The native AC_AttitudeControl / AC_AttitudeControl_Heli angle loop remains responsible for:
    //   - flight-mode command interpretation
    //   - input shaping and acceleration limits
    //   - target attitude generation
    //   - thrust-vector / heading priority
    //   - conversion from attitude error to body-frame rate target
    // This backend only replaces the rate-controller mapping:
    //   official body-frame rate target + measured gyro -> normalized roll/pitch/yaw mixer command.
    struct ControllerInput {
        // Controller sample time in seconds.
        float dt_s;

        // Official angle-loop output, in body frame, rad/s.
        // This is the angular-rate target that the native rate controller would normally track.
        Vector3f rate_target_body_radps;

        // Latest gyro measurement, body frame, rad/s.
        Vector3f gyro_latest_radps;

        // Native official rate-controller output calculated before customcontrol overrides it.
        // Used for bumpless blending and for the first SMAX reference when custom control is engaged in flight.
        Vector3f native_output_rpy;

        // Current custom blend factor: 0 means pure official/native output, 1 means full ADRC output.
        float custom_blend;

        // Heli leaky-I equivalent amount from AC_AttitudeControl_Heli. ADRC maps this to z2/z3 slow-state leak.
        float leaky_i_leak_rate;

        // Rate error for the custom rate controller, body frame, rad/s.
        // rate_error_body_radps = rate_target_body_radps - gyro_latest_radps.
        Vector3f rate_error_body_radps;

        // Motor saturation flags from AP_Motors/AP_MotorsHeli. These are now used by the ADRC body for
        // anti-windup / observer slow-state leak when the mixer or actuators are saturated.
        bool motor_roll_limited;
        bool motor_pitch_limited;
        bool motor_yaw_limited;

        // Axis mask flags. A disabled axis returns NAN and its ADRC state is kept reset so the observer
        // does not update using an output that is not actually applied by AC_CustomControl::motor_set().
        bool axis_roll_enabled;
        bool axis_pitch_enabled;
        bool axis_yaw_enabled;

        // Final output limits and scale that will actually reach AP_Motors. These are passed into the
        // ADRC body before ESO update so the observer input matches the applied actuator command.
        float roll_pitch_output_limit;
        float yaw_output_limit;
        float output_scale;

        // Spool-state flags. State update and output permission are enforced before motor output,
        // but are also exposed so the user rate law can freeze or bleed internal states explicitly.
        AP_Motors::SpoolState spool_state;
        bool ground_or_idle;
        bool spool_transition;
        bool throttle_unlimited;
        bool allow_controller_update;
        bool allow_motor_output;

        // Vehicle-specific low-authority flag from AC_AttitudeControl.  For Heli this is backed by
        // AP_MotorsHeli::rotor_runup_complete(), so the ADRC backend will not build observer state or
        // override motors before the rotor has completed runup.
        bool low_control_authority;

        // Heli piro-compensation interface. If CC3_PIRO_COMP is enabled and roll/pitch custom axes are
        // both active, roll/pitch ADRC slow ESO states are rotated by piro_cos/piro_sin each update.
        float piro_delta_angle_rad;
        float piro_cos;
        float piro_sin;
    };

    struct ControllerOutput {
        // Normalized mixer inputs expected by AP_Motors/AP_MotorsHeli, not PWM, not torque,
        // not desired angular velocity. Typical range after limiting is [-1, +1]. NAN means no override.
        Vector3f normalized_rpy;
    };

    bool build_controller_input(ControllerInput& input);
    void run_shadow_observer();
    // Commit only the final selected mixer commands, after the active path and
    // shadow observer have both run. Preserve native history across handover.
    void record_rp_command();
    bool read_delayed_rp(float dt, float& roll, float& pitch) const;
    bool prepare_rp_observer(const ControllerInput& input, const AC_ADRC& roll, const AC_ADRC& pitch,
                             bool roll_enabled, bool pitch_enabled,
                             AC_ADRC::SecondOrderInput& r, AC_ADRC::SecondOrderInput& p,
                             bool& use_r, bool& use_p) const;
    bool rp_model_enabled() const { return int8_t(_rp_model.get()) == 1; }
    void rotate_rp_disturbance(AC_ADRC& roll, AC_ADRC& pitch, float c, float s) const;
    bool run_user_controller(const ControllerInput& input, ControllerOutput& output);
    Vector3f finalize_output(const ControllerInput& input, const ControllerOutput& output);
    Vector3f zero_output() const;
    Vector3f no_override_output() const;

    void reset_controller_state();
    void reset_for_spool_inhibition();
    void reset_axis_state_if_disabled(const ControllerInput& input);
    void log_adrc(const ControllerInput& input, const ControllerOutput& output) const;
    void log_shadow_adrc(const ControllerInput& input,
                         const Vector3f& actual_input,
                         const Vector3f& candidate_output,
                         const Vector3f& custom_input_mask) const;

    bool option_enabled(uint8_t option) const;
    bool shadow_enabled() const;
    bool is_shadow_state_inhibited(const ControllerInput& input) const;
    void reset_shadow_controller_state();
    bool piro_comp_enabled() const;
    float get_switch_blend_time() const;
    float update_custom_blend(float dt_s);
    float get_output_limit_rp() const;
    float get_output_limit_yaw() const;
    float get_spool_output_scale() const;
    bool is_spool_state_inhibited(const ControllerInput& input) const;

    // Per-axis ADRC rate-loop controllers.  The native angle loop supplies the body-frame
    // angular-rate targets; these objects replace only the rate controller.
    AC_ADRC _rate_roll_adrc;
    AC_ADRC _rate_pitch_adrc;
    AC_ADRC _rate_yaw_adrc;

    // Shadow ADRC has independent AP_Param subgroups, ESO states and filter histories.
    // It always computes diagnostically and never contributes to the motor output vector.
    AC_ADRC _shadow_rate_roll_adrc;
    AC_ADRC _shadow_rate_pitch_adrc;
    AC_ADRC _shadow_rate_yaw_adrc;

    enum ADRCOption : uint8_t {
        // Keep bit 2 for compatibility with the earlier interface. Bits 0 and 1 are intentionally
        // unused in the rate-loop-only backend because the native angle loop now handles feed-forward
        // and large thrust-vector yaw priority before rate_bf_targets() is exposed here.
        OPTION_RUN_WHILE_SPOOLING = 1U << 2,

        // Optional high-rate ADRC logs. Disabled by default to avoid extra logging load on real hardware.
        OPTION_LOG_ADRC = 1U << 4,
        OPTION_LOG_SHADOW_ADRC = 1U << 5,
    };

    // Parameters for the custom rate-loop backend interface layer.
    AP_Float _out_max_rp;
    AP_Float _out_max_yaw;
    AP_Float _spool_output_scale;
    AP_Int8  _options;
    AP_Int8  _piro_comp_enabled;
    AP_Float _switch_blend_time;
    AP_Int8  _shadow_enabled;
    AP_Float _eso_delay_ms;
    AP_Int8  _rp_model;
    AP_Float _rp_cross_rp;
    AP_Float _rp_cross_pr;
    AP_Float _rp_dist_gain;
    AP_Float _rp_dist_limit;

    static constexpr uint16_t RP_HISTORY_SIZE = 256;
    struct RPCommand { float roll; float pitch; };
    RPCommand _rp_history[RP_HISTORY_SIZE]{};
    uint16_t _rp_history_head = 0;
    uint16_t _rp_history_count = 0;
    uint64_t _rp_history_last_us = 0;

    // General user parameters passed through to the custom rate-controller body.
    // They are not consumed by the interface layer; use them inside run_user_controller().
    AP_Float _user_param1;
    AP_Float _user_param2;
    AP_Float _user_param3;

    Vector3f _last_raw_out;
    Vector3f _last_limited_out;
    AC_ADRC::UpdateDebug _roll_debug;
    AC_ADRC::UpdateDebug _pitch_debug;
    AC_ADRC::UpdateDebug _yaw_debug;

    AC_ADRC::ShadowDebug _shadow_roll_debug;
    AC_ADRC::ShadowDebug _shadow_pitch_debug;
    AC_ADRC::ShadowDebug _shadow_yaw_debug;

    float _custom_blend;
    bool _desired_enabled;
    bool _spool_inhibit_reset_done;
    bool _controller_has_run;
    bool _shadow_was_enabled;
    bool _shadow_spool_inhibit_reset_done;
};

#endif  // AP_CUSTOMCONTROL_ADRC_ENABLED
