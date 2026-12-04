#include <AP_HAL/AP_HAL.h>

#include "AC_CustomControl.h"

#if AP_CUSTOMCONTROL_ENABLED

#include "AC_CustomControl_Backend.h"
// #include "AC_CustomControl_Empty.h"
#include "AC_CustomControl_PID.h"
#include "AC_CustomControl_ADRC.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>

// table of user settable parameters
const AP_Param::GroupInfo AC_CustomControl::var_info[] = {
    // @Param: _TYPE
    // @DisplayName: Custom control type
    // @Description: Custom control type to be used
    // @Values: 0:None, 1:Empty, 2:PID, 3:ADRC
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO_FLAGS("_TYPE", 1, AC_CustomControl, _controller_type, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _AXIS_MASK
    // @DisplayName: Custom Controller bitmask
    // @Description: Custom Controller bitmask to chose which axis to run
    // @Bitmask: 0:Roll, 1:Pitch, 2:Yaw
    // @User: Advanced
    AP_GROUPINFO("_AXIS_MASK", 2, AC_CustomControl, _custom_controller_mask, 0),

    // parameters for empty controller. only used as a template, no need for param table 
    // AP_SUBGROUPVARPTR(_backend, "1_", 6, AC_CustomControl, _backend_var_info[0]),

    // parameters for PID controller
    AP_SUBGROUPVARPTR(_backend, "2_", 7, AC_CustomControl, _backend_var_info[1]),

    // parameters for ADRC controller
    AP_SUBGROUPVARPTR(_backend, "3_", 8, AC_CustomControl, _backend_var_info[2]),

    AP_GROUPEND
};

const struct AP_Param::GroupInfo *AC_CustomControl::_backend_var_info[CUSTOMCONTROL_MAX_TYPES];

AP_Motors* AC_CustomControl::get_motors() const
{
    if ((_motors_getter == nullptr) || (_motors_ref == nullptr)) {
        return nullptr;
    }
    return _motors_getter(_motors_ref);
}

void AC_CustomControl::init(void)
{
    AP_Motors* motors = get_motors();
    if (motors == nullptr) {
        return;
    }

    _backend = nullptr;

    switch (CustomControlType(_controller_type))
    {
        case CustomControlType::CONT_NONE:
            break;
        case CustomControlType::CONT_EMPTY: // This is template backend. Don't initialize it.
            // This is template backend. Don't initialize it.
            // _backend = NEW_NOTHROW AC_CustomControl_Empty(*this, _ahrs, _att_control, motors, _dt);
            // _backend_var_info[get_type()] = AC_CustomControl_Empty::var_info;
            break;
        case CustomControlType::CONT_PID:
            _backend = NEW_NOTHROW AC_CustomControl_PID(*this, _ahrs, _att_control, motors, _dt);
            _backend_var_info[get_type()] = AC_CustomControl_PID::var_info;
            break;
        case CustomControlType::CONT_ADRC:
            _backend = NEW_NOTHROW AC_CustomControl_ADRC(*this, _ahrs, _att_control, motors, _dt);
            _backend_var_info[get_type()] = AC_CustomControl_ADRC::var_info;
            break;
        default:
            return;
    }

    if ((_backend != nullptr) && (_backend_var_info[get_type()] != nullptr)) {
        AP_Param::load_object_from_eeprom(_backend, _backend_var_info[get_type()]);
        _backend->reset();
    }
}

// run the active custom controller when selected, then run any backend shadow observer
void AC_CustomControl::update(void)
{
    // Track the current cycle separately from the persistent last-applied value used
    // by the existing bumpless handover path.
    _current_applied_motor_out = Vector3f(NAN, NAN, NAN);

    if (_backend == nullptr) {
        return;
    }

    // The active path remains exactly as before: it is gated by the RC switch and may
    // return per-axis NAN values to leave the native Heli PID output untouched.
    if (is_safe_to_run()) {
        const Vector3f motor_out_rpy = _backend->update();
        motor_set(motor_out_rpy);
    }

    // Run diagnostic observers even while the native controller owns all axes. This
    // method has no output return value and must never write to AP_Motors.
    _backend->update_shadow();
}

// choose which axis to apply custom controller output
void AC_CustomControl::motor_set(const Vector3f& rpy) {
    AP_Motors* motors = get_motors();
    if ((motors == nullptr) || (_att_control == nullptr)) {
        return;
    }

    const bool roll_valid = isfinite(rpy.x);
    const bool pitch_valid = isfinite(rpy.y);
    const bool yaw_valid = isfinite(rpy.z);
    const bool suppress_integrators = (_backend != nullptr) && _backend->suppress_main_rate_integrators();

    if ((_custom_controller_mask & uint8_t(CustomControlOption::ROLL)) && roll_valid) {
        const float roll_out = constrain_float(rpy.x, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX);
        motors->set_roll(roll_out);
        _last_applied_motor_out.x = roll_out;
        _current_applied_motor_out.x = roll_out;
        if (suppress_integrators) {
            _att_control->get_rate_roll_pid().set_integrator(0.0f);
        }
    }
    if ((_custom_controller_mask & uint8_t(CustomControlOption::PITCH)) && pitch_valid) {
        const float pitch_out = constrain_float(rpy.y, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX);
        motors->set_pitch(pitch_out);
        _last_applied_motor_out.y = pitch_out;
        _current_applied_motor_out.y = pitch_out;
        if (suppress_integrators) {
            _att_control->get_rate_pitch_pid().set_integrator(0.0f);
        }
    }
    if ((_custom_controller_mask & uint8_t(CustomControlOption::YAW)) && yaw_valid) {
        const float yaw_out = constrain_float(rpy.z, -AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX);
        motors->set_yaw(yaw_out);
        _last_applied_motor_out.z = yaw_out;
        _current_applied_motor_out.z = yaw_out;
        if (suppress_integrators) {
            _att_control->get_rate_yaw_pid().set_integrator(0.0f);
        }
    }
}

// move main controller's target to current states, reset filters,
// and seed the official rate PID integrator with the most recent custom motor output.
// This reduces the step when handing control back from custom ADRC to the native controller.
void AC_CustomControl::reset_main_att_controller(void)
{
    if (_att_control == nullptr) {
        return;
    }

    // reset attitude and rate target, if feedforward is enabled
    if (_att_control->get_bf_feedforward()) {
        _att_control->relax_attitude_controllers();
    }

    if (_custom_controller_mask & uint8_t(CustomControlOption::ROLL)) {
        _att_control->get_rate_roll_pid().reset_filter();
        const float roll_i = isfinite(_last_applied_motor_out.x) ?
            constrain_float(_last_applied_motor_out.x, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX) : 0.0f;
        _att_control->get_rate_roll_pid().set_integrator(roll_i);
    }

    if (_custom_controller_mask & uint8_t(CustomControlOption::PITCH)) {
        _att_control->get_rate_pitch_pid().reset_filter();
        const float pitch_i = isfinite(_last_applied_motor_out.y) ?
            constrain_float(_last_applied_motor_out.y, -AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX) : 0.0f;
        _att_control->get_rate_pitch_pid().set_integrator(pitch_i);
    }

    if (_custom_controller_mask & uint8_t(CustomControlOption::YAW)) {
        _att_control->get_rate_yaw_pid().reset_filter();
        const float yaw_i = isfinite(_last_applied_motor_out.z) ?
            constrain_float(_last_applied_motor_out.z, -AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX, AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX) : 0.0f;
        _att_control->get_rate_yaw_pid().set_integrator(yaw_i);
    }
}

void AC_CustomControl::set_custom_controller(bool enabled)
{
    // double logging switch makes the state change very clear in the log
    log_switch();

    // don't allow accidental main controller reset without active custom controller
    if (_controller_type == CustomControlType::CONT_NONE) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is not enabled");
        return;
    }

    // controller type is out of range
    if (_controller_type > CUSTOMCONTROL_MAX_TYPES) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller type is out of range");
        return;
    }

    // backend is not created
    if (_backend == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Reboot to enable selected custom controller");
        return;
    }

    if (_custom_controller_mask == 0 && enabled) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Axis mask is not set");
        return;
    }

    if (!enabled) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is OFF");

        // Only seed/reset the native rate controller if the custom controller
        // actually wrote an output during the most recent fast-loop update.
        // A configured ADRC backend may be running in shadow-only mode, or the RC
        // switch may be turned off before the first custom output is applied.
        // _current_applied_motor_out is cleared at the start of update() and is
        // populated only by motor_set() after writing an axis to AP_Motors.
        const bool custom_output_was_applied =
            _custom_controller_active &&
            (isfinite(_current_applied_motor_out.x) ||
             isfinite(_current_applied_motor_out.y) ||
             isfinite(_current_applied_motor_out.z));

        if (custom_output_was_applied) {
            reset_main_att_controller();
        }

        // Do not reset the backend here; it still needs its ADRC state to generate
        // the custom side of the blend until the transition reaches zero.
        _backend->set_enabled(false);
        _custom_controller_active = false;
        log_switch();
        return;
    }

    if (enabled && _controller_type > CustomControlType::CONT_NONE) {
        // reset custom controller filter, integrator etc. and start a native->custom handover blend
        _backend->reset();
        _backend->set_enabled(true);
        _custom_controller_active = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is ON");
    }

    // log successful switch
    log_switch();
}

// check that RC switch is on, backend is not changed mid flight and controller type is selected
bool AC_CustomControl::is_safe_to_run(void) const {
    const bool active_or_transitioning = _custom_controller_active ||
                                         ((_backend != nullptr) && _backend->is_transition_active());

    if (active_or_transitioning && (_controller_type > CustomControlType::CONT_NONE)
        && (_controller_type <= CUSTOMCONTROL_MAX_TYPES) && _backend != nullptr && _att_control != nullptr && get_motors() != nullptr)
    {
        return true;
    }

    return false;
}

// log when the custom controller is switch into
void AC_CustomControl::log_switch(void) const{
    AP::logger().Write("CC", "TimeUS,Type,Act","QBB",
                            AP_HAL::micros64(),
                            _controller_type,
                            _custom_controller_active);
}

void AC_CustomControl::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    if (_backend != nullptr) {
        _backend->set_notch_sample_rate(sample_rate);
    }
#endif
}

#endif  // AP_CUSTOMCONTROL_ENABLED
