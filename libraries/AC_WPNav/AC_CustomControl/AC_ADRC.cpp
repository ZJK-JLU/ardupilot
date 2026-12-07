#include "AC_ADRC.h"

#include <AP_Math/AP_Math.h>

namespace {
constexpr float ADRC_TWO_PI = 6.2831853071795864769f;
}

// table of user settable parameters
const AP_Param::GroupInfo AC_ADRC::var_info[] = {
    // @Param: WC
    // @DisplayName: ADRC control bandwidth(rad/s)
    // @Range: 0.1 100
    // @User: Advanced
    AP_GROUPINFO("WC", 1, AC_ADRC, _wc, 10.0f),

    // @Param: WO
    // @DisplayName: First-order ADRC ESO bandwidth(rad/s)
    // @Range: 0.1 200
    // @User: Advanced
    AP_GROUPINFO("WO", 2, AC_ADRC, _wo, 15.0f),

    // @Param: B0
    // @DisplayName: ADRC control input gain
    // @Description: Plant input gain used by the ADRC observer. Must be positive; do not use a negative B0 to fix servo direction. The constructor sets a roll/pitch/yaw specific default before parameters are loaded.
    // @Range: 0.0001 100000
    // @User: Advanced
    AP_GROUPINFO("B0", 3, AC_ADRC, _b0, 10.0f),

    // @Param: DELT
    // @DisplayName: ADRC control linear zone length
    // @Range: 0.0001 10
    // @User: Advanced
    AP_GROUPINFO("DELT", 4, AC_ADRC, _delta, 1.0f),

    // @Param: ORDR
    // @DisplayName: ADRC control model order
    // @Values: 1:First order,2:Second order
    // @User: Advanced
    AP_GROUPINFO("ORDR", 5, AC_ADRC, _order, 1),

    // @Param: LM
    // @DisplayName: ADRC local output limit
    // @Description: Maximum absolute normalized mixer command allowed inside this ADRC axis before spool scaling, final backend limiting and slew limiting. Zero disables this local limit and uses the backend final limit.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("LM", 6, AC_ADRC, _limit, 1.0f),

    // @Param: FF
    // @DisplayName: ADRC rate feed-forward
    // @Description: Optional normalized output added in proportion to filtered rate target. Default zero preserves pure ADRC behaviour.
    // @User: Advanced
    AP_GROUPINFO("FF", 7, AC_ADRC, _ff, 0.0f),

    // @Param: DFF
    // @DisplayName: ADRC target derivative feed-forward
    // @Description: Optional normalized output added in proportion to the derivative of the filtered rate target. Default zero preserves pure ADRC behaviour.
    // @User: Advanced
    AP_GROUPINFO("DFF", 8, AC_ADRC, _dff, 0.0f),

    // @Param: FLTT
    // @DisplayName: ADRC target filter frequency
    // @Description: First-order low-pass filter frequency for the body-frame rate target in Hz. Zero disables filtering.
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("FLTT", 9, AC_ADRC, _fltt_hz, 20.0f),

    // @Param: FLTG
    // @DisplayName: ADRC gyro filter frequency
    // @Description: First-order low-pass filter frequency for gyro measurement in Hz before the ADRC ESO. Zero disables filtering.
    // @Range: 0 100
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("FLTG", 10, AC_ADRC, _fltg_hz, 20.0f),

    // @Param: NFRQ
    // @DisplayName: ADRC gyro notch center frequency
    // @Description: Static notch filter center frequency applied to gyro measurement before ADRC. Zero disables the notch. Use this only for a known main-rotor, tail-rotor, engine or drivetrain vibration frequency.
    // @Range: 0 400
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("NFRQ", 11, AC_ADRC, _nfrq_hz, 0.0f),

    // @Param: NBW
    // @DisplayName: ADRC gyro notch bandwidth
    // @Description: Static notch filter bandwidth in Hz. The notch is disabled if this is zero or greater than the center frequency.
    // @Range: 0 200
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("NBW", 12, AC_ADRC, _nbw_hz, 0.0f),

    // @Param: SMAX
    // @DisplayName: ADRC output slew limit
    // @Description: Final applied-output slew limit in normalized mixer output per second. Zero disables this feature. This is not the official AC_HELI_PID SMAX algorithm, but it prevents abrupt custom-control swash/tail commands.
    // @Range: 0 200
    // @User: Advanced
    AP_GROUPINFO("SMAX", 13, AC_ADRC, _smax, 0.0f),

    // @Param: AWLK
    // @DisplayName: ADRC anti-windup leak rate
    // @Description: Leak rate in 1/s applied to the ADRC slow disturbance states while the motor/mixer is limited, the output is clipped, or the slew limiter is active. Zero freezes the slow state instead of leaking it.
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("AWLK", 14, AC_ADRC, _aw_leak, 1.0f),

    // @Param: TDR
    // @DisplayName: Second-order TD fst r
    // @Description: Tracking differentiator fst acceleration scale for rate targets; positive. Only used for ORDR=2.
    // @Range: 0.001 100000
    // @User: Advanced
    AP_GROUPINFO("TDR", 15, AC_ADRC, _td_r, 100.0f),

    // @Param: TDH0
    // @DisplayName: Second-order TD fst h0 (s)
    // @Description: Tracking differentiator fst horizon h0, separate from the loop time step dt. Only used for ORDR=2.
    // @Range: 0.0001 0.2
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("TDH0", 16, AC_ADRC, _td_h0, 0.0125f),

    // @Param: KP
    // @DisplayName: Second-order SENCL Kp
    // @Description: Direct NLSEF output gain; u0 is NOT divided by B0. Independent of WC in ORDR=2.
    // @Range: 0.00001 10000
    // @User: Advanced
    AP_GROUPINFO("KP", 17, AC_ADRC, _nlsef_kp, 1.0f),

    // @Param: KD
    // @DisplayName: Second-order SENCL Kd
    // @Description: Direct derivative feedback gain; u0 is NOT divided by B0. Independent of WC in ORDR=2.
    // @Range: 0 10000
    // @User: Advanced
    AP_GROUPINFO("KD", 18, AC_ADRC, _nlsef_kd, 0.2f),

    // @Param: ALP1
    // @DisplayName: Second-order SENCL alpha1
    // @Description: fal exponent for e1=v1-z1. Only used for ORDR=2.
    // @Range: 0.01 1
    // @User: Advanced
    AP_GROUPINFO("ALP1", 19, AC_ADRC, _nlsef_a1, 0.5f),

    // @Param: ALP2
    // @DisplayName: Second-order SENCL alpha2
    // @Description: fal exponent for e2=v2-z2. Only used for ORDR=2.
    // @Range: 0.01 1
    // @User: Advanced
    AP_GROUPINFO("ALP2", 20, AC_ADRC, _nlsef_a2, 0.25f),

    // @Param: B1
    // @DisplayName: Second-order ESO beta1
    // @Description: Independent positive observer gain for ORDR=2 only.
    // @User: Advanced
    AP_GROUPINFO("B1", 21, AC_ADRC, _eso_beta1, 45.0f),

    // @Param: B2
    // @DisplayName: Second-order ESO beta2
    // @Description: Independent positive observer gain for ORDR=2 only.
    // @User: Advanced
    AP_GROUPINFO("B2", 22, AC_ADRC, _eso_beta2, 675.0f),

    // @Param: B3
    // @DisplayName: Second-order ESO beta3
    // @Description: Independent positive observer gain for ORDR=2 only.
    // @User: Advanced
    AP_GROUPINFO("B3", 23, AC_ADRC, _eso_beta3, 3375.0f),

    AP_GROUPEND
};

AC_ADRC::AC_ADRC(float b0_default, float dt) :
    _z1(0.0f),
    _z2(0.0f),
    _z3(0.0f),
    _td_v1(0.0f),
    _td_v2(0.0f),
    _target_lpf_state(0.0f),
    _measurement_lpf_state(0.0f),
    _last_target_filtered(0.0f),
    _target_lpf_initialised(false),
    _measurement_lpf_initialised(false),
    _last_target_valid(false),
    _notch_x1(0.0f),
    _notch_x2(0.0f),
    _notch_y1(0.0f),
    _notch_y2(0.0f),
    _notch_sample_rate_hz(0.0f),
    _last_output(0.0f),
    _last_output_valid(false),
    _dt(dt)
{
    AP_Param::setup_object_defaults(this, var_info);
    _b0.set(b0_default);
    _nlsef_kp.set(100.0f / b0_default);
    _nlsef_kd.set(20.0f / b0_default);
    _flags.reset_filter = true;
}

bool AC_ADRC::update_all(float target,
                         float measurement,
                         bool motor_limited,
                         float output_limit,
                         float output_scale,
                         float native_output,
                         float custom_blend,
                         float external_leak_fraction,
                         float& output,
                         UpdateDebug* debug,
                         const SecondOrderInput* second_order)
{
    output = NAN;
    reset_debug(debug);

    if (!isfinite(target) || !isfinite(measurement) || !validate_params(output_limit, output_scale) ||
        !isfinite(custom_blend) || (custom_blend < 0.0f) || (custom_blend > 1.0f) ||
        !isfinite(external_leak_fraction) || (external_leak_fraction < 0.0f)) {
        return false;
    }

    const float blend = constrain_float(custom_blend, 0.0f, 1.0f);
    if ((blend < 1.0f) && !isfinite(native_output)) {
        return false;
    }

    const bool use_delayed = second_order_enabled() && second_order != nullptr;
    const bool model_based = use_delayed && second_order->model_based;
    if (use_delayed && (!isfinite(second_order->known_drive) ||
                        !isfinite(second_order->nominal_ff) ||
                        !isfinite(second_order->disturbance_output))) {
        return false;
    }
    if (_flags.reset_filter) {
        _flags.reset_filter = false;
        reset_eso(measurement);
        reset_runtime_state(target, measurement);
        if (model_based) {
            _td_v1 = measurement;
        }
    }

    const float wc = _wc.get();
    const float wo = _wo.get();
    const float b0 = _b0.get();
    const float delta = _delta.get();
    const int8_t order = int8_t(_order.get());

    const float external_leak = constrain_float(external_leak_fraction, 0.0f, 1.0f);
    const bool external_leak_active = !model_based && external_leak > 0.0f;
    if (external_leak_active) {
        // Mirrors the Heli AC_HELI_PID leaky-I mode. Apply before computing this loop's
        // output so the slow-state contribution is reduced immediately, like the native PID I-term.
        leak_slow_states(external_leak);
    }

    // ORDR=2: exact user-supplied 2-state fst TD on the unfiltered rate target.
    // ORDR=1: retain the original first-order target LPF and feedback law.
    float target_filtered = NAN;
    float td_v2 = 0.0f;
    if (order == 2) {
        if (!update_td(target, target_filtered, td_v2)) {
            reset_eso(measurement);
            reset_filter();
            return false;
        }
    } else {
        target_filtered = apply_lpf(target, _fltt_hz.get(), _target_lpf_state, _target_lpf_initialised);
    }
    const float measurement_notched = apply_notch(measurement);
    const float measurement_filtered = apply_lpf(measurement_notched, _fltg_hz.get(), _measurement_lpf_state, _measurement_lpf_initialised);

    if (!isfinite(target_filtered) || !isfinite(measurement_filtered)) {
        reset_eso(measurement);
        return false;
    }

    // With TD, use v2 directly as the DFF derivative instead of finite-differencing v1.
    float target_derivative = (order == 2) ? td_v2 : 0.0f;
    if ((order == 1) && _last_target_valid) {
        target_derivative = (target_filtered - _last_target_filtered) / _dt;
    }
    _last_target_filtered = target_filtered;
    _last_target_valid = true;

    // target tracking error, using ESO state as the estimated rate
    const float e1 = target_filtered - _z1;

    // control derivation error
    const float e2 = (order == 2) ? (td_v2 - _z2) : -_z2;

    // state estimation error
    const float e = _z1 - measurement_filtered;

    const float sigma = 1.0f / (sq(e) + 1.0f);

    float adrc_output = 0.0f;
    switch (order) {
    case 1:
        // Nonlinear first-order ADRC control law from the original implementation.
        adrc_output = (wc * fal(e1, 0.5f, delta) - sigma * _z2) / b0;
        break;

    case 2: {
        // Requested SENCL structure: e1=v1-z1, e2=v2-z2.
        // IMPORTANT: u = u0 - z3/B0, *not* (u0-z3)/B0.
        const float u0 = sencl(e1, e2, _nlsef_a1.get(), _nlsef_a2.get(),
                               delta, _nlsef_kp.get(), _nlsef_kd.get());
        adrc_output = u0 + (model_based ? second_order->disturbance_output : -_z3 / b0);
        break;
    }

    default:
        return false;
    }

    const float ff_output = _ff.get() * target_filtered + _dff.get() * target_derivative +
                            (model_based ? second_order->nominal_ff : 0.0f);
    const float raw_output = adrc_output + ff_output;
    if (!isfinite(raw_output)) {
        reset_eso(measurement);
        return false;
    }

    const float final_limit = fabsf(output_limit);
    const float local_limit_param = _limit.get();
    const float local_limit = is_positive(local_limit_param) ? MIN(local_limit_param, final_limit) : final_limit;

    // First compute the custom side of the output chain: ADRC local/final limiting and spool scaling.
    float custom_output = constrain_float(raw_output, -local_limit, local_limit) * constrain_float(output_scale, 0.0f, 1.0f);
    custom_output = constrain_float(custom_output, -final_limit, final_limit);

    const float native_for_blend = isfinite(native_output) ? constrain_float(native_output, -final_limit, final_limit) : custom_output;

    // Blend from/to the native Heli rate-controller output during switching.  The ESO is updated
    // with this blended command because it is the actual value returned to AP_Motors this cycle.
    float applied_output = native_for_blend * (1.0f - blend) + custom_output * blend;
    applied_output = constrain_float(applied_output, -final_limit, final_limit);

    if (!_last_output_valid && isfinite(native_output)) {
        _last_output = native_for_blend;
        _last_output_valid = true;
    }

    bool slew_limited = false;
    const float smax = _smax.get();
    if (is_positive(smax) && _last_output_valid) {
        const float max_delta = smax * _dt;
        if (is_positive(max_delta)) {
            const float before_slew = applied_output;
            applied_output = constrain_float(applied_output, _last_output - max_delta, _last_output + max_delta);
            slew_limited = fabsf(applied_output - before_slew) > 1.0e-6f;
        }
    }
    _last_output = applied_output;
    _last_output_valid = true;

    const bool output_limited = (fabsf(custom_output - raw_output) > 1.0e-6f) ||
                                (fabsf(applied_output - custom_output) > 1.0e-6f);
    // A blend is not physical saturation. In model mode the observer sees the
    // actual historical mixed command, so do not leak residuals merely for blending.
    const bool antiwindup_active = model_based ?
        (motor_limited || fabsf(custom_output - raw_output) > 1.0e-6f || slew_limited) :
        (motor_limited || output_limited || slew_limited || (blend < 0.999f));

    // State estimation.  The applied_output used here is exactly the output that the backend returns
    // to AP_Motors, so the ESO control input no longer disagrees with final limiting/scaling/slew.
    const float leak = constrain_float(_aw_leak.get() * _dt, 0.0f, 1.0f);
    const float leak_scale = 1.0f - leak;

    switch (order) {
    case 1: {
        const float fe = fal(e, 0.5f, delta);
        const float beta1 = 2.0f * wo;
        const float beta2 = sq(wo);
        _z1 = _z1 + _dt * (_z2 - beta1 * e + b0 * applied_output);
        if (antiwindup_active) {
            _z2 *= leak_scale;
        } else {
            _z2 = _z2 + _dt * (-beta2 * fe);
        }
        // First-order ADRC does not use z3. Keep it zero so piro compensation
        // and logs cannot carry a stale second-order state after ORDR is changed.
        _z3 = 0.0f;
        break;
    }

    case 2: {
        const float drive = use_delayed ? second_order->known_drive : b0 * applied_output;
        if (!update_second_order_eso(e, delta, drive, antiwindup_active, leak_scale, model_based)) {
            reset_eso(measurement);
            reset_filter();
            return false;
        }
        break;
    }
    }

    if (!isfinite(applied_output) || !isfinite(_z1) || !isfinite(_z2) || !isfinite(_z3)) {
        reset_eso(measurement);
        output = NAN;
        fill_debug(debug, target_filtered, measurement_filtered, adrc_output, ff_output, raw_output, NAN,
                   native_output, blend, motor_limited, output_limited, slew_limited, antiwindup_active, external_leak_active, false);
        return false;
    }

    output = applied_output;
    fill_debug(debug, target_filtered, measurement_filtered, adrc_output, ff_output, raw_output, applied_output,
               native_output, blend, motor_limited, output_limited, slew_limited, antiwindup_active, external_leak_active, true);
    return true;
}

bool AC_ADRC::update_shadow(float target,
                            float measurement,
                            float observer_input,
                            bool motor_limited,
                            float external_leak_fraction,
                            float& candidate_output,
                            ShadowDebug* debug,
                            const SecondOrderInput* second_order)
{
    candidate_output = NAN;
    reset_shadow_debug(debug);

    if (!isfinite(target) || !isfinite(measurement) || !isfinite(observer_input) ||
        !validate_shadow_params() || !isfinite(external_leak_fraction) || (external_leak_fraction < 0.0f)) {
        return false;
    }

    const bool use_delayed = second_order_enabled() && second_order != nullptr;
    const bool model_based = use_delayed && second_order->model_based;
    if (use_delayed && (!isfinite(second_order->known_drive) ||
                        !isfinite(second_order->nominal_ff) ||
                        !isfinite(second_order->disturbance_output))) {
        return false;
    }
    if (_flags.reset_filter) {
        _flags.reset_filter = false;
        reset_eso(measurement);
        reset_runtime_state(target, measurement);
        if (model_based) {
            _td_v1 = measurement;
        }
    }

    const float wc = _wc.get();
    const float wo = _wo.get();
    const float b0 = _b0.get();
    const float delta = _delta.get();
    const int8_t order = int8_t(_order.get());

    // Keep the same Heli leaky-I mapping as the active ADRC. This is distinct from
    // actuator/output limiting: it mirrors the native controller's requested slow-state leak.
    const float external_leak = constrain_float(external_leak_fraction, 0.0f, 1.0f);
    const bool external_leak_active = !model_based && external_leak > 0.0f;
    if (external_leak_active) {
        leak_slow_states(external_leak);
    }

    // ORDR=2: exact user-supplied 2-state fst TD on the unfiltered rate target.
    // ORDR=1: retain the original first-order target LPF and feedback law.
    float target_filtered = NAN;
    float td_v2 = 0.0f;
    if (order == 2) {
        if (!update_td(target, target_filtered, td_v2)) {
            reset_eso(measurement);
            reset_filter();
            return false;
        }
    } else {
        target_filtered = apply_lpf(target, _fltt_hz.get(), _target_lpf_state, _target_lpf_initialised);
    }
    const float measurement_notched = apply_notch(measurement);
    const float measurement_filtered = apply_lpf(measurement_notched, _fltg_hz.get(), _measurement_lpf_state, _measurement_lpf_initialised);

    if (!isfinite(target_filtered) || !isfinite(measurement_filtered)) {
        reset_eso(measurement);
        return false;
    }

    // With TD, use v2 directly as the DFF derivative instead of finite-differencing v1.
    float target_derivative = (order == 2) ? td_v2 : 0.0f;
    if ((order == 1) && _last_target_valid) {
        target_derivative = (target_filtered - _last_target_filtered) / _dt;
    }
    _last_target_filtered = target_filtered;
    _last_target_valid = true;

    // Match the active ADRC control law exactly. The result is a diagnostic candidate only.
    const float e1 = target_filtered - _z1;
    const float e2 = (order == 2) ? (td_v2 - _z2) : -_z2;
    const float e = _z1 - measurement_filtered;
    const float sigma = 1.0f / (sq(e) + 1.0f);

    float adrc_output = 0.0f;
    switch (order) {
    case 1:
        adrc_output = (wc * fal(e1, 0.5f, delta) - sigma * _z2) / b0;
        break;

    case 2: {
        const float u0 = sencl(e1, e2, _nlsef_a1.get(), _nlsef_a2.get(),
                               delta, _nlsef_kp.get(), _nlsef_kd.get());
        adrc_output = u0 + (model_based ? second_order->disturbance_output : -_z3 / b0);
        break;
    }

    default:
        return false;
    }

    const float ff_output = _ff.get() * target_filtered + _dff.get() * target_derivative +
                            (model_based ? second_order->nominal_ff : 0.0f);
    const float raw_output = adrc_output + ff_output;
    if (!isfinite(raw_output)) {
        reset_eso(measurement);
        return false;
    }

    // Shadow mode has no actuator output path. Therefore only real mixer/actuator
    // saturation can activate this observer leak; the shadow candidate's own magnitude,
    // output limit, blend factor, and slew rate must not affect its ESO update.
    const bool antiwindup_active = motor_limited;
    const float leak = constrain_float(_aw_leak.get() * _dt, 0.0f, 1.0f);
    const float leak_scale = 1.0f - leak;

    switch (order) {
    case 1: {
        const float fe = fal(e, 0.5f, delta);
        const float beta1 = 2.0f * wo;
        const float beta2 = sq(wo);
        _z1 = _z1 + _dt * (_z2 - beta1 * e + b0 * observer_input);
        if (antiwindup_active) {
            _z2 *= leak_scale;
        } else {
            _z2 = _z2 + _dt * (-beta2 * fe);
        }
        _z3 = 0.0f;
        break;
    }

    case 2: {
        const float drive = use_delayed ? second_order->known_drive : b0 * observer_input;
        if (!update_second_order_eso(e, delta, drive, antiwindup_active, leak_scale, model_based)) {
            reset_eso(measurement);
            reset_filter();
            return false;
        }
        break;
    }
    }

    if (!isfinite(_z1) || !isfinite(_z2) || !isfinite(_z3)) {
        reset_eso(measurement);
        return false;
    }

    candidate_output = raw_output;
    fill_shadow_debug(debug, target_filtered, measurement_filtered, adrc_output, ff_output,
                      raw_output, observer_input, motor_limited, antiwindup_active,
                      external_leak_active, true);
    return true;
}

float AC_ADRC::update_all(float target, float measurement, bool motor_limited)
{
    float output = NAN;
    if (!update_all(target, measurement, motor_limited, 1.0f, 1.0f, NAN, 1.0f, 0.0f, output, nullptr)) {
        return NAN;
    }
    return output;
}

void AC_ADRC::reset_eso(float measurement)
{
    _z1 = isfinite(measurement) ? measurement : 0.0f;
    _z2 = 0.0f;
    _z3 = 0.0f;
}

void AC_ADRC::reset_filter()
{
    _flags.reset_filter = true;
    // MATLAB persistent v1,v2 initial state after reset.
    _td_v1 = 0.0f;
    _td_v2 = 0.0f;
    _target_lpf_initialised = false;
    _measurement_lpf_initialised = false;
    _last_target_valid = false;
    _notch_x1 = 0.0f;
    _notch_x2 = 0.0f;
    _notch_y1 = 0.0f;
    _notch_y2 = 0.0f;
    _last_output = 0.0f;
    _last_output_valid = false;
}

void AC_ADRC::set_notch_sample_rate(float sample_rate_hz)
{
    if (is_positive(sample_rate_hz) && isfinite(sample_rate_hz)) {
        _notch_sample_rate_hz = sample_rate_hz;
        _notch_x1 = 0.0f;
        _notch_x2 = 0.0f;
        _notch_y1 = 0.0f;
        _notch_y2 = 0.0f;
    }
}

void AC_ADRC::rotate_slow_states_xy(AC_ADRC& y_axis, float cos_yaw, float sin_yaw,
                                    float b_rp, float b_pr)
{
    if (!isfinite(cos_yaw) || !isfinite(sin_yaw)) {
        return;
    }
    const bool x_second = second_order_enabled();
    const bool y_second = y_axis.second_order_enabled();
    if (!x_second && !y_second) {
        const float x = _z2 * cos_yaw - y_axis._z2 * sin_yaw;
        y_axis._z2 = _z2 * sin_yaw + y_axis._z2 * cos_yaw;
        _z2 = x;
        return;
    }
    if (!x_second || !y_second) {
        return;
    }
    // z2 is angular acceleration in second order; do not rotate it as a PID I-term.
    // Transform residual disturbances to equivalent mixer offsets, rotate the offsets,
    // then transform back. This also handles unequal B0 and cross-axis input gains.
    const float br = get_b0();
    const float bp = y_axis.get_b0();
    const float det = br * bp - b_rp * b_pr;
    if (!isfinite(det) || !is_positive(br) || !is_positive(bp) || fabsf(det) < 1.0e-6f) {
        return;
    }
    const float xr = (bp * _z3 - b_rp * y_axis._z3) / det;
    const float xp = (br * y_axis._z3 - b_pr * _z3) / det;
    const float rr = xr * cos_yaw - xp * sin_yaw;
    const float rp = xr * sin_yaw + xp * cos_yaw;
    _z3 = br * rr + b_rp * rp;
    y_axis._z3 = b_pr * rr + bp * rp;
}

bool AC_ADRC::update_second_order_eso(float e, float delta, float known_drive,
                                     bool antiwindup_active, float leak_scale, bool model_based)
{
    const float fe = fal(e, 0.5f, delta);
    const float fe1 = fal(e, 0.25f, delta);
    _z1 += _dt * (_z2 - _eso_beta1.get() * e);
    _z2 += _dt * (_z3 - _eso_beta2.get() * fe + known_drive);
    _z3 += _dt * (-_eso_beta3.get() * fe1);
    if (antiwindup_active) {
        // In model mode z2 is a physical state. Only the residual disturbance
        // can be leaked; the known actuator dynamics are never scaled away.
        if (!model_based) {
            _z2 *= leak_scale;
        }
        _z3 *= leak_scale;
    }
    return isfinite(_z1) && isfinite(_z2) && isfinite(_z3);
}

bool AC_ADRC::validate_params(float output_limit, float output_scale) const
{
    const float wc = _wc.get();
    const float wo = _wo.get();
    const float b0 = _b0.get();
    const float delta = _delta.get();
    const int8_t order = int8_t(_order.get());
    const float limit = _limit.get();
    const float fltt = _fltt_hz.get();
    const float fltg = _fltg_hz.get();
    const float nfrq = _nfrq_hz.get();
    const float nbw = _nbw_hz.get();
    const float smax = _smax.get();
    const float aw_leak = _aw_leak.get();

    // Independent second-order ESO gains; WO is only required in first-order mode.
    if ((order == 2) && (!isfinite(_eso_beta1.get()) || !is_positive(_eso_beta1.get()) ||
                         !isfinite(_eso_beta2.get()) || !is_positive(_eso_beta2.get()) ||
                         !isfinite(_eso_beta3.get()) || !is_positive(_eso_beta3.get()))) {
        return false;
    }

    // Parameters introduced for the user's second-order TD/SENCL, independently tuned.
    if ((order == 2) && (!isfinite(_td_r.get()) || !is_positive(_td_r.get()) ||
                         !isfinite(_td_h0.get()) || !is_positive(_td_h0.get()) ||
                         !isfinite(_nlsef_kp.get()) || !is_positive(_nlsef_kp.get()) ||
                         !isfinite(_nlsef_kd.get()) || (_nlsef_kd.get() < 0.0f) ||
                         !isfinite(_nlsef_a1.get()) || (_nlsef_a1.get() <= 0.0f) || (_nlsef_a1.get() > 1.0f) ||
                         !isfinite(_nlsef_a2.get()) || (_nlsef_a2.get() <= 0.0f) || (_nlsef_a2.get() > 1.0f))) {
        return false;
    }

    if (!is_positive(_dt) || !isfinite(_dt)) {
        return false;
    }
    if ((order == 1) && (!isfinite(wc) || !is_positive(wc) || !isfinite(wo) || !is_positive(wo))) {
        return false;
    }
    if (!isfinite(b0) || !is_positive(b0) || !isfinite(delta) || !is_positive(delta)) {
        return false;
    }
    if ((order != 1) && (order != 2)) {
        return false;
    }
    if (!isfinite(limit) || (limit < 0.0f)) {
        return false;
    }
    if (!isfinite(output_limit) || !is_positive(fabsf(output_limit))) {
        return false;
    }
    if (!isfinite(output_scale) || (output_scale < 0.0f) || (output_scale > 1.0f)) {
        return false;
    }
    if (!isfinite(fltt) || (fltt < 0.0f) || !isfinite(fltg) || (fltg < 0.0f)) {
        return false;
    }
    if (!isfinite(nfrq) || (nfrq < 0.0f) || !isfinite(nbw) || (nbw < 0.0f)) {
        return false;
    }
    if (!isfinite(smax) || (smax < 0.0f) || !isfinite(aw_leak) || (aw_leak < 0.0f)) {
        return false;
    }
    return true;
}

bool AC_ADRC::validate_shadow_params() const
{
    const float wc = _wc.get();
    const float wo = _wo.get();
    const float b0 = _b0.get();
    const float delta = _delta.get();
    const int8_t order = int8_t(_order.get());
    const float fltt = _fltt_hz.get();
    const float fltg = _fltg_hz.get();
    const float nfrq = _nfrq_hz.get();
    const float nbw = _nbw_hz.get();
    const float ff = _ff.get();
    const float dff = _dff.get();
    const float aw_leak = _aw_leak.get();

    // Independent second-order ESO gains; WO is only required in first-order mode.
    if ((order == 2) && (!isfinite(_eso_beta1.get()) || !is_positive(_eso_beta1.get()) ||
                         !isfinite(_eso_beta2.get()) || !is_positive(_eso_beta2.get()) ||
                         !isfinite(_eso_beta3.get()) || !is_positive(_eso_beta3.get()))) {
        return false;
    }

    // Parameters introduced for the user's second-order TD/SENCL, independently tuned.
    if ((order == 2) && (!isfinite(_td_r.get()) || !is_positive(_td_r.get()) ||
                         !isfinite(_td_h0.get()) || !is_positive(_td_h0.get()) ||
                         !isfinite(_nlsef_kp.get()) || !is_positive(_nlsef_kp.get()) ||
                         !isfinite(_nlsef_kd.get()) || (_nlsef_kd.get() < 0.0f) ||
                         !isfinite(_nlsef_a1.get()) || (_nlsef_a1.get() <= 0.0f) || (_nlsef_a1.get() > 1.0f) ||
                         !isfinite(_nlsef_a2.get()) || (_nlsef_a2.get() <= 0.0f) || (_nlsef_a2.get() > 1.0f))) {
        return false;
    }

    if (!is_positive(_dt) || !isfinite(_dt) ||
        ((order == 1) && (!isfinite(wc) || !is_positive(wc) ||
                          !isfinite(wo) || !is_positive(wo))) ||
        !isfinite(b0) || !is_positive(b0) ||
        !isfinite(delta) || !is_positive(delta) ||
        ((order != 1) && (order != 2)) ||
        !isfinite(fltt) || (fltt < 0.0f) ||
        !isfinite(fltg) || (fltg < 0.0f) ||
        !isfinite(nfrq) || (nfrq < 0.0f) ||
        !isfinite(nbw) || (nbw < 0.0f) ||
        !isfinite(ff) || !isfinite(dff) ||
        !isfinite(aw_leak) || (aw_leak < 0.0f)) {
        return false;
    }
    return true;
}

void AC_ADRC::reset_shadow_debug(ShadowDebug* debug) const
{
    if (debug == nullptr) {
        return;
    }
    debug->target_filtered = NAN;
    debug->measurement_filtered = NAN;
    debug->adrc_output = NAN;
    debug->ff_output = NAN;
    debug->raw_output = NAN;
    debug->observer_input = NAN;
    debug->motor_limited = false;
    debug->antiwindup_active = false;
    debug->external_leak_active = false;
    debug->valid = false;
}

void AC_ADRC::fill_shadow_debug(ShadowDebug* debug,
                                float target_filtered,
                                float measurement_filtered,
                                float adrc_output,
                                float ff_output,
                                float raw_output,
                                float observer_input,
                                bool motor_limited,
                                bool antiwindup_active,
                                bool external_leak_active,
                                bool valid) const
{
    if (debug == nullptr) {
        return;
    }
    debug->target_filtered = target_filtered;
    debug->measurement_filtered = measurement_filtered;
    debug->adrc_output = adrc_output;
    debug->ff_output = ff_output;
    debug->raw_output = raw_output;
    debug->observer_input = observer_input;
    debug->motor_limited = motor_limited;
    debug->antiwindup_active = antiwindup_active;
    debug->external_leak_active = external_leak_active;
    debug->valid = valid;
}

float AC_ADRC::apply_lpf(float input, float cutoff_hz, float& state, bool& initialised) const
{
    if (!initialised || !isfinite(state)) {
        state = input;
        initialised = true;
        return state;
    }

    if (!is_positive(cutoff_hz)) {
        state = input;
        return input;
    }

    const float rc = 1.0f / (ADRC_TWO_PI * cutoff_hz);
    const float alpha = constrain_float(_dt / (_dt + rc), 0.0f, 1.0f);
    state += alpha * (input - state);
    return state;
}

float AC_ADRC::apply_notch(float input)
{
    const float center_hz = _nfrq_hz.get();
    const float bandwidth_hz = _nbw_hz.get();
    const float sample_rate_hz = is_positive(_notch_sample_rate_hz) ? _notch_sample_rate_hz : (is_positive(_dt) ? 1.0f / _dt : 0.0f);

    if (!is_positive(center_hz) || !is_positive(bandwidth_hz) || !is_positive(sample_rate_hz) ||
        (bandwidth_hz >= center_hz) || (center_hz >= 0.45f * sample_rate_hz)) {
        _notch_x1 = input;
        _notch_x2 = input;
        _notch_y1 = input;
        _notch_y2 = input;
        return input;
    }

    const float q = center_hz / bandwidth_hz;
    if (!is_positive(q)) {
        return input;
    }

    const float w0 = ADRC_TWO_PI * center_hz / sample_rate_hz;
    const float cw0 = cosf(w0);
    const float sw0 = sinf(w0);
    const float alpha = sw0 / (2.0f * q);
    const float a0 = 1.0f + alpha;

    if (is_zero(a0)) {
        return input;
    }

    const float b0 = 1.0f / a0;
    const float b1 = (-2.0f * cw0) / a0;
    const float b2 = 1.0f / a0;
    const float a1 = (-2.0f * cw0) / a0;
    const float a2 = (1.0f - alpha) / a0;

    const float output = b0 * input + b1 * _notch_x1 + b2 * _notch_x2 - a1 * _notch_y1 - a2 * _notch_y2;

    _notch_x2 = _notch_x1;
    _notch_x1 = input;
    _notch_y2 = _notch_y1;
    _notch_y1 = isfinite(output) ? output : input;

    return _notch_y1;
}

void AC_ADRC::reset_runtime_state(float target, float measurement)
{
    _target_lpf_state = target;
    _measurement_lpf_state = measurement;
    _last_target_filtered = target;
    _target_lpf_initialised = true;
    _measurement_lpf_initialised = true;
    _last_target_valid = false;
    _td_v1 = 0.0f;
    _td_v2 = 0.0f;
    _notch_x1 = measurement;
    _notch_x2 = measurement;
    _notch_y1 = measurement;
    _notch_y2 = measurement;
    _last_output = 0.0f;
    _last_output_valid = false;
}

void AC_ADRC::reset_debug(UpdateDebug* debug) const
{
    if (debug == nullptr) {
        return;
    }
    debug->target_filtered = NAN;
    debug->measurement_filtered = NAN;
    debug->adrc_output = NAN;
    debug->ff_output = NAN;
    debug->raw_output = NAN;
    debug->applied_output = NAN;
    debug->native_output = NAN;
    debug->custom_blend = NAN;
    debug->motor_limited = false;
    debug->output_limited = false;
    debug->slew_limited = false;
    debug->antiwindup_active = false;
    debug->external_leak_active = false;
    debug->valid = false;
}

void AC_ADRC::fill_debug(UpdateDebug* debug,
                         float target_filtered,
                         float measurement_filtered,
                         float adrc_output,
                         float ff_output,
                         float raw_output,
                         float applied_output,
                         float native_output,
                         float custom_blend,
                         bool motor_limited,
                         bool output_limited,
                         bool slew_limited,
                         bool antiwindup_active,
                         bool external_leak_active,
                         bool valid) const
{
    if (debug == nullptr) {
        return;
    }
    debug->target_filtered = target_filtered;
    debug->measurement_filtered = measurement_filtered;
    debug->adrc_output = adrc_output;
    debug->ff_output = ff_output;
    debug->raw_output = raw_output;
    debug->applied_output = applied_output;
    debug->native_output = native_output;
    debug->custom_blend = custom_blend;
    debug->motor_limited = motor_limited;
    debug->output_limited = output_limited;
    debug->slew_limited = slew_limited;
    debug->antiwindup_active = antiwindup_active;
    debug->external_leak_active = external_leak_active;
    debug->valid = valid;
}

void AC_ADRC::leak_slow_states(float leak_fraction)
{
    const float leak_scale = 1.0f - constrain_float(leak_fraction, 0.0f, 1.0f);
    _z2 *= leak_scale;
    _z3 *= leak_scale;
}

float AC_ADRC::fst(float x1, float x2, float r, float h0) const
{
    // Exact branch equations in the supplied MATLAB fst(x1,x2,r,h0).
    const float y = x1 + x2 * h0;
    const float d = r * h0;
    const float d0 = d * h0;
    const float a0 = sqrtf(sq(d) + 8.0f * r * fabsf(y));
    const float a = (fabsf(y) > d0)
        ? x2 + 0.5f * (a0 - d) * sign(y)
        : x2 + y / h0;
    return (fabsf(a) > d) ? -r * sign(a) : -r * a / d;
}

bool AC_ADRC::update_td(float target, float& v1, float& v2)
{
    // f = fst(v1-v, v2, r, h0); v1+=dt*v2; v2+=dt*f.
    // Both increments use old states, matching the simultaneous MATLAB assignments.
    const float f = fst(_td_v1 - target, _td_v2, _td_r.get(), _td_h0.get());
    const float next_v1 = _td_v1 + _dt * _td_v2;
    const float next_v2 = _td_v2 + _dt * f;
    if (!isfinite(next_v1) || !isfinite(next_v2)) {
        return false;
    }
    _td_v1 = next_v1;
    _td_v2 = next_v2;
    v1 = next_v1;
    v2 = next_v2;
    return true;
}

float AC_ADRC::sencl(float e1, float e2, float a1, float a2, float delta, float kp, float kd) const
{
    return kp * fal(e1, a1, delta) + kd * fal(e2, a2, delta);
}

float AC_ADRC::fal(float e, float alpha, float delta) const
{
    if (!is_positive(delta)) {
        return e;
    }
    if (fabsf(e) < delta) {
        return e / powf(delta, 1.0f - alpha);
    }
    return powf(fabsf(e), alpha) * sign(e);
}

float AC_ADRC::sign(float x) const
{
    if (x > 0.0f) {
        return 1.0f;
    }
    if (x < 0.0f) {
        return -1.0f;
    }
    return 0.0f;
}
