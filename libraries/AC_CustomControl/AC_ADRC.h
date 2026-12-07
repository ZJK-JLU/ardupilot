#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

class AC_ADRC {
public:
    AC_ADRC(float b0_default, float dt);

    CLASS_NO_COPY(AC_ADRC);

    struct UpdateDebug {
        float target_filtered;
        float measurement_filtered;
        float adrc_output;
        float ff_output;
        float raw_output;
        float applied_output;
        float native_output;
        float custom_blend;
        bool motor_limited;
        bool output_limited;
        bool slew_limited;
        bool antiwindup_active;
        bool external_leak_active;
        bool valid;
    };

    // Diagnostics for shadow operation.  observer_input is the normalized command
    // actually selected for AP_Motors on this loop; candidate_output is diagnostic
    // only and is never applied to the vehicle.
    struct ShadowDebug {
        float target_filtered;
        float measurement_filtered;
        float adrc_output;
        float ff_output;
        float raw_output;
        float observer_input;
        bool motor_limited;
        bool antiwindup_active;
        bool external_leak_active;
        bool valid;
    };

    // Optional second-order observer input computed from the previously committed
    // roll/pitch actuator command history. The model branch estimates residual
    // disturbance only, not the known rotor dynamics. No effect in ORDR=1.
    struct SecondOrderInput {
        float known_drive = 0.0f;       // nominal d(z2)/dt, including delayed B*u
        float nominal_ff = 0.0f;        // normalized equilibrium feedforward
        float disturbance_output = 0.0f; // bounded, signed compensation command
        bool model_based = false;
    };

    // Run one ADRC rate-loop update.
    // target and measurement are angular rates in rad/s.
    // output_limit is the final absolute mixer-output limit for this axis.
    // output_scale is the final output multiplier, normally 1.0 and less than 1.0 only while spooling.
    // The returned output is the actual value that should be applied to AP_Motors; the ESO is updated
    // using this same applied output so the observer input matches the actuator command.
    bool update_all(float target,
                    float measurement,
                    bool motor_limited,
                    float output_limit,
                    float output_scale,
                    float native_output,
                    float custom_blend,
                    float external_leak_fraction,
                    float& output,
                    UpdateDebug* debug = nullptr,
                    const SecondOrderInput* second_order = nullptr);

    // Shadow update: calculate a candidate ADRC command while updating the ESO with
    // the command that was actually sent to AP_Motors by the currently selected controller.
    // This function has no actuator-output side effects and does not apply ADRC output
    // limits, blend ramps, or slew limits.
    bool update_shadow(float target,
                       float measurement,
                       float observer_input,
                       bool motor_limited,
                       float external_leak_fraction,
                       float& candidate_output,
                       ShadowDebug* debug = nullptr,
                       const SecondOrderInput* second_order = nullptr);

    // Backward-compatible wrapper for older custom code. Prefer the bool-returning overload above.
    float update_all(float target, float measurement, bool motor_limited);

    // Reset ESO states around the current measured angular rate.
    void reset_eso(float measurement);

    // Reset filters, TD states (v1=v2=0 as in the supplied MATLAB), target derivative,
    // notch state and output slew state on the next update.
    void reset_filter();

    // Keep the controller sample time aligned with the custom-control scheduler.
    void set_dt(float dt) { if (is_positive(dt)) { _dt = dt; } }

    // Called by the parent backend from AC_CustomControl::set_notch_sample_rate().
    void set_notch_sample_rate(float sample_rate_hz);

    // Set the default B0 after parent AP_Param defaults are applied. EEPROM-loaded
    // values still override this during AC_CustomControl::init().
    // Newly added second-order Kp/Kd are direct command gains: they are NOT divided by B0.
    // Seed the six axis instances with legacy-equivalent nominal feedback scales (WC=10)
    // before EEPROM values are loaded; user-set KP/KD independently override these seeds.
    void set_b0_default(float b0_default) {
        _b0.set(b0_default);
        _nlsef_kp.set(100.0f / b0_default);
        _nlsef_kd.set(20.0f / b0_default);
    }

    bool second_order_enabled() const { return int8_t(_order.get()) == 2; }
    float get_b0() const { return _b0.get(); }
    float get_td_v1() const { return _td_v1; }
    // Rotate roll/pitch slow ESO states for helicopter piro compensation.  Call on the
    // roll-axis object and pass the pitch-axis object. First order rotates the legacy
    // z2 pair. Second order rotates only equivalent disturbance commands (z3),
    // never the physical angular-acceleration estimates z2. Mixed orders do not rotate.
    // Optional cross terms are the off-diagonal elements of the input matrix B.
    void rotate_slow_states_xy(AC_ADRC& y_axis, float cos_yaw, float sin_yaw,
                               float b_rp = 0.0f, float b_pr = 0.0f);

    // Accessors for logging and diagnosis.
    float get_z1() const { return _z1; }
    float get_z2() const { return _z2; }
    float get_z3() const { return _z3; }
    float get_last_output() const { return _last_output; }

    static const struct AP_Param::GroupInfo var_info[];

protected:
    float fal(float e, float alpha, float delta) const;
    float sign(float x) const;
    // Discrete Han fst tracking differentiator as supplied by the user.
    float fst(float x1, float x2, float r, float h0) const;
    bool update_td(float target, float& v1, float& v2);
    // Second-order nonlinear state-error feedback: u0 = Kp*fal(e1,a1,d) + Kd*fal(e2,a2,d).
    float sencl(float e1, float e2, float a1, float a2, float delta, float kp, float kd) const;
    bool validate_params(float output_limit, float output_scale) const;
    bool validate_shadow_params() const;
    void reset_shadow_debug(ShadowDebug* debug) const;
    void fill_shadow_debug(ShadowDebug* debug,
                           float target_filtered,
                           float measurement_filtered,
                           float adrc_output,
                           float ff_output,
                           float raw_output,
                           float observer_input,
                           bool motor_limited,
                           bool antiwindup_active,
                           bool external_leak_active,
                           bool valid) const;
    float apply_lpf(float input, float cutoff_hz, float& state, bool& initialised) const;
    float apply_notch(float input);
    void reset_runtime_state(float target, float measurement);
    void leak_slow_states(float leak_fraction);
    bool update_second_order_eso(float e, float delta, float known_drive,
                                 bool antiwindup_active, float leak_scale, bool model_based);
    void reset_debug(UpdateDebug* debug) const;
    void fill_debug(UpdateDebug* debug,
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
                    bool valid) const;

    struct ap_adrc_flags {
        bool reset_filter : 1;
    } _flags;

    // Controller parameters.
    AP_Float _wc;          // response bandwidth in rad/s
    AP_Float _wo;          // first-order ESO bandwidth in rad/s
    AP_Float _b0;          // control gain
    AP_Float _limit;       // normalized local controller output limit; 0 disables local limit
    AP_Float _delta;       // fal linear zone length
    AP_Int8  _order;       // ADRC model order: 1 or 2

    // Independent second-order ESO gains.
    AP_Float _eso_beta1;
    AP_Float _eso_beta2;
    AP_Float _eso_beta3;

    // Second-order TD + SENCL parameters only; first-order ADRC remains unchanged.
    AP_Float _td_r;        // fst acceleration parameter, units rad/s^3 for a rate target
    AP_Float _td_h0;       // fst filter integration horizon (seconds), independent of scheduler dt
    AP_Float _nlsef_kp;    // independent SENCL proportional gain, direct normalized command scale
    AP_Float _nlsef_kd;    // independent SENCL derivative gain, direct normalized command scale
    AP_Float _nlsef_a1;    // fal exponent on v1-z1
    AP_Float _nlsef_a2;    // fal exponent on v2-z2

    // Optional terms added for helicopter practical use. Defaults preserve the original ADRC law
    // except for the light target/gyro low-pass filters.
    AP_Float _ff;          // rate feed-forward, normalized output per rad/s
    AP_Float _dff;         // target-rate derivative feed-forward
    AP_Float _fltt_hz;     // target low-pass filter cutoff, Hz; 0 disables
    AP_Float _fltg_hz;     // gyro/measurement low-pass filter cutoff, Hz; 0 disables
    AP_Float _nfrq_hz;     // static measurement notch center frequency, Hz; 0 disables
    AP_Float _nbw_hz;      // static measurement notch bandwidth, Hz
    AP_Float _smax;        // final output slew limit, normalized output per second; 0 disables
    AP_Float _aw_leak;     // anti-windup leak rate for slow ESO states while saturated, 1/s

    // ESO internal variables.
    float _z1;
    float _z2;
    float _z3;

    // Per-instance TD state, separate for active and shadow ADRC and for each axis.
    float _td_v1;
    float _td_v2;

    // Runtime filter and feed-forward state.
    float _target_lpf_state;
    float _measurement_lpf_state;
    float _last_target_filtered;
    bool _target_lpf_initialised;
    bool _measurement_lpf_initialised;
    bool _last_target_valid;

    // Static notch runtime state, direct form I.
    float _notch_x1;
    float _notch_x2;
    float _notch_y1;
    float _notch_y2;
    float _notch_sample_rate_hz;

    // Output slew runtime state.
    float _last_output;
    bool _last_output_valid;

    float _dt;
};
