#include "mode.h"
#include "ArduParaGlider.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQStabilize::_enter()
{
    quadplane.throttle_wait = false;
    return true;
}

void ModeQStabilize::update()
{
    // set nav_roll and nav_pitch using sticks
    // Beware that QuadPlane::tailsitter_check_input (called from ArduParaGlider::read_radio)
    // may alter the control_in values for roll and yaw, but not the corresponding
    // radio_in values. This means that the results for norm_input would not necessarily
    // be correct for tailsitters, so get_control_in() must be used instead.
    // normalize control_input to [-1,1]
    const float roll_input = (float)paraglider.channel_roll->get_control_in() / paraglider.channel_roll->get_range();
    const float pitch_input = (float)paraglider.channel_pitch->get_control_in() / paraglider.channel_pitch->get_range();

    // then scale to target angles in centidegrees
    if (paraglider.quadplane.tailsitter.active()) {
        // tailsitters are different
        set_tailsitter_roll_pitch(roll_input, pitch_input);
        return;
    }

    if (!paraglider.quadplane.option_is_set(QuadPlane::Option::INGORE_FW_ANGLE_LIMITS_IN_Q_MODES)) {
        // by default angles are also constrained by forward flight limits
        set_limited_roll_pitch(roll_input, pitch_input);
    } else {
        // use angle max for both roll and pitch
        const int16_t angle_max_cd = paraglider.quadplane.attitude_control->lean_angle_max_cd();
        paraglider.nav_roll_cd = roll_input * angle_max_cd;
        paraglider.nav_pitch_cd = pitch_input * angle_max_cd;
    }
}

// quadplane stabilize mode
void ModeQStabilize::run()
{
    const uint32_t now = AP_HAL::millis();
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Tailsitters in FW pull up phase of VTOL transition run FW controllers
        Mode::run();
        return;
    }

    paraglider.quadplane.assign_tilt_to_fwd_thr();

    // special check for ESC calibration in QSTABILIZE
    if (quadplane.esc_calibration != 0) {
        quadplane.run_esc_calibration();
        paraglider.stabilize_roll();
        paraglider.stabilize_pitch();
        return;
    }

    // normal QSTABILIZE mode
    float pilot_throttle_scaled = quadplane.get_pilot_throttle();
    quadplane.hold_stabilize(pilot_throttle_scaled);

    // Stabilize with fixed wing surfaces
    paraglider.stabilize_roll();
    paraglider.stabilize_pitch();

    // Center rudder
    output_rudder_and_steering(0.0);
}

// set the desired roll and pitch for a tailsitter
void ModeQStabilize::set_tailsitter_roll_pitch(const float roll_input, const float pitch_input)
{
    // separate limit for roll, if set
    if (paraglider.quadplane.tailsitter.max_roll_angle > 0) {
        // roll param is in degrees not centidegrees
        paraglider.nav_roll_cd = paraglider.quadplane.tailsitter.max_roll_angle * 100.0f * roll_input;
    } else {
        paraglider.nav_roll_cd = roll_input * paraglider.quadplane.attitude_control->lean_angle_max_cd();
    }

    // angle max for tailsitter pitch
    paraglider.nav_pitch_cd = pitch_input * paraglider.quadplane.attitude_control->lean_angle_max_cd();
    paraglider.quadplane.transition->set_VTOL_roll_pitch_limit(paraglider.nav_roll_cd, paraglider.nav_pitch_cd);
}

// set the desired roll and pitch for normal quadplanes, also limited by forward flight limits
void ModeQStabilize::set_limited_roll_pitch(const float roll_input, const float pitch_input)
{
    const int16_t angle_max_cd = paraglider.quadplane.attitude_control->lean_angle_max_cd();
    paraglider.nav_roll_cd = roll_input * MIN(paraglider.roll_limit_cd, angle_max_cd);
    // pitch is further constrained by PTCH_LIM_MIN/MAX which may impose
    // tighter (possibly asymmetrical) limits than Q_ANGLE_MAX
    if (pitch_input > 0) {
        paraglider.nav_pitch_cd = pitch_input * MIN(paraglider.aparm.pitch_limit_max*100, angle_max_cd);
    } else {
        paraglider.nav_pitch_cd = pitch_input * MIN(-paraglider.pitch_limit_min*100, angle_max_cd);
    }
}

#endif
