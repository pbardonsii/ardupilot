#include "ArduParaGlider.h"

Mode::Mode() :
    unused_integer{17},
#if HAL_QUADPLANE_ENABLED
    pos_control(paraglider.quadplane.pos_control),
    attitude_control(paraglider.quadplane.attitude_control),
    loiter_nav(paraglider.quadplane.loiter_nav),
    quadplane(paraglider.quadplane),
    poscontrol(paraglider.quadplane.poscontrol),
#endif
    ahrs(paraglider.ahrs)
{
}

void Mode::exit()
{
    // call sub-classes exit
    _exit();
    // stop autotuning if not AUTOTUNE mode
    if (paraglider.control_mode != &paraglider.mode_autotune){
        paraglider.autotune_restore();
    }

}

bool Mode::enter()
{
#if AP_SCRIPTING_ENABLED
    // reset nav_scripting.enabled
    paraglider.nav_scripting.enabled = false;
#endif

    // cancel inverted flight
    paraglider.auto_state.inverted_flight = false;
    
    // cancel waiting for rudder neutral
    paraglider.takeoff_state.waiting_for_rudder_neutral = false;

    // don't cross-track when starting a mission
    paraglider.auto_state.next_wp_crosstrack = false;

    // reset landing check
    paraglider.auto_state.checked_for_autoland = false;

    // zero locked course
    paraglider.steer_state.locked_course_err = 0;
    paraglider.steer_state.locked_course = false;

    // reset crash detection
    paraglider.crash_state.is_crashed = false;
    paraglider.crash_state.impact_detected = false;

    // reset external attitude guidance
    paraglider.guided_state.last_forced_rpy_ms.zero();
    paraglider.guided_state.last_forced_throttle_ms = 0;

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    paraglider.guided_state.target_heading = -4; // radians here are in range -3.14 to 3.14, so a default value needs to be outside that range
    paraglider.guided_state.target_heading_type = GUIDED_HEADING_NONE;
    paraglider.guided_state.target_airspeed_cm = -1; // same as above, although an airspeed of -1 is rare on paraglider.
    paraglider.guided_state.target_alt_time_ms = 0;
    paraglider.guided_state.target_location.set_alt_cm(-1, Location::AltFrame::ABSOLUTE); 
#endif

#if AP_CAMERA_ENABLED
    paraglider.camera.set_is_auto_mode(this == &paraglider.mode_auto);
#endif

    // zero initial pitch and highest airspeed on mode change
    paraglider.auto_state.highest_airspeed = 0;
    paraglider.auto_state.initial_pitch_cd = ahrs.pitch_sensor;

    // disable taildrag takeoff on mode change
    paraglider.auto_state.fbwa_tdrag_takeoff_mode = false;

    // wipe the takeoff rotation complete state
    paraglider.auto_state.rotation_complete = false;

    // start with previous WP at current location
    paraglider.prev_WP_loc = paraglider.current_loc;

    // new mode means new loiter
    paraglider.loiter.start_time_ms = 0;

    // record time of mode change
    paraglider.last_mode_change_ms = AP_HAL::millis();

    // set VTOL auto state
    paraglider.auto_state.vtol_mode = is_vtol_mode();
    paraglider.auto_state.vtol_loiter = false;

    // initialize speed variable used in AUTO and GUIDED for DO_CHANGE_SPEED commands
    paraglider.new_airspeed_cm = -1;
    
    // clear postponed long failsafe if mode change (from GCS) occurs before recall of long failsafe
    paraglider.long_failsafe_pending = false;

#if HAL_QUADPLANE_ENABLED
    quadplane.mode_enter();
#endif

#if AP_TERRAIN_AVAILABLE
    paraglider.target_altitude.terrain_following_pending = false;
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    paraglider.g2.systemid.stop();
#endif

    // disable auto mode servo idle during altitude wait command
    paraglider.auto_state.idle_mode = false;

    bool enter_result = _enter();

    if (enter_result) {
        // -------------------
        // these must be done AFTER _enter() because they use the results to set more flags

        // start with throttle suppressed in auto_throttle modes
        paraglider.throttle_suppressed = does_auto_throttle();
#if HAL_ADSB_ENABLED
        paraglider.adsb.set_is_auto_mode(does_auto_navigation());
#endif

        // set the nav controller stale AFTER _enter() so that we can check if we're currently in a loiter during the mode change
        paraglider.nav_controller->set_data_is_stale();

        // reset steering integrator on mode change
        paraglider.steerController.reset_I();

        // update RC failsafe, as mode change may have necessitated changing the failsafe throttle
        paraglider.control_failsafe();

#if AP_FENCE_ENABLED
        // pilot requested flight mode change during a fence breach indicates pilot is attempting to manually recover
        // this flight mode change could be automatic (i.e. fence, battery, GPS or GCS failsafe)
        // but it should be harmless to disable the fence temporarily in these situations as well
        paraglider.fence.manual_recovery_start();
#endif
        //reset mission if in landing sequence, disarmed, not flying, and have changed to a non-autothrottle mode to clear prearm
        if (paraglider.mission.get_in_landing_sequence_flag() &&
            !paraglider.is_flying() && !paraglider.arming.is_armed_and_safety_off() &&
            !paraglider.control_mode->does_auto_navigation()) {
           GCS_SEND_TEXT(MAV_SEVERITY_INFO, "In landing sequence: mission reset");
           paraglider.mission.reset();
        }

        // Make sure the flight stage is correct for the new mode
        paraglider.update_flight_stage();
        
        // reset landing state
        paraglider.landing.reset();


#if HAL_QUADPLANE_ENABLED
        if (quadplane.enabled()) {
            float aspeed;
            bool have_airspeed = quadplane.ahrs.airspeed_EAS(aspeed);
            quadplane.assisted_flight = quadplane.assist.should_assist(aspeed, have_airspeed);
        }

        if (is_vtol_mode() && !quadplane.tailsitter.enabled()) {
            // if flying inverted and entering a VTOL mode cancel
            // inverted flight
            paraglider.inverted_flight = false;
        }
#endif
    }

    return enter_result;
}

bool Mode::is_vtol_man_throttle() const
{
#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.tailsitter.is_in_fw_flight() &&
        paraglider.quadplane.assisted_flight) {
        // We are a tailsitter that has fully transitioned to Q-assisted forward flight.
        // In this case the forward throttle directly drives the vertical throttle so
        // set vertical throttle state to match the forward throttle state. Confusingly the booleans are inverted,
        // forward throttle uses 'does_auto_throttle' whereas vertical uses 'is_vtol_man_throttle'.
        return !does_auto_throttle();
    }
#endif
    return false;
}

void Mode::update_target_altitude()
{
    Location target_location;

    if (paraglider.landing.is_flaring()) {
        // during a landing flare, use TECS_LAND_SINK as a target sink
        // rate, and ignores the target altitude
        paraglider.set_target_altitude_location(paraglider.next_WP_loc);
    } else if (paraglider.landing.is_on_approach()) {
        paraglider.landing.setup_landing_glide_slope(paraglider.prev_WP_loc, paraglider.next_WP_loc, paraglider.current_loc, paraglider.target_altitude.offset_cm);
#if AP_RANGEFINDER_ENABLED
        paraglider.landing.adjust_landing_slope_for_rangefinder_bump(paraglider.rangefinder_state, paraglider.prev_WP_loc, paraglider.next_WP_loc, paraglider.current_loc, paraglider.auto_state.wp_distance, paraglider.target_altitude.offset_cm);
#endif
    } else if (paraglider.landing.get_target_altitude_location(target_location)) {
        paraglider.set_target_altitude_location(target_location);
#if HAL_SOARING_ENABLED
    } else if (paraglider.g2.soaring_controller.is_active() && paraglider.g2.soaring_controller.get_throttle_suppressed()) {
        // Reset target alt to current alt, to prevent large altitude errors when gliding.
        paraglider.set_target_altitude_location(paraglider.current_loc);
        paraglider.reset_offset_altitude();
#endif
    } else if (paraglider.reached_loiter_target()) {
        // once we reach a loiter target then lock to the final
        // altitude target
        paraglider.set_target_altitude_location(paraglider.next_WP_loc);
#if AP_TERRAIN_AVAILABLE
    } else if (paraglider.next_WP_loc.terrain_alt &&
               paraglider.set_target_altitude_proportion_terrain()) {
        // special case for target as terrain relative handled inside
        // set_target_altitude_proportion_terrain
#endif
    } else if (paraglider.target_altitude.offset_cm != 0 &&
               !paraglider.current_loc.past_interval_finish_line(paraglider.prev_WP_loc, paraglider.next_WP_loc)) {
        // control climb/descent rate
        paraglider.set_target_altitude_proportion(paraglider.next_WP_loc, 1.0f-paraglider.auto_state.wp_proportion);

        // stay within the range of the start and end locations in altitude
        paraglider.constrain_target_altitude_location(paraglider.next_WP_loc, paraglider.prev_WP_loc);
    } else {
        paraglider.set_target_altitude_location(paraglider.next_WP_loc);
    }
}

// returns true if the vehicle can be armed in this mode
bool Mode::pre_arm_checks(size_t buflen, char *buffer) const
{
    if (!_pre_arm_checks(buflen, buffer)) {
        if (strlen(buffer) == 0) {
            // If no message is provided add a generic one
            hal.util->snprintf(buffer, buflen, "mode not armable");
        }
        return false;
    }

    return true;
}

// Auto and Guided do not call this to bypass the q-mode check.
bool Mode::_pre_arm_checks(size_t buflen, char *buffer) const
{
#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.enabled() && !is_vtol_mode() &&
            paraglider.quadplane.option_is_set(QuadPlane::Option::ONLY_ARM_IN_QMODE_OR_AUTO)) {
        hal.util->snprintf(buffer, buflen, "not Q mode");
        return false;
    }
#endif
    return true;
}

void Mode::run()
{
    // Direct stick mixing functionality has been removed, so as not to remove all stick mixing from the user completely
    // the old direct option is now used to enable fbw mixing, this is easier than doing a param conversion.
    switch ((StickMixing)paraglider.g.stick_mixing) {
        case StickMixing::FBW:
        case StickMixing::FBW_NO_PITCH:
        case StickMixing::DIRECT_REMOVED:
            paraglider.stabilize_stick_mixing_fbw();
            break;
        case StickMixing::NONE:
        case StickMixing::VTOL_YAW:
            break;
    }
    paraglider.stabilize_roll();
    paraglider.stabilize_pitch();
    paraglider.stabilize_yaw();
}

// Reset rate and steering controllers
void Mode::reset_controllers()
{
    // reset integrators
    paraglider.rollController.reset_I();
    paraglider.pitchController.reset_I();
    paraglider.yawController.reset_I();

    // reset steering controls
    paraglider.steer_state.locked_course = false;
    paraglider.steer_state.locked_course_err = 0;

    // reset TECS
    paraglider.TECS_controller.reset();
}

bool Mode::is_taking_off() const
{
    return (paraglider.flight_stage == AP_FixedWing::FlightStage::TAKEOFF);
}

// Helper to output to both k_rudder and k_steering servo functions
void Mode::output_rudder_and_steering(float val)
{
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, val);
    SRV_Channels::set_output_scaled(SRV_Channel::k_steering, val);
}

// Output pilot throttle, this is used in stabilized modes without auto throttle control
// Direct mapping if THR_PASS_STAB is set
// Otherwise apply curve for trim correction if configured
void Mode::output_pilot_throttle()
{
    if (paraglider.g.throttle_passthru_stabilize) {
        // THR_PASS_STAB set, direct mapping
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, paraglider.get_throttle_input(true));
        return;
    }

    // get throttle, but adjust center to output TRIM_THROTTLE if flight option set
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, paraglider.get_adjusted_throttle_input(true));
}

// true if throttle min/max limits should be applied
bool Mode::use_throttle_limits() const
{
#if AP_SCRIPTING_ENABLED
    if (paraglider.nav_scripting_active()) {
        return false;
    }
#endif

    if (this == &paraglider.mode_stabilize ||
        this == &paraglider.mode_training ||
        this == &paraglider.mode_acro ||
        this == &paraglider.mode_fbwa ||
        this == &paraglider.mode_autotune) {
        // a manual throttle mode
        return !paraglider.g.throttle_passthru_stabilize;
    }

    if (is_guided_mode() && paraglider.guided_throttle_passthru) {
        // manual pass through of throttle while in GUIDED
        return false;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        return quadplane.allow_forward_throttle_in_vtol_mode();
    }
#endif

    return true;
}

// true if voltage correction should be applied to throttle
bool Mode::use_battery_compensation() const
{
#if AP_SCRIPTING_ENABLED
    if (paraglider.nav_scripting_active()) {
        return false;
    }
#endif

    if (this == &paraglider.mode_stabilize ||
        this == &paraglider.mode_training ||
        this == &paraglider.mode_acro ||
        this == &paraglider.mode_fbwa ||
        this == &paraglider.mode_autotune) {
        // a manual throttle mode
        return false;
    }

    if (is_guided_mode() && paraglider.guided_throttle_passthru) {
        // manual pass through of throttle while in GUIDED
        return false;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        return false;
    }
#endif

    return true;
}

#if AP_PLANE_SYSTEMID_ENABLED
// Return true if fixed wing system ID should be allowed
bool Mode::allow_fw_systemid() const {

    if (!supports_fw_systemid()) {
        // Mode does not support fw system ID
        return false;
    }

    if (is_taking_off() || is_landing()) {
        // Taking off or landing
        return false;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.available()) {
        if (quadplane.in_assisted_flight()) {
            // VTOL motors assisting
            return false;
        }
        if (!quadplane.transition->complete()) {
            // Still in transition
            return false;
        }
    }
#endif // HAL_QUADPLANE_ENABLED

    return true;
}
#endif // AP_PLANE_SYSTEMID_ENABLED
