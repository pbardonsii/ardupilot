#include "mode.h"
#include "ArduParaGlider.h"

bool ModeAuto::_enter()
{
#if HAL_QUADPLANE_ENABLED
    // check if we should refuse auto mode due to a missing takeoff in
    // guided_wait_takeoff state
    if (paraglider.previous_mode == &paraglider.mode_guided &&
        quadplane.guided_wait_takeoff_on_mode_enter) {
        if (!paraglider.mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_ERROR,"Takeoff waypoint required");
            quadplane.guided_wait_takeoff = true;
            return false;
        }
    }
    
    if (paraglider.quadplane.available() && paraglider.quadplane.enable == 2) {
        paraglider.auto_state.vtol_mode = true;
    } else {
        paraglider.auto_state.vtol_mode = false;
    }
#else
    paraglider.auto_state.vtol_mode = false;
#endif
    paraglider.next_WP_loc = paraglider.prev_WP_loc = paraglider.current_loc;
    // start or resume the mission, based on MIS_AUTORESET
    paraglider.mission.start_or_resume();

    if (hal.util->was_watchdog_armed()) {
        if (hal.util->persistent_data.waypoint_num != 0) {
            gcs().send_text(MAV_SEVERITY_INFO, "Watchdog: resume WP %u", hal.util->persistent_data.waypoint_num);
            paraglider.mission.set_current_cmd(hal.util->persistent_data.waypoint_num);
            hal.util->persistent_data.waypoint_num = 0;
        }
    }

#if HAL_SOARING_ENABLED
    paraglider.g2.soaring_controller.init_cruising();
#endif

    return true;
}

void ModeAuto::_exit()
{
    if (paraglider.mission.state() == AP_Mission::MISSION_RUNNING) {
        paraglider.mission.stop();

        bool restart = paraglider.mission.get_current_nav_cmd().id == MAV_CMD_NAV_LAND;
#if HAL_QUADPLANE_ENABLED
        if (paraglider.quadplane.is_vtol_land(paraglider.mission.get_current_nav_cmd().id)) {
            restart = false;
        }
#endif
        if (restart) {
            paraglider.landing.restart_landing_sequence();
        }
    }
    paraglider.auto_state.started_flying_in_auto_ms = 0;
}

void ModeAuto::update()
{
    if (paraglider.mission.state() != AP_Mission::MISSION_RUNNING) {
        // this could happen if AP_Landing::restart_landing_sequence() returns false which would only happen if:
        // restart_landing_sequence() is called when not executing a NAV_LAND or there is no previous nav point
        paraglider.set_mode(paraglider.mode_rtl, ModeReason::MISSION_END);
        gcs().send_text(MAV_SEVERITY_INFO, "Aircraft in auto without a running mission");
        return;
    }

    uint16_t nav_cmd_id = paraglider.mission.get_current_nav_cmd().id;

#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.in_vtol_auto()) {
        paraglider.quadplane.control_auto();
        return;
    }
#endif

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    if (pullup.in_pullup()) {
        return;
    }
#endif

    if (nav_cmd_id == MAV_CMD_NAV_TAKEOFF ||
        (nav_cmd_id == MAV_CMD_NAV_LAND && paraglider.flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING)) {
        paraglider.takeoff_calc_roll();
        paraglider.takeoff_calc_pitch();
        paraglider.takeoff_calc_throttle();
    } else if (nav_cmd_id == MAV_CMD_NAV_LAND) {
        paraglider.calc_nav_roll();
        paraglider.calc_nav_pitch();

        // allow landing to restrict the roll limits
        paraglider.nav_roll_cd = paraglider.landing.constrain_roll(paraglider.nav_roll_cd, paraglider.g.level_roll_limit*100UL);

        if (paraglider.landing.is_throttle_suppressed()) {
            // if landing is considered complete throttle is never allowed, regardless of landing type
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        } else {
            paraglider.calc_throttle();
        }
#if AP_SCRIPTING_ENABLED
    } else if (nav_cmd_id == MAV_CMD_NAV_SCRIPT_TIME) {
        // NAV_SCRIPTING has a desired roll and pitch rate and desired throttle
        paraglider.nav_roll_cd = ahrs.roll_sensor;
        paraglider.nav_pitch_cd = ahrs.pitch_sensor;
#endif
    } else {
        // we are doing normal AUTO flight, the special cases
        // are for takeoff and landing
        if (nav_cmd_id != MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT) {
            paraglider.steer_state.hold_course_cd = -1;
        }
        paraglider.calc_nav_roll();
        paraglider.calc_nav_pitch();
        paraglider.calc_throttle();
    }
}

void ModeAuto::navigate()
{
    if (AP::ahrs().home_is_set()) {
        paraglider.mission.update();
    }
}


bool ModeAuto::does_auto_navigation() const
{
#if AP_SCRIPTING_ENABLED
   return (!paraglider.nav_scripting_active());
#endif
   return true;
}

bool ModeAuto::does_auto_throttle() const
{
#if AP_SCRIPTING_ENABLED
   return (!paraglider.nav_scripting_active());
#endif
   return true;
}

// returns true if the vehicle can be armed in this mode
bool ModeAuto::_pre_arm_checks(size_t buflen, char *buffer) const
{
#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.enabled()) {
        if (paraglider.quadplane.option_is_set(QuadPlane::Option::ONLY_ARM_IN_QMODE_OR_AUTO) &&
                !paraglider.quadplane.is_vtol_takeoff(paraglider.mission.get_current_nav_cmd().id)) {
            hal.util->snprintf(buffer, buflen, "not in VTOL takeoff");
            return false;
        }
        if (!paraglider.mission.starts_with_takeoff_cmd()) {
            hal.util->snprintf(buffer, buflen, "missing takeoff waypoint");
            return false;
        }
    }
#endif
    // Note that this bypasses the base class checks
    return true;
}

bool ModeAuto::is_landing() const
{
    return (paraglider.flight_stage == AP_FixedWing::FlightStage::LAND);
}

void ModeAuto::run()
{
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    if (pullup.in_pullup()) {
        pullup.stabilize_pullup();
        return;
    }
#endif
    
    if (paraglider.mission.get_current_nav_cmd().id == MAV_CMD_NAV_ALTITUDE_WAIT) {

        wiggle_servos();

        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0.0);

        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttle);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleLeft);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleRight);

        // Relax attitude control
        reset_controllers();

    } else {
        // Normal flight, run base class
        Mode::run();

    }
}
