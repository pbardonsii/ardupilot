#include "mode.h"
#include "ArduParaGlider.h"

bool ModeRTL::_enter()
{
    paraglider.prev_WP_loc = paraglider.current_loc;
    paraglider.do_RTL(paraglider.get_RTL_altitude_cm());
    paraglider.rtl.done_climb = false;
#if HAL_QUADPLANE_ENABLED
    paraglider.vtol_approach_s.approach_stage = ArduParaGlider::VTOLApproach::Stage::RTL;

    // Quadplane specific checks
    if (paraglider.quadplane.available()) {
        // treat RTL as QLAND if we are in guided wait takeoff state, to cope
        // with failsafes during GUIDED->AUTO takeoff sequence
        if (paraglider.quadplane.guided_wait_takeoff_on_mode_enter) {
            paraglider.set_mode(paraglider.mode_qland, ModeReason::QLAND_INSTEAD_OF_RTL);
            return true;
        }

        // if Q_RTL_MODE is QRTL always, immediately switch to QRTL mode
        if (paraglider.quadplane.rtl_mode == QuadPlane::RTL_MODE::QRTL_ALWAYS) {
            paraglider.set_mode(paraglider.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL);
            return true;
        }

        // if VTOL landing is expected and quadplane motors are active and within QRTL radius and under QRTL altitude then switch to QRTL
        const bool vtol_landing = (paraglider.quadplane.rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL) || (paraglider.quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL);
        if (vtol_landing && (quadplane.motors->get_desired_spool_state() == AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED)) {
            int32_t alt_cm;
            if ((paraglider.current_loc.get_distance(paraglider.next_WP_loc) < paraglider.mode_qrtl.get_VTOL_return_radius()) &&
                paraglider.current_loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, alt_cm) && (alt_cm < paraglider.quadplane.qrtl_alt_m*100)) {
                paraglider.set_mode(paraglider.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL);
                return true;
            }
        }
    }
#endif

    return true;
}

void ModeRTL::update()
{
    paraglider.calc_nav_roll();
    paraglider.calc_nav_pitch();
    paraglider.calc_throttle();

    bool alt_threshold_reached = false;
    if (paraglider.flight_option_enabled(FlightOptions::CLIMB_BEFORE_TURN)) {
        // Climb to RTL_ALTITUDE before turning. This overrides RTL_CLIMB_MIN.
        alt_threshold_reached = paraglider.current_loc.alt > paraglider.next_WP_loc.alt;
    } else if (paraglider.g2.rtl_climb_min > 0) {
        /*
           when RTL first starts limit bank angle to LEVEL_ROLL_LIMIT
           until we have climbed by RTL_CLIMB_MIN meters
           */
        alt_threshold_reached = (paraglider.current_loc.alt - paraglider.prev_WP_loc.alt)*0.01 > paraglider.g2.rtl_climb_min;
    } else {
        return;
    }

    if (!paraglider.rtl.done_climb && alt_threshold_reached) {
        paraglider.prev_WP_loc = paraglider.current_loc;
        paraglider.setup_alt_slope();
        paraglider.rtl.done_climb = true;
    }
    if (!paraglider.rtl.done_climb) {
        // Constrain the roll limit as a failsafe, that way if something goes wrong the paraglider will
        // eventually turn back and go to RTL instead of going perfectly straight. This also leaves
        // some leeway for fighting wind.
        paraglider.roll_limit_cd = MIN(paraglider.roll_limit_cd, paraglider.g.level_roll_limit*100);
        paraglider.nav_roll_cd = constrain_int32(paraglider.nav_roll_cd, -paraglider.roll_limit_cd, paraglider.roll_limit_cd);
    }
}

void ModeRTL::navigate()
{
#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.available()) {
        if (paraglider.quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL) {
            // VTOL approach landing
            AP_Mission::Mission_Command cmd;
            cmd.content.location = paraglider.next_WP_loc;
            paraglider.verify_landing_vtol_approach(cmd);
            if (paraglider.vtol_approach_s.approach_stage == ArduParaGlider::VTOLApproach::Stage::VTOL_LANDING) {
                paraglider.set_mode(paraglider.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL);
            }
            return;
        }

        if ((AP_HAL::millis() - paraglider.last_mode_change_ms > 1000) && switch_QRTL()) {
            return;
        }
    }
#endif

    uint16_t radius = abs(paraglider.g.rtl_radius);
    if (radius > 0) {
        paraglider.loiter.direction = (paraglider.g.rtl_radius < 0) ? -1 : 1;
    }

    paraglider.update_loiter(radius);

    if (!paraglider.auto_state.checked_for_autoland) {
        if ((paraglider.g.rtl_autoland == RtlAutoland::RTL_IMMEDIATE_DO_LAND_START) ||
            (paraglider.g.rtl_autoland == RtlAutoland::RTL_THEN_DO_LAND_START &&
            paraglider.reached_loiter_target() && 
            labs(paraglider.calc_altitude_error_cm()) < 1000)) {
                // we've reached the RTL point, see if we have a landing sequence
                if (paraglider.have_position && paraglider.mission.jump_to_landing_sequence(paraglider.current_loc)) {
                    // switch from RTL -> AUTO
                    paraglider.mission.set_force_resume(true);
                    if (paraglider.set_mode(paraglider.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                        // return here so we don't change the radius and don't run the rtl update_loiter()
                        return;
                    }
                    // mode change failed, revert force resume flag
                    paraglider.mission.set_force_resume(false);
                }

                // prevent running the expensive jump_to_landing_sequence
                // on every loop
                paraglider.auto_state.checked_for_autoland = true;

        } else if (paraglider.g.rtl_autoland == RtlAutoland::DO_RETURN_PATH_START) {
            if (paraglider.have_position && paraglider.mission.jump_to_closest_mission_leg(paraglider.current_loc)) {
                paraglider.mission.set_force_resume(true);
                if (paraglider.set_mode(paraglider.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                    // return here so we don't change the radius and don't run the rtl update_loiter()
                    return;
                }
                // mode change failed, revert force resume flag
                paraglider.mission.set_force_resume(false);
            }
            paraglider.auto_state.checked_for_autoland = true;
        }
    }
}

#if HAL_QUADPLANE_ENABLED
// Switch to QRTL if enabled and within radius
bool ModeRTL::switch_QRTL()
{
    if (paraglider.quadplane.rtl_mode != QuadPlane::RTL_MODE::SWITCH_QRTL) {
        return false;
    }

    uint16_t qrtl_radius = abs(paraglider.g.rtl_radius);
    if (qrtl_radius == 0) {
        qrtl_radius = abs(paraglider.aparm.loiter_radius);
    }

    if (paraglider.nav_controller->reached_loiter_target() ||
         paraglider.current_loc.past_interval_finish_line(paraglider.prev_WP_loc, paraglider.next_WP_loc) ||
         paraglider.auto_state.wp_distance < MAX(qrtl_radius, paraglider.quadplane.stopping_distance_m())) {
        /*
          for a quadplane in RTL mode we switch to QRTL when we
          are within the maximum of the stopping distance and the
          RTL_RADIUS
         */
        paraglider.set_mode(paraglider.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL);
        return true;
    }

    return false;
}

#endif  // HAL_QUADPLANE_ENABLED
