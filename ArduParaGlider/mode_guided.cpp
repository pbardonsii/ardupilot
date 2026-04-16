#include "mode.h"
#include "ArduParaGlider.h"

bool ModeGuided::_enter()
{
    paraglider.guided_throttle_passthru = false;
    /*
      when entering guided mode we set the target as the current
      location. This matches the behaviour of the copter code
    */
    Location loc{paraglider.current_loc};

#if HAL_QUADPLANE_ENABLED
    if (paraglider.quadplane.guided_mode_enabled()) {
        /*
          if using Q_GUIDED_MODE then project forward by the stopping distance
        */
        loc.offset_bearing(degrees(ahrs.groundspeed_vector().angle()),
                           paraglider.quadplane.stopping_distance_m());
    }
#endif

    // set guided radius to WP_LOITER_RAD on mode change.
    active_radius_m = 0;

    paraglider.set_guided_WP(loc);
    return true;
}

void ModeGuided::update()
{
#if HAL_QUADPLANE_ENABLED
    if (paraglider.auto_state.vtol_loiter && paraglider.quadplane.available()) {
        paraglider.quadplane.guided_update();
        return;
    }
#endif

    // Received an external msg that guides roll within g2.guided_timeout?
    if (paraglider.guided_state.last_forced_rpy_ms.x > 0 &&
            millis() - paraglider.guided_state.last_forced_rpy_ms.x < paraglider.g2.guided_timeout*1000.0f) {
        paraglider.nav_roll_cd = constrain_int32(paraglider.guided_state.forced_rpy_cd.x, -paraglider.roll_limit_cd, paraglider.roll_limit_cd);
        paraglider.update_load_factor();

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // guided_state.target_heading is radians at this point between -pi and pi ( defaults to -4 )
    // This function is used in Guided and AvoidADSB, check for guided
    } else if ((paraglider.control_mode == &paraglider.mode_guided) && (paraglider.guided_state.target_heading_type != GUIDED_HEADING_NONE) ) {
        uint32_t tnow = AP_HAL::millis();
        float delta = (tnow - paraglider.guided_state.target_heading_time_ms) * 1e-3f;
        paraglider.guided_state.target_heading_time_ms = tnow;

        float error = 0.0f;
        if (paraglider.guided_state.target_heading_type == GUIDED_HEADING_HEADING) {
            error = wrap_PI(paraglider.guided_state.target_heading - AP::ahrs().get_yaw_rad());
        } else {
            Vector2f groundspeed = AP::ahrs().groundspeed_vector();
            error = wrap_PI(paraglider.guided_state.target_heading - atan2f(-groundspeed.y, -groundspeed.x) + M_PI);
        }

        float bank_limit = degrees(atanf(paraglider.guided_state.target_heading_accel_limit/GRAVITY_MSS)) * 1e2f;
        bank_limit = MIN(bank_limit, paraglider.roll_limit_cd);

        // push error into AC_PID
        const float desired = paraglider.g2.guidedHeading.update_error(error, delta, paraglider.guided_state.target_heading_limit);

        // Check for output saturation
        paraglider.guided_state.target_heading_limit = fabsf(desired) >= bank_limit;

        paraglider.nav_roll_cd = constrain_int32(desired, -bank_limit, bank_limit);
        paraglider.update_load_factor();

#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    } else {
        paraglider.calc_nav_roll();
    }

    if (paraglider.guided_state.last_forced_rpy_ms.y > 0 &&
            millis() - paraglider.guided_state.last_forced_rpy_ms.y < paraglider.g2.guided_timeout*1000.0f) {
        paraglider.nav_pitch_cd = constrain_int32(paraglider.guided_state.forced_rpy_cd.y, paraglider.pitch_limit_min*100, paraglider.aparm.pitch_limit_max.get()*100);
    } else {
        paraglider.calc_nav_pitch();
    }

    // Throttle output
    if (paraglider.guided_throttle_passthru) {
        // manual passthrough of throttle in fence breach
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, paraglider.get_throttle_input(true));

    }  else if (paraglider.aparm.throttle_cruise > 1 &&
            paraglider.guided_state.last_forced_throttle_ms > 0 &&
            millis() - paraglider.guided_state.last_forced_throttle_ms < paraglider.g2.guided_timeout*1000.0f) {
        // Received an external msg that guides throttle within g2.guided_timeout?
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, paraglider.guided_state.forced_throttle);

    } else {
        // TECS control
        paraglider.calc_throttle();

    }

}

void ModeGuided::navigate()
{
    paraglider.update_loiter(active_radius_m);
}

bool ModeGuided::handle_guided_request(Location target_loc)
{
    paraglider.fix_terrain_WP(target_loc, __AP_LINE__);
    // add home alt if needed
    if (!target_loc.terrain_alt) {
        target_loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }

    paraglider.set_guided_WP(target_loc);

    return true;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
bool ModeGuided::handle_change_airspeed(const float airspeed, const float acceleration)
{
    // reject airspeeds that are outside of the tuning envelope
    if (airspeed > paraglider.aparm.airspeed_max || airspeed < paraglider.aparm.airspeed_min) {
        return false;
    }

    // no need to process any new packet/s with the
    // same airspeed any further, if we are already doing it.
    float new_target_airspeed_cm = airspeed * 100;
    if (is_equal(new_target_airspeed_cm,paraglider.guided_state.target_airspeed_cm)) { 
        return true;
    }
    paraglider.guided_state.target_airspeed_cm = new_target_airspeed_cm;
    paraglider.guided_state.target_airspeed_time_ms = AP_HAL::millis();

    if (is_zero(acceleration)) {
        // the user wanted /maximum acceleration, pick a large value as close enough
        paraglider.guided_state.target_airspeed_accel = 1000.0f;
    } else {
        paraglider.guided_state.target_airspeed_accel = fabsf(acceleration);
    }

    // assign an acceleration direction
    if (paraglider.guided_state.target_airspeed_cm < paraglider.target_airspeed_cm) {
        paraglider.guided_state.target_airspeed_accel *= -1.0f;
    }
    return true; 
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

void ModeGuided::set_radius_and_direction(const float radius, const bool direction_is_ccw)
{
    // constrain to (uint16_t) range for update_loiter()
    active_radius_m = constrain_int32(fabsf(radius), 0, UINT16_MAX);
    paraglider.loiter.direction = direction_is_ccw ? -1 : 1;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
bool ArduParaGlider::GuidedState::target_location_alt_is_minus_one() const
{
    int32_t target_location_alt = 0;
    UNUSED_RESULT(target_location.get_alt_cm(target_location.get_alt_frame(), target_location_alt));
    return target_location_alt == -1;
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

void ModeGuided::update_target_altitude()
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // target altitude can be negative (e.g. flying below home altitude from the top of a mountain)
    if ((paraglider.guided_state.target_alt_time_ms != 0) ||
        !paraglider.guided_state.target_location_alt_is_minus_one()) { // target_alt now defaults to -1, and _time_ms defaults to zero.
        // offboard altitude demanded
        uint32_t now = AP_HAL::millis();
        float delta = 1e-3f * (now - paraglider.guided_state.target_alt_time_ms);
        paraglider.guided_state.target_alt_time_ms = now;
        // determine delta accurately as a float
        float delta_amt_f = delta * paraglider.guided_state.target_alt_rate;
        // then scale x100 to match last_target_alt and convert to a signed int32_t as it may be negative
        int32_t delta_amt_i = (int32_t)(100.0 * delta_amt_f); 
        // To calculate the required velocity (up or down), we need to target and current altitudes in the target frame
        const Location::AltFrame target_frame = paraglider.guided_state.target_location.get_alt_frame();
        int32_t target_alt_previous_cm;
        if (paraglider.current_loc.initialised() && paraglider.guided_state.target_location.initialised() && 
            paraglider.current_loc.get_alt_cm(target_frame, target_alt_previous_cm)) {
            // create a new interim target location that that takes current_location and moves delta_amt_i in the right direction
            int32_t temp_alt_cm = constrain_int32(paraglider.guided_state.target_location.alt, target_alt_previous_cm - delta_amt_i,  target_alt_previous_cm + delta_amt_i);
            Location temp_location = paraglider.guided_state.target_location;
            temp_location.set_alt_cm(temp_alt_cm, target_frame);

            // incrementally step the altitude towards the target            
            paraglider.set_target_altitude_location(temp_location);
        }
    } else 
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
        {
        Mode::update_target_altitude();
    }
}
