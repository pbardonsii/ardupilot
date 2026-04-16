#include "ArduParaGlider.h"
#include "qautotune.h"

#if QAUTOTUNE_ENABLED

/*
  initialise QAUTOTUNE mode
 */
bool QAutoTune::init()
{
    if (!paraglider.quadplane.available()) {
        return false;
    }

    // use position hold while tuning if we were in QLOITER
    bool position_hold = (paraglider.previous_mode == &paraglider.mode_qloiter);

    return init_internals(position_hold,
                          paraglider.quadplane.attitude_control,
                          paraglider.quadplane.pos_control,
                          paraglider.quadplane.ahrs_view);
}

float QAutoTune::get_desired_climb_rate_ms(void) const
{
    return paraglider.quadplane.get_pilot_desired_climb_rate_cms() * 0.01;
}

void QAutoTune::get_pilot_desired_rp_yrate_rad(float &des_roll_rad, float &des_pitch_rad, float &des_yaw_rate_rads)
{
    if (paraglider.channel_roll->get_control_in() == 0 && paraglider.channel_pitch->get_control_in() == 0) {
        des_roll_rad = 0.0;
        des_pitch_rad = 0.0;
    } else {
        des_roll_rad = cd_to_rad(paraglider.nav_roll_cd);
        des_pitch_rad = cd_to_rad(paraglider.nav_pitch_cd);
    }
    des_yaw_rate_rads = cd_to_rad(paraglider.quadplane.get_desired_yaw_rate_cds());
}

void QAutoTune::init_z_limits()
{
    // set vertical speed and acceleration limits
    // All limits must be positive
    paraglider.quadplane.pos_control->D_set_max_speed_accel_m(paraglider.quadplane.get_pilot_velocity_z_max_dn_m(),
                                                       paraglider.quadplane.pilot_speed_z_max_up_ms,
                                                       paraglider.quadplane.pilot_accel_z_mss);
    paraglider.quadplane.pos_control->D_set_correction_speed_accel_m(paraglider.quadplane.get_pilot_velocity_z_max_dn_m(),
                                                              paraglider.quadplane.pilot_speed_z_max_up_ms,
                                                              paraglider.quadplane.pilot_accel_z_mss);
}


#if HAL_LOGGING_ENABLED
// log VTOL PIDs for during twitch
void QAutoTune::log_pids(void)
{
    AP::logger().Write_PID(LOG_PIQR_MSG, paraglider.quadplane.attitude_control->get_rate_roll_pid().get_pid_info());
    AP::logger().Write_PID(LOG_PIQP_MSG, paraglider.quadplane.attitude_control->get_rate_pitch_pid().get_pid_info());
    AP::logger().Write_PID(LOG_PIQY_MSG, paraglider.quadplane.attitude_control->get_rate_yaw_pid().get_pid_info());
}
#endif

#endif // QAUTOTUNE_ENABLED

