#include "mode.h"
#include "ArduParaGlider.h"

void ModeTraining::update()
{
    paraglider.training_manual_roll = false;
    paraglider.training_manual_pitch = false;
    paraglider.update_load_factor();

    // if the roll is past the set roll limit, then
    // we set target roll to the limit
    if (ahrs.roll_sensor >= paraglider.roll_limit_cd) {
        paraglider.nav_roll_cd = paraglider.roll_limit_cd;
    } else if (ahrs.roll_sensor <= -paraglider.roll_limit_cd) {
        paraglider.nav_roll_cd = -paraglider.roll_limit_cd;
    } else {
        paraglider.training_manual_roll = true;
        paraglider.nav_roll_cd = 0;
    }

    // if the pitch is past the set pitch limits, then
    // we set target pitch to the limit
    if (ahrs.pitch_sensor >= paraglider.aparm.pitch_limit_max*100) {
        paraglider.nav_pitch_cd = paraglider.aparm.pitch_limit_max*100;
    } else if (ahrs.pitch_sensor <= paraglider.pitch_limit_min*100) {
        paraglider.nav_pitch_cd = paraglider.pitch_limit_min*100;
    } else {
        paraglider.training_manual_pitch = true;
        paraglider.nav_pitch_cd = 0;
    }
    if (paraglider.fly_inverted()) {
        paraglider.nav_pitch_cd = -paraglider.nav_pitch_cd;
    }
}

/*
  a special stabilization function for training mode
 */
void ModeTraining::run()
{
    const float rexpo = paraglider.roll_in_expo(false);
    const float pexpo = paraglider.pitch_in_expo(false);
    if (paraglider.training_manual_roll) {
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, rexpo);
    } else {
        // calculate what is needed to hold
        paraglider.stabilize_roll();
        if ((paraglider.nav_roll_cd > 0 && rexpo < SRV_Channels::get_output_scaled(SRV_Channel::k_aileron)) ||
            (paraglider.nav_roll_cd < 0 && rexpo > SRV_Channels::get_output_scaled(SRV_Channel::k_aileron))) {
            // allow user to get out of the roll
            SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, rexpo);
        }
    }

    if (paraglider.training_manual_pitch) {
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pexpo);
    } else {
        paraglider.stabilize_pitch();
        if ((paraglider.nav_pitch_cd > 0 && pexpo < SRV_Channels::get_output_scaled(SRV_Channel::k_elevator)) ||
            (paraglider.nav_pitch_cd < 0 && pexpo > SRV_Channels::get_output_scaled(SRV_Channel::k_elevator))) {
            // allow user to get back to level
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pexpo);
        }
    }

    // Always manual rudder control
    output_rudder_and_steering(paraglider.rudder_in_expo(false));

    output_pilot_throttle();

}
