#include "mode.h"
#include "ArduParaGlider.h"

void ModeFBWA::update()
{
    // set nav_roll and nav_pitch using sticks
    paraglider.nav_roll_cd  = paraglider.channel_roll->norm_input() * paraglider.roll_limit_cd;
    paraglider.update_load_factor();
    float pitch_input = paraglider.channel_pitch->norm_input();
    if (pitch_input > 0) {
        paraglider.nav_pitch_cd = pitch_input * paraglider.aparm.pitch_limit_max*100;
    } else {
        paraglider.nav_pitch_cd = -(pitch_input * paraglider.pitch_limit_min*100);
    }
    paraglider.adjust_nav_pitch_throttle();
    paraglider.nav_pitch_cd = constrain_int32(paraglider.nav_pitch_cd, paraglider.pitch_limit_min*100, paraglider.aparm.pitch_limit_max.get()*100);
    if (paraglider.fly_inverted()) {
        paraglider.nav_pitch_cd = -paraglider.nav_pitch_cd;
    }
    if (paraglider.failsafe.rc_failsafe && paraglider.g.fs_action_short == FS_ACTION_SHORT_FBWA) {
        // FBWA failsafe glide
        paraglider.nav_roll_cd = 0;
        paraglider.nav_pitch_cd = 0;
        SRV_Channels::set_output_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::MIN);
    }
    RC_Channel *chan = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FBWA_TAILDRAGGER);
    if (chan != nullptr) {
        // check for the user enabling FBWA taildrag takeoff mode
        bool tdrag_mode = chan->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::HIGH;
        if (tdrag_mode && !paraglider.auto_state.fbwa_tdrag_takeoff_mode) {
            if (paraglider.auto_state.highest_airspeed < paraglider.g.takeoff_tdrag_speed1) {
                paraglider.auto_state.fbwa_tdrag_takeoff_mode = true;
                paraglider.gcs().send_text(MAV_SEVERITY_WARNING, "FBWA tdrag mode");
            }
        }
    }
}

void ModeFBWA::run()
{
    // Run base class function and then output throttle
    Mode::run();

    output_pilot_throttle();
}
