#include "mode.h"
#include "ArduParaGlider.h"

bool ModeFBWB::_enter()
{
#if HAL_SOARING_ENABLED
    // for ArduSoar soaring_controller
    paraglider.g2.soaring_controller.init_cruising();
#endif

    paraglider.set_target_altitude_current();

    return true;
}

void ModeFBWB::update()
{
    // Thanks to Yury MonZon for the altitude limit code!
    paraglider.nav_roll_cd = paraglider.channel_roll->norm_input() * paraglider.roll_limit_cd;
    paraglider.update_load_factor();
    paraglider.update_fbwb_speed_height();

}

