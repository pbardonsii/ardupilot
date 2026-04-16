#include "mode.h"
#include "ArduParaGlider.h"

bool ModeCircle::_enter()
{
    // the altitude to circle at is taken from the current altitude
    paraglider.next_WP_loc = paraglider.current_loc;

    return true;
}

void ModeCircle::update()
{
    // we have no GPS installed and have lost radio contact
    // or we just want to fly around in a gentle circle w/o GPS,
    // holding altitude at the altitude we set when we
    // switched into the mode
    paraglider.nav_roll_cd  = paraglider.roll_limit_cd / 3;
    paraglider.update_load_factor();
    paraglider.calc_nav_pitch();
    paraglider.calc_throttle();
}

