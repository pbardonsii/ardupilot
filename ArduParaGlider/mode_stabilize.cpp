#include "mode.h"
#include "ArduParaGlider.h"

void ModeStabilize::update()
{
    paraglider.nav_roll_cd = 0;
    paraglider.nav_pitch_cd = 0;
}

void ModeStabilize::run()
{
    paraglider.stabilize_roll();
    paraglider.stabilize_pitch();
    stabilize_stick_mixing_direct();
    paraglider.stabilize_yaw();

    output_pilot_throttle();
}
