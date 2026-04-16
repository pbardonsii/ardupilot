#include "mode.h"
#include "ArduParaGlider.h"

bool ModeAutoTune::_enter()
{
    paraglider.autotune_start();

    return true;
}


void ModeAutoTune::update()
{
    paraglider.mode_fbwa.update();
}

void ModeAutoTune::run()
{
    // Run base class function and then output throttle
    Mode::run();

    output_pilot_throttle();
}
