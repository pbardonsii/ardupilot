#include "mode.h"
#include "ArduParaGlider.h"

#if HAL_ADSB_ENABLED

bool ModeAvoidADSB::_enter()
{
    return paraglider.mode_guided.enter();
}

void ModeAvoidADSB::update()
{
    paraglider.mode_guided.update();
}

void ModeAvoidADSB::navigate()
{
    // Zero indicates to use WP_LOITER_RAD
    paraglider.update_loiter(0);
}

#endif // HAL_ADSB_ENABLED

