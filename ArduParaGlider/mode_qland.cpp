#include "mode.h"
#include "ArduParaGlider.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQLand::_enter()
{
    paraglider.mode_qloiter._enter();
    quadplane.throttle_wait = false;
    quadplane.setup_target_position();
    poscontrol.set_state(QuadPlane::QPOS_LAND_DESCEND);
    quadplane.last_land_final_agl_m = paraglider.relative_ground_altitude(RangeFinderUse::TAKEOFF_LANDING);
    quadplane.landing_detect.lower_limit_start_ms = 0;
    quadplane.landing_detect.land_start_ms = 0;
#if AP_LANDINGGEAR_ENABLED
    paraglider.g2.landing_gear.deploy_for_landing();
#endif

    return true;
}

void ModeQLand::update()
{
    paraglider.mode_qstabilize.update();
}

void ModeQLand::run()
{
    /*
      use QLOITER to do the main control
     */
    paraglider.mode_qloiter.run();
}

#endif
