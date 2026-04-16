/*
  external control library for paraglider
 */


#include "AP_ExternalControl_ArduParaGlider.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "ArduParaGlider.h"

/*
  Sets the target global position for a loiter point.
*/
bool AP_ExternalControl_ArduParaGlider::set_global_position(const Location& loc)
{

    // set_target_location already checks if paraglider is ready for external control.
    // It doesn't check if flying or armed, just that it's in guided mode.
    return paraglider.set_target_location(loc);
}

/*
  Sets the target airspeed.
*/
bool AP_ExternalControl_ArduParaGlider::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // The command is only valid in guided mode.
    if (paraglider.control_mode != &paraglider.mode_guided) {
        return false;
    }

    // Assume the user wanted maximum acceleration.
    const float acc_instant = 0.0;
    return paraglider.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
  return false;
#endif
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
