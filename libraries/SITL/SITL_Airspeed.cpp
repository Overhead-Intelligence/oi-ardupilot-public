#include "SITL.h"

#if AP_SIM_ENABLED

namespace SITL {
// user settable parameters for airspeed sensors
const AP_Param::GroupInfo SIM::AirspeedParm::var_info[] = {
    // @Param: RND
    // @DisplayName: Airspeed sensor noise
    // @Description: Simulated Airspeed sensor noise
    // @Units: Pa
    // @User: Advanced
    AP_GROUPINFO("RND",     1, AirspeedParm,  noise, 2.0),
    // @Param: OFS
    // @DisplayName: Airspeed sensor offset
    // @Description: Simulated Airspeed sensor offset
    // @Units: m/s
    // @User: Advanced
    AP_GROUPINFO("OFS",     2, AirspeedParm,  offset, 2013),
    // @Param: FAIL
    // @DisplayName: Airspeed sensor failure
    // @Description: Simulates Airspeed sensor 1 failure
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("FAIL",    3, AirspeedParm,  fail, 0),
    // @Param: FAILP
    // @DisplayName: Airspeed sensor failure pressure
    // @Description: Simulated airspeed sensor failure pressure
    // @Units: Pa
    // @User: Advanced
    AP_GROUPINFO("FAILP",   4, AirspeedParm,  fail_pressure, 0),
    // @Param: PITOT
    // @DisplayName: Airspeed pitot tube failure pressure
    // @Description: Simulated airspeed sensor pitot tube failure pressure
    // @Units: Pa
    // @User: Advanced
    AP_GROUPINFO("PITOT",   5, AirspeedParm,  fail_pitot_pressure, 0),
    // @Param: SIGN
    // @DisplayName: Airspeed signflip
    // @Description: Simulated airspeed sensor with reversed pitot/static connections
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("SIGN",    6, AirspeedParm,  signflip, 0),
    // @Param: RATIO
    // @DisplayName: Airspeed ratios
    // @Description: Simulated airspeed sensor ratio
    // @User: Advanced
    AP_GROUPINFO("RATIO",   7, AirspeedParm,  ratio, 1.99),
    // @Param: LOADK
    // @DisplayName: Airspeed sensor error under load
    // @Description: The simulated pitot reads low by this many m/s per g of load factor above 1 g, as a wing-mounted pitot in the wing's pressure field does
    // @Units: m/s
    // @User: Advanced
    AP_GROUPINFO("LOADK",   8, AirspeedParm,  load_k, 0),
    AP_GROUPEND
};
}

#endif  // AP_SIM_ENABLED
