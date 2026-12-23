#pragma once

/*
  measure the aircraft's weight from the lift motors during a vertical climb
  or hover, compare it with the weight the crew declared, and raise the stall
  and minimum speeds for a heavy aircraft
 */

#include "quadplane.h"

#if HAL_QUADPLANE_ENABLED

#include <AP_Param/AP_Param.h>
#include "lift_weight_model.h"

class LiftWeight {
public:
    LiftWeight();

    CLASS_NO_COPY(LiftWeight);

    // called at 10Hz
    void update();

    // false with a reason when WGT_OPTIONS asks for something that is not set up
    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const;

    static const struct AP_Param::GroupInfo var_info[];

private:
    enum class Option : uint8_t {
        MEASURE      = (1U << 0),
        RAISE_SPEEDS = (1U << 1),
    };
    bool option_is_set(Option option) const { return (options.get() & uint8_t(option)) != 0; }

    // why the last sample could not be used
    enum class Missing : uint8_t {
        NOTHING     = 0,
        TEMPERATURE = 1,
        RPM         = 2,
        STEADY      = 3, // too much wind or tilt, too low, or not a steady climb
    };

    bool lift_motors_carry_aircraft() const;
    Missing get_sample(LiftWeightModel::Input &in) const;
    void end_phase();
    void update_speed_ratio();
    void write_log(const LiftWeightModel::Input &in) const;

    AP_Int8 options;
    AP_Float k;
    AP_Float climb_coeff;
    AP_Float declared_kg;
    AP_Float reference_kg;
    AP_Float warn_pct;

    LiftWeightModel model;
    float measured_kg;      // 0 when not measured since arming
    float ground_alt_m;     // relative altitude when last on the ground
    float load_factor = 1;  // low passed, 1 in steady flight
    float last_vel_down;    // m/s, at the last update
    bool in_phase;          // the lift motors carry the aircraft
    bool from_ground;       // this phase started with a takeoff
    bool reported;          // the weight of this phase has been sent to the GCS
    bool was_armed;
    Missing missing;
};

#endif // HAL_QUADPLANE_ENABLED
