#pragma once

#include "AP_FW_Controller.h"

class AP_PitchController : public AP_FW_Controller
{
public:
    AP_PitchController(const AP_FixedWing &parms);

    /* Do not allow copies */
    CLASS_NO_COPY(AP_PitchController);

    float get_servo_out(int32_t angle_err, float scaler, bool disable_integrator, bool ground_mode) override;

    static const struct AP_Param::GroupInfo var_info[];

    void convert_pid();

    /*
      the highest pitch rate get_servo_out() may ask for, deg/s. It can ask
      for less, and PTCH2SRV_RMAX_DN still limits how fast the nose goes down.
      This limit only lasts one loop
    */
    void set_rate_limit_up(float rate_dps) {
        rate_limit_up = rate_dps;
    }

    // the same for the lowest pitch rate, with 0 it does not push. If the two
    // limits exclude each other the one above counts
    void set_rate_limit_down(float rate_dps) {
        rate_limit_down = rate_dps;
    }

private:
    AP_Float _roll_ff;

    float rate_limit_up = INFINITY;
    float rate_limit_down = -INFINITY;

    float _get_coordination_rate_offset(const float &aspeed, bool &inverted) const;

    float get_airspeed() const override;
    bool is_underspeed(const float aspeed) const override;
    float get_measured_rate() const override;

};
