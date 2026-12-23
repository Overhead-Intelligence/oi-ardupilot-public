#pragma once

#include <AP_Airspeed/AP_Airspeed_config.h>

#ifndef AP_PLANE_PITOT_CHECK_ENABLED
#define AP_PLANE_PITOT_CHECK_ENABLED (AP_AIRSPEED_ENABLED && HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

#if AP_PLANE_PITOT_CHECK_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_Airspeed/AP_Airspeed.h>
#include "pitot_wing_model.h"

/*
  Airspeed sensor checks that need no GPS (PITOT_ parameters). The checks in
  AP_Airspeed_Health.cpp compare the pitot with GPS speed and the EKF wind,
  and stop without a 3D fix, which is when the pitot matters most.
 */
class PitotCheck
{
public:
    PitotCheck();

    CLASS_NO_COPY(PitotCheck);

    // call at 10 Hz
    void update();

    // before arming. Returns false with a message if a sensor in use has not
    // read near zero, or if a check that is on lacks a setting
    bool pre_arm_check(char *buffer, uint8_t buflen) const;

    // the sensor is out, and the wing can carry the aircraft without the lift
    // motors. Ends a transition when there is no airspeed to end it
    bool wing_can_fly() const;

    static const struct AP_Param::GroupInfo var_info[];

private:
    enum class Option : uint8_t {
        GROUND_ZERO = (1U << 0),
        FROZEN      = (1U << 1),
        WING        = (1U << 2),
        WARN_ONLY   = (1U << 3),
    };
    bool option_is_set(Option option) const { return (uint8_t(options.get()) & uint8_t(option)) != 0; }

    enum Fault : uint8_t {
        FAULT_FROZEN    = (1U << 0),
        FAULT_READS_HIGH = (1U << 1),
        FAULT_READS_LOW = (1U << 2),
    };

    AP_Int8 options;
    AP_Float zero_max;
    AP_Float wing_err_deg;
    AP_Float wing_a0_deg;
    AP_Float wing_range_deg;

    struct SensorState {
        PitotWingModel wing;          // with the EKF's attitude, or DCM's if there is no other
        PitotWingModel wing_dcm;      // with DCM's attitude
        float last_raw_airspeed;
        float last_pressure;
        uint32_t last_change_ms;      // the reading last changed
        uint32_t frozen_ms;           // last time the reading counted as frozen
        uint32_t last_zero_ms;        // last read below PITOT_ZERO_MAX while disarmed, 0 if not since the last flight
        float wing_bad_s;             // how long the wing has disagreed
        float wing_good_s;            // how long it has agreed again
        float wing_eas;               // airspeed of the wing when it last carried most of the weight
        uint32_t wing_eas_ms;         // when that was, 0 for never
        float wing_only_eas;          // airspeed of the wing when the lift motors were last off
        float wing_only_eas_dcm;      // the same with DCM's pitch, 0 when DCM had not settled
        uint32_t wing_only_ms;        // when that was, 0 for never
        uint8_t faults;
    } state[AIRSPEED_MAX_SENSORS];

    uint32_t last_update_ms;
    bool flying;
    uint32_t last_flying_ms;          // last armed and flying, 0 for never
    bool steep;                       // the attitude is beyond what the wing check can use
    float wing_borne_s;               // how long the wing has carried the aircraft
    uint32_t wing_alone_ms;           // when the wing last carried it almost alone, 0 for never
    float wing_only_s;                // how long the lift motors have been off in wing-borne flight
    uint32_t ekf_unsure_ms;           // when the EKF was last not in use or had nothing to correct its attitude with, 0 for never
    bool ekf_sure;                    // its attitude can be trusted alone
    bool ekf_attitude_ok;             // it has an attitude at all
    bool sensor_out;                  // the primary sensor is not used because of a fault

    enum class WingState : uint8_t {
        NOT_FLYING,   // on the ground, in VTOL flight or in a transition from it
        WING_ONLY,    // the lift motors are off
        ASSISTED,     // the lift motors came on to help in wing-borne flight
    } wing_state;

    void update_flying();
    WingState get_wing_state() const;
    float lift_motor_load() const;
    void check_ground(uint8_t i, uint32_t now_ms);
    void check_frozen(uint8_t i, uint32_t now_ms);
    void check_wing(uint8_t i, float dt);
    void check_wind();
    bool no_sensor_left() const;
    void set_fault(uint8_t i, uint8_t fault, bool bad);
    void write_log(uint8_t i) const;
};

#endif // AP_PLANE_PITOT_CHECK_ENABLED
