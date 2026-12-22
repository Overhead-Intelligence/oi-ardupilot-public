#include "Plane.h"

#if AP_PLANE_PITOT_CHECK_ENABLED

// a reading that has not changed for this long in wing-borne flight is frozen, ms
#define PITOT_FROZEN_MS 2000
// a frozen sensor counts as good again after changing for this long, ms
#define PITOT_FROZEN_CLEAR_MS 10000
// how long the wing must disagree with the reading, and agree again, s
#define PITOT_WING_BAD_S 1.0f
#define PITOT_WING_GOOD_S 30.0f
// the pitot reads low when the wing is this much further from the reading than
// PITOT_WING_ERR: sinking air shows up on this side more than rising air on the other
#define PITOT_WING_LOW_SCALE 1.25f
// accuracy of the airspeed from the wing's angle and load, m/s
#define PITOT_WING_EAS_ACCURACY 3.0f
// it means little once the lift motors carry more than this part of the weight
#define PITOT_WING_EAS_MAX_LIFT 0.5f
// below this part of the weight on the lift motors the wing flies the aircraft
#define PITOT_WING_ALONE_MAX_LIFT 0.2f
// how long what the wing last showed counts after the lift motors took over, ms
#define PITOT_WING_HOLD_MS 10000
// the EKF's wind is kept when the airspeed from it is this close to the wing's, m/s
#define PITOT_WIND_MAX_DIFF 5.0f
// wing-borne time before the frozen and wing checks start, s
#define PITOT_WING_BORNE_S 4.0f
// the near-zero reading must be this recent when arming, ms
#define PITOT_ZERO_WINDOW_MS (3 * 60 * 1000U)

const AP_Param::GroupInfo PitotCheck::var_info[] = {

    // @Param: OPTIONS
    // @DisplayName: Airspeed sensor checks that need no GPS
    // @Description: Checks of the airspeed sensors that need no GPS, 0 for none. Bit 0: before arming, each sensor in use must have read below PITOT_ZERO_MAX since the last flight and within the last 3 minutes, so a pitot holding water does not fly. In wind, cover the pitot for a few seconds just before arming. Bit 1: in wing-borne flight, a reading that has not changed at all for 2 s is a fault. Bit 2: in wing-borne flight, the angle the wing flies at must fit the airspeed reading (see PITOT_WING_ERR); needs AIRSPEED_STALL. A sensor with a fault is not used until it passes again: another healthy sensor takes over, or the aircraft flies without an airspeed sensor. If a low reading started a transition and there is no other airspeed, the transition then ends. Bit 3: only warn about faults in flight and keep using the sensor.
    // @Bitmask: 0:Must read near zero before arming,1:Frozen reading,2:Wing angle does not fit the reading,3:In flight only warn
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 1, PitotCheck, options, 0),

    // @Param: ZERO_MAX
    // @DisplayName: Largest near-zero airspeed before arming
    // @Description: With PITOT_OPTIONS bit 0, each airspeed sensor in use must have read below this before arming.
    // @Units: m/s
    // @Range: 2 10
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("ZERO_MAX", 2, PitotCheck, zero_max, 5),

    // @Param: WING_ERR
    // @DisplayName: Largest difference between the wing's angle and the airspeed reading
    // @Description: With PITOT_OPTIONS bit 2, the largest difference, averaged over about 4 s, between the angle of attack measured from pitch and climb angle and the angle of attack the airspeed reading needs. A larger angle than the reading needs means the sensor reads high; 1.25 times this the other way means it reads low. A wing that stays past its stall angle with the lift motors off, at a reading above AIRSPEED_STALL, counts as a sensor that reads high. Not checked beyond 60 degrees of bank or 30 degrees of pitch. Rising and sinking air, and sideslip in turns, cause several degrees, so set it from the aircraft's own logs, above the largest PTCK.Dif of flights with a good sensor.
    // @Units: deg
    // @Range: 4 15
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("WING_ERR", 3, PitotCheck, wing_err_deg, 6),

    // @Param: WING_A0
    // @DisplayName: Zero-lift angle
    // @Description: Pitch angle minus climb angle at which the wing makes no lift, for PITOT_OPTIONS bit 2. Set it so that PTCK.Dif averages zero in cruise with a good sensor.
    // @Units: deg
    // @Range: -10 5
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("WING_A0", 4, PitotCheck, wing_a0_deg, -3),

    // @Param: WING_RNG
    // @DisplayName: Angle from zero lift to the stall
    // @Description: Angle of attack range from no lift (PITOT_WING_A0) to the stall, for PITOT_OPTIONS bit 2.
    // @Units: deg
    // @Range: 6 25
    // @Increment: 0.5
    // @User: Advanced
    AP_GROUPINFO("WING_RNG", 5, PitotCheck, wing_range_deg, 11),

    AP_GROUPEND
};

PitotCheck::PitotCheck()
{
    AP_Param::setup_object_defaults(this, var_info);
}

/*
  who carries the aircraft. A pitot that reads low brings in the lift motors
  (Q_ASSIST_SPEED) within a second, so the checks must go on while they help,
  or the fault would hide itself and leave them running
 */
PitotCheck::WingState PitotCheck::get_wing_state() const
{
    if (!plane.is_flying() || !hal.util->get_soft_armed() ||
        // at larger banks pitch no longer tells the angle of attack, and
        // steeper is a stall or an upset, where the climb angle is not known
        fabsf(plane.ahrs.get_roll_deg()) > 60 || fabsf(plane.ahrs.get_pitch_deg()) > 30) {
        return WingState::NOT_FLYING;
    }
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available()) {
        const QuadPlane &quadplane = plane.quadplane;
        if (quadplane.in_vtol_mode() || quadplane.in_vtol_airbrake() || quadplane.tailsitter.enabled() ||
            quadplane.tiltrotor.enabled() || quadplane.transition == nullptr) {
            return WingState::NOT_FLYING;
        }
        if (quadplane.in_assisted_flight() || !quadplane.transition->complete()) {
            return wing_borne_s >= PITOT_WING_BORNE_S ? WingState::ASSISTED : WingState::NOT_FLYING;
        }
    }
#endif
    if (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF ||
        plane.flight_stage == AP_FixedWing::FlightStage::LAND ||
        plane.flight_stage == AP_FixedWing::FlightStage::VTOL ||
        plane.flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
        return WingState::NOT_FLYING;
    }
    return WingState::WING_ONLY;
}

/*
  the part of the aircraft's weight the lift motors carry, from their throttle
  against the hover throttle
 */
float PitotCheck::lift_motor_load() const
{
#if HAL_QUADPLANE_ENABLED
    if (wing_state == WingState::ASSISTED && plane.quadplane.motors != nullptr) {
        return plane.quadplane.motors->get_throttle() / MAX(plane.quadplane.motors->get_throttle_hover(), 0.1f);
    }
#endif
    return 0;
}

void PitotCheck::update()
{
    const uint32_t now_ms = AP_HAL::millis();
    const float dt = (now_ms - last_update_ms) * 0.001f;
    last_update_ms = now_ms;

    if (options.get() == 0 || !is_positive(dt) || dt > 1) {
        // off, or the first call: start again
        wing_borne_s = 0;
        wing_alone_ms = 0;
        for (uint8_t i=0; i<AIRSPEED_MAX_SENSORS; i++) {
            if (state[i].faults != 0) {
                state[i].faults = 0;
                plane.airspeed.set_vehicle_fault(i, false);
            }
            state[i].last_change_ms = now_ms;
            state[i].frozen_ms = 0;
        }
        check_wind();
        return;
    }

    wing_state = get_wing_state();
    if (wing_state != WingState::NOT_FLYING) {
        wing_borne_s = MIN(wing_borne_s + dt, 1000.0f);
    } else {
        wing_borne_s = 0;
    }
    if (wing_borne_s >= PITOT_WING_BORNE_S && lift_motor_load() < PITOT_WING_ALONE_MAX_LIFT) {
        wing_alone_ms = MAX(now_ms, 1U);
    }

    for (uint8_t i=0; i<AIRSPEED_MAX_SENSORS; i++) {
        if (!plane.airspeed.enabled(i)) {
            continue;
        }
        check_ground(i, now_ms);
        check_frozen(i, now_ms);
        check_wing(i, dt);
        // with "only warn" the sensor stays in use
        plane.airspeed.set_vehicle_fault(i, state[i].faults != 0 && !option_is_set(Option::WARN_ONLY));
#if HAL_LOGGING_ENABLED
        write_log(i);
#endif
    }
    check_wind();
}

/*
  while the sensor is out and there is GPS, the airspeed comes from the wind.
  The wind may have followed the bad reading, so check it once
 */
void PitotCheck::check_wind()
{
    const SensorState &s = state[plane.airspeed.get_primary()];
    const bool was_out = sensor_out;
    sensor_out = s.faults != 0 && !option_is_set(Option::WARN_ONLY);

    if (sensor_out && !was_out && s.wing_eas_ms != 0 && AP_HAL::millis() - s.wing_eas_ms < PITOT_WING_HOLD_MS) {
        plane.ahrs.reset_wind_from_airspeed(s.wing_eas, PITOT_WING_EAS_ACCURACY, PITOT_WIND_MAX_DIFF);
    }
}

/*
  a sensor that reads low starts a transition. Without GPS there is no airspeed
  once the sensor is out, so the transition would never end, and with the lift
  motors on neither EKF3 nor DCM corrects the attitude for a turn. The wing
  flew the aircraft before, so it can again, unless the lift motors have
  carried it for a while. Then the wing's own airspeed must show it
 */
bool PitotCheck::wing_can_fly() const
{
    if (!sensor_out || wing_state != WingState::ASSISTED) {
        return false;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (wing_alone_ms != 0 && now_ms - wing_alone_ms < PITOT_WING_HOLD_MS) {
        return true;
    }
#if HAL_QUADPLANE_ENABLED
    const SensorState &s = state[plane.airspeed.get_primary()];
    return s.wing_eas_ms != 0 && now_ms - s.wing_eas_ms < PITOT_WING_HOLD_MS &&
           s.wing_eas > plane.quadplane.assist.speed && s.wing_eas > plane.aparm.airspeed_min;
#else
    return false;
#endif
}

/*
  remember when each sensor last read near zero while disarmed. Armed clears
  it, so each flight needs a new one
 */
void PitotCheck::check_ground(uint8_t i, uint32_t now_ms)
{
    if (hal.util->get_soft_armed()) {
        state[i].last_zero_ms = 0;
        return;
    }
    // a fault in flight does not outlast it
    state[i].faults = 0;
    // not before the calibration at boot, which sets the offset
    if (plane.airspeed.healthy(i) && plane.airspeed.get_airspeed(i) < zero_max) {
        state[i].last_zero_ms = MAX(now_ms, 1U);
    }
}

bool PitotCheck::pre_arm_check(char *buffer, uint8_t buflen) const
{
    if (option_is_set(Option::WING) && !is_positive(plane.aparm.airspeed_stall)) {
        // the check would be off and nobody would know
        hal.util->snprintf(buffer, buflen, "wing check needs AIRSPEED_STALL");
        return false;
    }
    if (!option_is_set(Option::GROUND_ZERO)) {
        return true;
    }
    const uint32_t now_ms = AP_HAL::millis();
    for (uint8_t i=0; i<AIRSPEED_MAX_SENSORS; i++) {
        if (!plane.airspeed.enabled(i) || !plane.airspeed.use(i)) {
            continue;
        }
        if (state[i].last_zero_ms == 0 || now_ms - state[i].last_zero_ms > PITOT_ZERO_WINDOW_MS) {
            hal.util->snprintf(buffer, buflen, "%u reads %.0f at rest, check pitot",
                               unsigned(i+1), (double)plane.airspeed.get_airspeed(i));
            return false;
        }
    }
    return true;
}

/*
  a sensor or CAN node that keeps repeating its last value. The reading of a
  working sensor always moves a little in flight
 */
void PitotCheck::check_frozen(uint8_t i, uint32_t now_ms)
{
    SensorState &s = state[i];
    const float raw_airspeed = plane.airspeed.get_raw_airspeed(i);
    const float pressure = plane.airspeed.get_differential_pressure(i);
    // exact compare on purpose: any change at all counts
    if (memcmp(&raw_airspeed, &s.last_raw_airspeed, sizeof(raw_airspeed)) != 0 ||
        memcmp(&pressure, &s.last_pressure, sizeof(pressure)) != 0 ||
        wing_borne_s < PITOT_WING_BORNE_S) {
        s.last_raw_airspeed = raw_airspeed;
        s.last_pressure = pressure;
        s.last_change_ms = now_ms;
    }
    if (!option_is_set(Option::FROZEN)) {
        set_fault(i, FAULT_FROZEN, false);
        return;
    }
    if (now_ms - s.last_change_ms > PITOT_FROZEN_MS) {
        s.frozen_ms = now_ms;
        set_fault(i, FAULT_FROZEN, true);
    } else if ((s.faults & FAULT_FROZEN) != 0 && now_ms - s.frozen_ms > PITOT_FROZEN_CLEAR_MS) {
        set_fault(i, FAULT_FROZEN, false);
    }
}

/*
  compare the angle the wing flies at with the angle the reading needs
 */
void PitotCheck::check_wing(uint8_t i, float dt)
{
    SensorState &s = state[i];
    float vel_d;
    if (!option_is_set(Option::WING) || !is_positive(plane.aparm.airspeed_stall)) {
        s.wing.reset();
        s.wing_bad_s = s.wing_good_s = 0;
        set_fault(i, FAULT_READS_HIGH | FAULT_READS_LOW, false);
        return;
    }
    if (wing_borne_s < PITOT_WING_BORNE_S || !plane.ahrs.get_velocity_D(vel_d)) {
        // the check cannot run now; keep any fault it found
        s.wing.reset();
        s.wing_bad_s = s.wing_good_s = 0;
        return;
    }

    const PitotWingModel::Input in {
        dt : dt,
        eas : plane.airspeed.get_airspeed(i),
        eas2tas : plane.ahrs.get_EAS2TAS(),
        pitch_deg : plane.ahrs.get_pitch_deg(),
        roll_deg : plane.ahrs.get_roll_deg(),
        climb_rate : -vel_d,
        load_factor : -plane.ahrs.get_accel().z / GRAVITY_MSS - lift_motor_load(),
        stall_speed : plane.aparm.airspeed_stall,
        zero_lift_deg : wing_a0_deg,
        stall_range_deg : MAX(wing_range_deg.get(), 1.0f),
    };
    const float diff = s.wing.update(in);
    const float limit = MAX(wing_err_deg.get(), 1.0f);

    if (lift_motor_load() < PITOT_WING_EAS_MAX_LIFT) {
        // at a small angle it can come out far too high
        s.wing_eas = MIN(s.wing.wing_eas, float(plane.aparm.airspeed_max.get()));
        s.wing_eas_ms = MAX(AP_HAL::millis(), 1U);
    }

    // with the lift motors helping, their share is only known roughly. A share
    // taken too large makes the pitot look high, so then only look for low
    const bool high = diff > limit && wing_state == WingState::WING_ONLY && in.eas > in.stall_speed;
    const bool low = diff < -limit * PITOT_WING_LOW_SCALE;
    s.wing_bad_s = (high || low) ? s.wing_bad_s + dt : 0;
    s.wing_good_s = fabsf(diff) < limit * 0.5f ? s.wing_good_s + dt : 0;

    if (s.wing_bad_s > PITOT_WING_BAD_S) {
        set_fault(i, high ? FAULT_READS_HIGH : FAULT_READS_LOW, true);
    } else if (s.wing_good_s > PITOT_WING_GOOD_S) {
        set_fault(i, FAULT_READS_HIGH | FAULT_READS_LOW, false);
    }
}

void PitotCheck::set_fault(uint8_t i, uint8_t fault, bool bad)
{
    SensorState &s = state[i];
    const uint8_t old_faults = s.faults;
    if (bad) {
        s.faults |= fault;
    } else {
        s.faults &= ~fault;
    }
    if (s.faults == old_faults) {
        return;
    }
    if (bad) {
        const char *what = fault == FAULT_FROZEN ? "reading is frozen" :
                           fault == FAULT_READS_HIGH ? "reads high for the wing" : "reads low for the wing";
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Airspeed %u %s%s", unsigned(i+1), what,
                      option_is_set(Option::WARN_ONLY) ? "" : ", not used");
    } else if (s.faults == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Airspeed %u passes its checks again", unsigned(i+1));
    }
}

#if HAL_LOGGING_ENABLED
void PitotCheck::write_log(uint8_t i) const
{
    if (wing_borne_s < PITOT_WING_BORNE_S && state[i].faults == 0) {
        return;
    }
    // @LoggerMessage: PTCK
    // @Description: Airspeed sensor checks that need no GPS (PITOT_OPTIONS), in wing-borne flight
    // @Field: TimeUS: Time since system startup
    // @Field: I: airspeed sensor instance
    // @Field: Aspd: airspeed reading
    // @Field: AoA: angle of attack, from pitch and climb angle
    // @Field: AExp: angle of attack the reading needs
    // @Field: Dif: AoA - AExp, averaged over 4 s; compared with PITOT_WING_ERR
    // @Field: AsW: airspeed from the wing's angle and load
    // @Field: Flt: faults, bit 0 frozen, bit 1 reads high, bit 2 reads low
    AP::logger().WriteStreaming("PTCK", "TimeUS,I,Aspd,AoA,AExp,Dif,AsW,Flt",
                                "s#ndddn-", "F-------", "QBfffffB",
                                AP_HAL::micros64(),
                                i,
                                plane.airspeed.get_airspeed(i),
                                state[i].wing.angle_deg,
                                state[i].wing.expected_deg,
                                state[i].wing.diff_deg,
                                state[i].wing.wing_eas,
                                state[i].faults);
}
#endif // HAL_LOGGING_ENABLED

#endif // AP_PLANE_PITOT_CHECK_ENABLED
