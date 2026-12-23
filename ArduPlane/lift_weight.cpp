#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

#include <AP_ESC_Telem/AP_ESC_Telem.h>
#include <AP_Logger/AP_Logger.h>

// the propellers and the wing make extra lift in a wind, so the aircraft
// would seem light. m/s
#define LIFT_WEIGHT_MAX_AIRSPEED 6.0f
#define LIFT_WEIGHT_MAX_TILT_DEG 10.0f
// clear of ground effect, m
#define LIFT_WEIGHT_MIN_HEIGHT 3.0f
// the speeds are never raised by more than this
#define LIFT_WEIGHT_MAX_SPEED_RATIO 1.2f

const AP_Param::GroupInfo LiftWeight::var_info[] = {
    // @Param: OPTIONS
    // @DisplayName: Weight measurement options
    // @Description: Measures the weight of a QuadPlane from the speed of its lift motors while it climbs or hovers vertically. This needs ESC telemetry with RPM from every lift motor and a measured outside air temperature, from a script or, without one, a DroneCAN barometer. A barometer in a warm place makes the aircraft seem light. The weight is sent to the ground station, with a warning when it differs from WGT_DECLARED. Raise speeds: AIRSPEED_STALL and the lowest speed TECS flies (AIRSPEED_MIN) go up with the square root of the weight above WGT_REF, using the heavier of the measured and the declared weight. They never go below the parameters.
    // @Bitmask: 0:Measure the weight, 1:Raise stall and minimum speeds for a heavy aircraft
    // @User: Advanced
    AP_GROUPINFO_FLAGS("OPTIONS", 1, LiftWeight, options, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: K
    // @DisplayName: Weight per lift motor speed squared
    // @Description: Weight in kg for each 1e7 rpm^2, summed over the lift motors, in a hover at an air density of 1.225 kg/m^3. Get it from a flight at a weight read from a scale: new value = old value * scale weight / weight in the WGT log message.
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("K", 2, LiftWeight, k, 0),

    // @Param: CLIMB
    // @DisplayName: Weight correction for climb rate
    // @Description: A climbing propeller needs more speed for the same thrust. This much of the speed of each lift motor does no work per m/s of climb. Set it so that the weight measured in a climb and in a hover of the same flight agree. When it is too low a climbing aircraft seems heavy.
    // @Units: RPM
    // @Range: 0 1000
    // @User: Advanced
    AP_GROUPINFO("CLIMB", 3, LiftWeight, climb_coeff, 0),

    // @Param: DECLARED
    // @DisplayName: Declared weight
    // @Description: Takeoff weight the crew or the companion computer gives for this flight. 0 when none is given.
    // @Units: kg
    // @Range: 0 200
    // @User: Standard
    AP_GROUPINFO("DECLARED", 4, LiftWeight, declared_kg, 0),

    // @Param: REF
    // @DisplayName: Weight for AIRSPEED_STALL
    // @Description: The weight at which AIRSPEED_STALL and AIRSPEED_MIN are right. Used when WGT_OPTIONS raises the speeds.
    // @Units: kg
    // @Range: 0 200
    // @User: Standard
    AP_GROUPINFO("REF", 5, LiftWeight, reference_kg, 0),

    // @Param: WARN
    // @DisplayName: Weight difference for a warning
    // @Description: Difference between the measured and the declared weight that gives a warning.
    // @Units: %
    // @Range: 3 50
    // @User: Standard
    AP_GROUPINFO("WARN", 6, LiftWeight, warn_pct, 8),

    AP_GROUPEND
};

LiftWeight::LiftWeight()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool LiftWeight::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    if (options.get() == 0 || !plane.quadplane.available()) {
        return true;
    }
    if (option_is_set(Option::MEASURE) && !is_positive(k)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "WGT_K not set");
        return false;
    }
    if (option_is_set(Option::RAISE_SPEEDS) && (!is_positive(reference_kg) || !is_positive(plane.aparm.airspeed_stall))) {
        hal.util->snprintf(failure_msg, failure_msg_len, "WGT_REF or AIRSPEED_STALL not set");
        return false;
    }
    return true;
}

/*
  true when the lift motors alone hold the aircraft up
 */
bool LiftWeight::lift_motors_carry_aircraft() const
{
    const QuadPlane &quadplane = plane.quadplane;
    return hal.util->get_soft_armed() && plane.is_flying() && quadplane.in_vtol_mode() &&
           quadplane.motors->get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED;
}

LiftWeight::Missing LiftWeight::get_sample(LiftWeightModel::Input &in) const
{
    float temperature_C;
    if (!plane.barometer.healthy() || !plane.barometer.get_measured_air_temperature(temperature_C)) {
        return Missing::TEMPERATURE;
    }
    in.density_ratio = plane.barometer.get_pressure() / (ISA_GAS_CONSTANT * C_TO_KELVIN(temperature_C)) / SSL_AIR_DENSITY;

    in.rpm_sum = 0;
    in.rpm_sq_sum = 0;
#if HAL_WITH_ESC_TELEM
    uint32_t mask = plane.quadplane.motors->get_motor_mask();
    if (mask == 0) {
        return Missing::RPM;
    }
    for (uint8_t i=0; mask != 0; i++, mask >>= 1) {
        if ((mask & 1U) == 0) {
            continue;
        }
        float rpm;
        if (!AP::esc_telem().get_rpm(i, rpm) || !is_positive(rpm)) {
            return Missing::RPM;
        }
        in.rpm_sum += rpm;
        in.rpm_sq_sum += sq(rpm);
    }
#else
    return Missing::RPM;
#endif

    float vel_down;
    if (!plane.ahrs.get_velocity_D(vel_down)) {
        return Missing::STEADY;
    }
    in.climb_rate = -vel_down;
    in.load_factor = load_factor;

    float airspeed;
    if (plane.ahrs.using_airspeed_sensor() && plane.ahrs.airspeed_EAS(airspeed) && airspeed > LIFT_WEIGHT_MAX_AIRSPEED) {
        return Missing::STEADY;
    }
    if (fabsf(plane.ahrs.get_roll_deg()) > LIFT_WEIGHT_MAX_TILT_DEG ||
        fabsf(plane.ahrs.get_pitch_deg()) > LIFT_WEIGHT_MAX_TILT_DEG ||
        plane.relative_altitude - ground_alt_m < LIFT_WEIGHT_MIN_HEIGHT ||
        plane.quadplane.motors->get_throttle() < 0.5f * plane.quadplane.motors->get_throttle_hover() ||
        !LiftWeightModel::usable(in)) {
        return Missing::STEADY;
    }
    return Missing::NOTHING;
}

// the wing takes over, or the aircraft has landed
void LiftWeight::end_phase()
{
    const bool takeoff = from_ground;
    in_phase = false;
    from_ground = false;
    if (!takeoff || model.valid() || !hal.util->get_soft_armed() || !plane.is_flying()) {
        return;
    }
    const char *reason = missing == Missing::TEMPERATURE ? "no air temperature" :
                         missing == Missing::RPM ? "no lift motor RPM" : "no steady climb";
    gcs().send_text(MAV_SEVERITY_WARNING, "Weight not measured, %s", reason);
}

/*
  the stall speed goes with the square root of the weight. Take the heavier of
  the 2 weights: flying too fast for a light aircraft does no harm
 */
void LiftWeight::update_speed_ratio()
{
    float ratio = 1;
    if (option_is_set(Option::RAISE_SPEEDS) && is_positive(reference_kg)) {
        ratio = sqrtf(MAX(MAX(measured_kg, declared_kg.get()), 0) / reference_kg);
    }
    plane.aparm.weight_speed_ratio = constrain_float(ratio, 1, LIFT_WEIGHT_MAX_SPEED_RATIO);
}

void LiftWeight::update()
{
    if (options.get() == 0 || !plane.quadplane.available() || plane.quadplane.motors == nullptr) {
        plane.aparm.weight_speed_ratio = 1;
        return;
    }

    // load factor from the change of the climb rate, 1 s low pass. The lift
    // motors shake the accelerometers by up to 0.3 g, so a sample of those is
    // no measure of a steady climb
    float vel_down;
    if (plane.ahrs.get_velocity_D(vel_down)) {
        const float lf = (1 + (last_vel_down - vel_down) / (0.1f * GRAVITY_MSS)) /
                         MAX(plane.ahrs.cos_roll() * plane.ahrs.cos_pitch(), 0.5f);
        load_factor += calc_lowpass_alpha_dt(0.1f, 0.16f) * (lf - load_factor);
        last_vel_down = vel_down;
    }

    const bool armed = hal.util->get_soft_armed();
    if (armed && !was_armed && !plane.is_flying()) {
        // the load may have changed on the ground. Armed again in the air it
        // has not, and the raised speeds must not drop
        measured_kg = 0;
    }
    was_armed = armed;

    if (option_is_set(Option::MEASURE) && is_positive(k)) {
        const bool on_ground = !armed || !plane.is_flying();
        if (on_ground) {
            ground_alt_m = plane.relative_altitude;
            from_ground = true;
        }
        if (!lift_motors_carry_aircraft()) {
            if (in_phase) {
                end_phase();
            }
            if (!on_ground && plane.quadplane.motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN) {
                // on the wing, the next hover is a landing
                from_ground = false;
            }
        } else {
            if (!in_phase) {
                in_phase = true;
                reported = false;
                model.reset();
            }
            LiftWeightModel::Input in {};
            in.dt = 0.1;
            missing = get_sample(in);
            if (missing == Missing::NOTHING) {
                model.update(in, climb_coeff);
            }
            if (model.valid()) {
                measured_kg = model.weight(k);
                if (!reported) {
                    reported = true;
                    const float diff_pct = is_positive(declared_kg) ? 100 * (measured_kg / declared_kg - 1) : 0;
                    if (fabsf(diff_pct) > warn_pct) {
                        gcs().send_text(MAV_SEVERITY_WARNING, "Weight measures %.1f kg, declared %.1f", measured_kg, declared_kg.get());
                    } else {
                        gcs().send_text(MAV_SEVERITY_INFO, "Weight measures %.1f kg", measured_kg);
                    }
                }
            }
            update_speed_ratio();
            write_log(in);
            return;
        }
    }
    update_speed_ratio();
}

void LiftWeight::write_log(const LiftWeightModel::Input &in) const
{
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: WGT
    // @Description: Weight from the lift motors
    // @Field: TimeUS: Time since system startup
    // @Field: Wt: measured weight, 0 until there is one
    // @Field: Decl: declared weight, WGT_DECLARED
    // @Field: SpR: ratio by which the stall and minimum speeds are raised
    // @Field: T: time measured
    // @Field: Den: air density over 1.225 kg/m^3
    // @Field: Clb: climb rate
    // @Field: Rsq: sum of the lift motor speeds squared, in 1e7 rpm^2
    // @Field: Mis: why this sample is not used: 0 it is used, 1 no air temperature, 2 no RPM, 3 not a steady climb or hover
    AP::logger().WriteStreaming("WGT",
                                "TimeUS,Wt,Decl,SpR,T,Den,Clb,Rsq,Mis",
                                "s---s-n--", "F--------", "QfffffffB",
                                AP_HAL::micros64(),
                                measured_kg,
                                declared_kg.get(),
                                plane.aparm.weight_speed_ratio,
                                model.time_s,
                                in.density_ratio,
                                in.climb_rate,
                                in.rpm_sq_sum * 1e-7f,
                                uint8_t(missing));
#endif
}

#endif // HAL_QUADPLANE_ENABLED
