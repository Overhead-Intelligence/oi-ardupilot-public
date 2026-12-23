#include "Plane.h"

/*
  recovery from a stall in which one wing drops, see stall_recovery.h
 */

/*
  How a wing drop is recognised: the aircraft goes on rolling one way while
  the ailerons are well over the other way. In normal flight the roll follows
  the ailerons within a tenth of a second. This needs no stall speed or angle
  of attack, and the airspeed only to leave out a wing that carries little.

  It starts as a suspicion: the bank is past the roll limit and still growing
  against half aileron, or, at any bank, the aircraft rolls against full
  aileron. Past the roll limit the suspicion alone is enough to pull less, if
  the roll still gets faster: that often keeps the wing from dropping at all. A
  quick roll that overshoots its bank, as in AUTOTUNE at every stick reversal,
  is getting slower by then.

  With a jammed aileron pulling less only costs height. There the roll gets
  faster less and less quickly while the wing answers the pull, so the load
  rises. A wing at its limit does not carry more, however hard the pull
 */
static constexpr float SUSPECT_AILERON = 0.5f;      // part of full aileron
static constexpr float SUSPECT_ROLL_RATE = 5.0f;    // deg/s
static constexpr float SUSPECT_BANK = 5.0f;         // deg past ROLL_LIMIT_DEG
static constexpr float SUSPECT_TIME = 0.06f;        // s

/*
  With an aileron that is jammed or too weak the aircraft rolls against its
  ailerons too, because all this sees is where they should be. But there the
  wing flies, and a wing that flies resists the roll: by the time the ailerons
  are over, the roll hardly gets faster. If it does, the aircraft is on its
  side or upside down already, with little load on the wing. A wing drops
  while it carries as much as it can. So a wing has dropped if the roll has
  become faster by DROP_ROLL_GAIN against almost full aileron and still gets
  much faster, while the wing carries this part of the lift it takes to fly
  at AIRSPEED_MIN
 */
static constexpr float DROP_AILERON = 0.9f;         // part of full aileron
static constexpr float DROP_TIME = 0.2f;            // s
static constexpr float DROP_ROLL_GAIN = 12.0f;      // deg/s
static constexpr float DROP_LIFT = 0.55f;
static constexpr float DROP_ROLL_RATE = 10.0f;      // deg/s
static constexpr float FULL_AILERON = 0.98f;

// how fast the roll gets faster: the roll rate over its own 3 Hz low pass,
// deg/s. 1 deg/s there is a roll acceleration of 19 deg/s/s
static constexpr float ROLL_FASTER = 1.0f;
static constexpr float ROLL_MUCH_FASTER = 3.0f;
// the same as a part of the most since half aileron works against the roll
static constexpr float ROLL_FASTER_AS_EVER = 0.9f;

// the load does not rise any more: load factor over its own 3 Hz low pass, in
// the first part of a suspicion. Later it falls because the aircraft is on its side
static constexpr float LOAD_RISES = 0.01f;
static constexpr float LOAD_RISES_TIME = 0.4f;  // s

/*
  Load on the wing, as a part of what it carried when it let go
 */
static constexpr float LOAD_UNLOADED = 0.3f;    // while the wing drops, and while the lift points sideways or down
static constexpr float LOAD_PULL_OUT = 0.75f;   // in the pull-out
static constexpr float LOAD_MAX = 2.5f;         // and never aim for more than this load factor
static constexpr float LOAD_MAX_MOTORS = 3.0f;  // the same with the lift motors' part added
static constexpr float LOAD_HAND_BACK = 1.2f;   // load factor the wing must be able to carry to hand back

/*
  After a suspicion and after a recovery the nose is low, and the flight mode,
  or a pilot who still holds the stick back, would pull it up hard enough to
  stall the wing again. So the pull stays limited to LOAD_PULL_OUT for EASE_MS.
  Then the limit rises slowly, until the flight mode asks for no more than it
  or EASE_MAX_MS are over. Every new suspicion starts that again. So with the
  stick held back the wing can stay at its limit for as long as the pilot
  holds it: letting go of the limit would drop the wing. The aircraft says so
  after EASE_REPORT_MS, and again every EASE_REPORT_AGAIN_MS
 */
static constexpr uint32_t EASE_MS = 2000;
static constexpr uint32_t EASE_MAX_MS = 10000;
static constexpr float LOAD_EASE_RATE = 0.1f;   // part of what the wing can carry, per second
static constexpr uint32_t EASE_REPORT_MS = 500;
static constexpr uint32_t EASE_REPORT_AGAIN_MS = 5000;

/*
  Once the load is off a stalled wing the ailerons slow the roll down. If they
  do not, for this long and with so little load, it is no stall, or none that
  this ends. Then taking the load off only costs height, and the flight mode
  does better
 */
static constexpr float NO_STALL_LOAD = 0.5f;    // part of what the wing can carry
static constexpr float NO_STALL_TIME = 0.2f;    // s

// after giving up, wait until the aircraft has flown this long without rolling against its ailerons
static constexpr uint32_t GIVE_UP_PAUSE_MS = 10000;
// and with the nose further down than this do not push while on the back, deg
static constexpr float STEEP_PITCH = -45.0f;

// part of the lift motors' thrust, going by their throttle, that they make at airspeed
static constexpr float MOTOR_THRUST = 0.8f;

// how much the airspeed may be under the EKF's wind triangle airspeed, m/s
static constexpr float AIRSPEED_SLACK = 3.0f;

// pitch rate for a load that is off by all the wing can carry, deg/s
static constexpr float LOAD_GAIN = 52.0f;
// and against a nose that turns faster than the flight path curves, which
// changes the angle of attack: part of the difference
static constexpr float LOAD_DAMPING = 0.6f;
// The pull-out waits while the aircraft still rolls fast: the wing that goes
// down meets the air at a larger angle and would let go first. All of the
// pull-out's load up to this roll rate, none of it from twice as much, deg/s
static constexpr float PULL_OUT_ROLL_RATE = 60.0f;

static constexpr float PITCH_RATE_MAX = 60.0f;  // deg/s
static constexpr uint32_t UNLOAD_MAX_MS = 1000;
static constexpr uint32_t RECOVERY_MAX_MS = 8000;

StallRecovery::Action StallRecovery::action() const
{
    const Action value = Action(plane.g2.stall_recovery.get());
    switch (value) {
    case Action::DISABLED:
    case Action::REPORT:
    case Action::SURFACES:
    case Action::LIFT_MOTORS:
        return value;
    }
    // not one of the parameter's values
    return Action::DISABLED;
}

/*
  only in fixed-wing flight with the attitude controllers in charge
 */
bool StallRecovery::allowed() const
{
    if (!plane.arming.is_armed_and_safety_off() || !plane.is_flying() || plane.fly_inverted()) {
        return false;
    }
    if (plane.control_mode == &plane.mode_manual ||
        plane.control_mode == &plane.mode_stabilize ||
        plane.control_mode == &plane.mode_training ||
        plane.control_mode == &plane.mode_acro) {
        // the pilot flies the control surfaces
        return false;
    }
    if (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF ||
        plane.flight_stage == AP_FixedWing::FlightStage::LAND ||
        plane.flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING ||
        plane.flare_mode != Plane::FlareMode::FLARE_DISABLED) {
        // too low to trade height for airspeed
        return false;
    }
#if AP_SCRIPTING_ENABLED
    if (plane.nav_scripting_active()) {
        // a script flies the aircraft, aerobatics for example
        return false;
    }
#endif
#if AP_PLANE_SYSTEMID_ENABLED
    if (plane.g2.systemid.is_running_fw()) {
        return false;
    }
#endif
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    if (plane.mode_auto.in_pullup()) {
        return false;
    }
#endif
#if HAL_PARACHUTE_ENABLED
    if (plane.parachute.release_initiated()) {
        return false;
    }
#endif
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available()) {
        if (plane.quadplane.in_vtol_mode() || plane.quadplane.tailsitter.enabled()) {
            return false;
        }
        if (state == State::WATCH && plane.quadplane.in_assisted_flight()) {
            // the lift motors help already, in a transition for example. If
            // they start during a recovery it goes on: they follow it
            return false;
        }
    }
#endif
    return true;
}

float StallRecovery::height_m() const
{
    float down_m = 0;
    plane.ahrs.get_relative_position_D_home(down_m);
    return -down_m;
}

/*
  roll against the ailerons, airspeed, load, and the most lift the wing has
  made lately
 */
void StallRecovery::measure(float dt)
{
    if (!plane.ahrs.airspeed_EAS(airspeed)) {
        airspeed = plane.aparm.airspeed_cruise;
    }
    Vector3f air_vel;
    if (plane.ahrs.airspeed_vector_TAS(air_vel)) {
        // a blocked pitot does not show the speed gained in the dive, the
        // EKF's wind triangle does
        airspeed = MAX(airspeed, air_vel.length() / plane.ahrs.get_EAS2TAS() - AIRSPEED_SLACK);
    }
    airspeed = MAX(airspeed, 5.0f);

    load += calc_lowpass_alpha_dt(dt, 5.0f) * (-plane.ahrs.get_accel().z / GRAVITY_MSS - load);
    load_lpf += calc_lowpass_alpha_dt(dt, 3.0f) * (load - load_lpf);
    const float lift = load / sq(airspeed);
    lift_peak = MAX(lift, lift_peak * (1 - 0.5f * dt));

    const float bank = plane.ahrs.get_roll_deg();
    const float roll_rate = degrees(plane.ahrs.get_gyro().x);
    // part of full aileron that works against the roll
    const float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron) / SERVO_MAX;
    const float against = is_positive(roll_rate) ? -aileron : aileron;
    against_ailerons = against >= SUSPECT_AILERON && fabsf(roll_rate) >= SUSPECT_ROLL_RATE;

    past_limit = fabsf(bank) > plane.aparm.roll_limit + SUSPECT_BANK &&
                 is_positive(bank) == is_positive(roll_rate);
    const bool suspect = (past_limit && against_ailerons) ||
                         (against >= FULL_AILERON && fabsf(roll_rate) >= DROP_ROLL_RATE);
    suspect_time = suspect ? suspect_time + dt : 0;

    roll_rate_lpf += calc_lowpass_alpha_dt(dt, 3.0f) * (roll_rate - roll_rate_lpf);
    roll_change = is_positive(roll_rate) ? roll_rate - roll_rate_lpf : roll_rate_lpf - roll_rate;
    most_roll_change = against >= SUSPECT_AILERON ? MAX(most_roll_change, roll_change) : 0;

    slowest_roll_rate = against >= DROP_AILERON ? MIN(slowest_roll_rate, fabsf(roll_rate)) : INFINITY;
    dropping = suspect_time >= DROP_TIME && roll_change > ROLL_MUCH_FASTER &&
               fabsf(roll_rate) - slowest_roll_rate >= DROP_ROLL_GAIN &&
               lift >= DROP_LIFT * slow_flight_lift();
}

/*
  load factor per (m/s)^2 of airspeed in level flight at the lowest airspeed
  the aircraft may fly at
 */
float StallRecovery::slow_flight_lift() const
{
    const float airspeed_min = MAX(plane.aparm.airspeed_min.get(), 5);
    return 1 / sq(airspeed_min);
}

/*
  the wing has just shown the most lift it can make, at the weight and with
  the airspeed sensor the aircraft has
 */
void StallRecovery::learn_wing_lift()
{
    wing_lift = MAX(lift_peak, slow_flight_lift());
}

void StallRecovery::ease(uint32_t now_ms, uint32_t report_after_ms)
{
    state = State::EASE;
    state_ms = now_ms;
    report_ms = now_ms + report_after_ms;
}

/*
  limiting the pull does not help. Leave that for a while, a wing that drops
  still counts
 */
void StallRecovery::stop_easing(uint32_t now_ms)
{
    state = State::WATCH;
    ease_stop_ms = now_ms;
}

void StallRecovery::unload(uint32_t now_ms)
{
    state = State::UNLOAD;
    state_ms = now_ms;
    unloaded_time = 0;
    right_wing_dropped = is_positive(plane.ahrs.get_gyro().x);
}

/*
  the aircraft still rolls toward the wing that dropped
 */
bool StallRecovery::still_dropping() const
{
    const float roll_rate = degrees(plane.ahrs.get_gyro().x);
    return (right_wing_dropped ? roll_rate : -roll_rate) >= DROP_ROLL_RATE;
}

/*
  the bank to fly in a recovery: level. If it was the high wing that dropped,
  the aircraft rolls to level and past it by itself, and ailerons that help it
  there make that worse: stop the roll first
 */
int32_t StallRecovery::get_nav_roll_cd() const
{
    const int32_t roll_cd = plane.ahrs.roll_sensor;
    const bool high_wing_dropped = right_wing_dropped == (roll_cd < 0);
    return state == State::UNLOAD && high_wing_dropped ? roll_cd : 0;
}

void StallRecovery::start(uint32_t now_ms)
{
    unload(now_ms);
    start_ms = now_ms;
    learn_wing_lift();
    ready_time = 0;
    worst_bank_deg = 0;
    start_height_m = lowest_height_m = height_m();
    gcs().send_text(MAV_SEVERITY_WARNING, "Stall: %s wing dropped, bank %d",
                    right_wing_dropped ? "right" : "left",
                    int(fabsf(plane.ahrs.get_roll_deg())));
}

void StallRecovery::stop(uint32_t now_ms, const char *how, uint32_t pause_for_ms)
{
    gcs().send_text(MAV_SEVERITY_WARNING, "Stall %s: %.1fs, bank %d, lost %dm",
                    how, (now_ms - start_ms) * 0.001f, int(worst_bank_deg),
                    int(start_height_m - lowest_height_m));
    if (in_control() && plane.control_mode->does_auto_throttle()) {
        // TECS has been asking for a pitch it did not get. A full reset
        // would also make it take the present height for the wanted one, and
        // the aircraft sinks with every recovery
        plane.TECS_controller.reset_pitch_I();
        plane.TECS_controller.reset_throttle_I();
    }
    state = State::WATCH;
    suspect_time = 0;
    stop_ms = now_ms;
    pause_ms = pause_for_ms;
    gave_up = false;
}

/*
  the pitch rate that takes the wing to the wanted load. In a recovery no more
  than the flight mode asks for
 */
void StallRecovery::update_pitch_rate(uint32_t now_ms)
{
    wing_load = wing_lift * sq(airspeed);

    motor_load = 0;
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.in_assisted_flight()) {
        const auto *motors = plane.quadplane.motors;
        motor_load = MOTOR_THRUST * motors->get_throttle_out() / MAX(motors->get_throttle_hover(), 0.1f);
    }
#endif

    // how much of the lift points up
    const float up = plane.ahrs.get_rotation_body_to_ned().c.z;

    float part = LOAD_UNLOADED;
    if (state == State::PULL_OUT || (state == State::EASE && !(is_positive(suspect_time) && roll_change > ROLL_MUCH_FASTER))) {
        float pull = constrain_float(up / 0.7f, 0, 1);
        if (state == State::PULL_OUT) {
            const float roll_rate = fabsf(degrees(plane.ahrs.get_gyro().x));
            pull = MIN(pull, constrain_float(2 - roll_rate / PULL_OUT_ROLL_RATE, 0, 1));
        }
        part += (LOAD_PULL_OUT - LOAD_UNLOADED) * pull;
    }
    if (state == State::EASE && now_ms - state_ms > EASE_MS) {
        part += LOAD_EASE_RATE * (now_ms - state_ms - EASE_MS) * 0.001f;
    }
    // the accelerometers measure the lift motors' part too
    target_load = MIN(MIN(part * wing_load, LOAD_MAX) + motor_load, LOAD_MAX_MOTORS);

    // the rate at which the flight path curves with that load, and what it
    // takes to get to the load. When a wing drops the nose can swing through so
    // fast that without the damping the load shoots past what the wing can
    // carry, and it drops again
    const float tas = airspeed * plane.ahrs.get_EAS2TAS();
    const float curve_rate = degrees(GRAVITY_MSS / tas);    // per unit of load factor
    const float swing_rate = degrees(plane.ahrs.get_gyro().y) - curve_rate * (load - up);
    const float rate = curve_rate * (target_load - up) +
                       LOAD_GAIN * (target_load - load) / wing_load -
                       LOAD_DAMPING * swing_rate;
    pitch_rate_dps = constrain_float(rate, -PITCH_RATE_MAX, PITCH_RATE_MAX);
    if (!recovering()) {
        // it is a limit for the pitch controller
        return;
    }

    const float pitch_dem = plane.nav_pitch_cd * 0.01f + plane.g.pitch_trim +
                            SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * plane.g.kff_throttle_to_pitch * 0.01f;
    // the pitch controller also holds the nose up in a turn. Past the roll
    // limit it asks for less than this
    const float bank_rad = constrain_float(plane.ahrs.get_roll_rad(), -radians(80), radians(80));
    const float turn_rate = curve_rate * tanf(bank_rad) * sinf(bank_rad) * cosf(plane.ahrs.get_pitch_rad());
    normal_rate_dps = (pitch_dem - plane.ahrs.get_pitch_deg()) / MAX(plane.pitchController.tau().get(), 0.05f) + turn_rate;

    pitch_rate_dps = constrain_float(MIN(rate, normal_rate_dps), -PITCH_RATE_MAX, PITCH_RATE_MAX);
}

/*
  the load is off the wing, and still the aircraft rolls against the ailerons
  and does not get slower. With the lift motors helping there is another way
  to stop the roll
 */
bool StallRecovery::no_stall(float dt)
{
    if (!against_ailerons || is_positive(motor_load) || load >= NO_STALL_LOAD * wing_load) {
        unloaded_time = 0;
    } else if (roll_change > -ROLL_FASTER) {
        unloaded_time += dt;
    }
    return unloaded_time > NO_STALL_TIME;
}

/*
  The recovery gave up, and the aircraft is on its back with the nose far
  down. There the pitch controller pushes, because on its back that brings the
  nose up, and its usual rate limits do not apply. But the push bends the
  flight path round together with the roll, so the aircraft dives on for many
  seconds and does not come upright. Without the push, ailerons that work can
  roll it upright first, and then the flight mode pulls out. If a recovery ran
  out of time the wing may still be stalled. There the push takes load off it
 */
bool StallRecovery::limits_push() const
{
    return gave_up && setting >= Action::SURFACES && state == State::WATCH &&
           AP_HAL::millis() - stop_ms < pause_ms &&
           is_negative(plane.ahrs.get_rotation_body_to_ned().c.z) &&
           plane.ahrs.get_pitch_deg() < STEEP_PITCH;
}

/*
  the wings are level, the nose is up again or the flight mode would not pull
  harder than the recovery, and there is enough airspeed to carry the
  aircraft. With report only the flight mode may be in a turn
 */
bool StallRecovery::ready_to_hand_back() const
{
    const float level_deg = in_control() ? 20 : plane.aparm.roll_limit + SUSPECT_BANK;
    return state == State::PULL_OUT &&
           fabsf(plane.ahrs.get_roll_deg()) < level_deg &&
           (normal_rate_dps <= pitch_rate_dps || !is_negative(plane.ahrs.get_pitch_deg())) &&
           wing_load + motor_load >= LOAD_HAND_BACK;
}

void StallRecovery::update()
{
    const uint32_t now_ms = AP_HAL::millis();
    Action wanted = action();
    if (wanted != Action::DISABLED && !allowed()) {
        wanted = Action::DISABLED;
    }
    if (wanted != setting || now_ms - last_update_ms > 500) {
        // start afresh, for another setting too: the recovery takes over only
        // when a wing drops after it was switched on, never in the middle of
        // a stall it has only reported. A pause after giving up goes on
        if (recovering()) {
            // the flight mode was changed, for example
            stop(now_ms, in_control() ? "recovery stopped" : "not over");
        }
        state = State::WATCH;
        suspect_time = 0;
        slowest_roll_rate = INFINITY;
        most_roll_change = 0;
        roll_rate_lpf = degrees(plane.ahrs.get_gyro().x);
        load = -plane.ahrs.get_accel().z / GRAVITY_MSS;
        load_lpf = load;
        lift_peak = 0;
        setting = wanted;
    }
    if (setting == Action::DISABLED) {
        return;
    }
    last_update_ms = now_ms;
    const float dt = plane.scheduler.get_loop_period_s();
    measure(dt);

    switch (state) {
    case State::WATCH:
        unloaded_time = 0;
        if (now_ms - stop_ms < pause_ms) {
            if (is_positive(suspect_time)) {
                stop_ms = now_ms;
            }
            break;
        }
        if (dropping) {
            start(now_ms);
        } else if (past_limit && suspect_time >= SUSPECT_TIME && roll_change > ROLL_FASTER &&
                   (roll_change >= ROLL_FASTER_AS_EVER * most_roll_change ||
                    (suspect_time < LOAD_RISES_TIME && load - load_lpf < LOAD_RISES)) &&
                   now_ms - ease_stop_ms > GIVE_UP_PAUSE_MS) {
            ease(now_ms, EASE_REPORT_MS);
            learn_wing_lift();
        }
        break;
    case State::EASE: {
        // the last pitch rate the pitch controller asked for came up to the limit
        const bool held_back = plane.pitchController.get_pid_info().target >= pitch_rate_dps;
        if (dropping) {
            start(now_ms);
        } else if (is_positive(suspect_time)) {
            state_ms = now_ms;
        } else if (now_ms - state_ms > EASE_MS &&
                   (!held_back || now_ms - state_ms > EASE_MAX_MS)) {
            state = State::WATCH;
        }
        if (state == State::EASE && held_back && int32_t(now_ms - report_ms) >= 0) {
            report_ms = now_ms + EASE_REPORT_AGAIN_MS;
            gcs().send_text(MAV_SEVERITY_NOTICE, "%s: a wing may drop, bank %d",
                            limits_pull() ? "Pull limited" : "Pulling too hard",
                            int(fabsf(plane.ahrs.get_roll_deg())));
        }
        break;
    }
    case State::UNLOAD:
        if (!still_dropping() || now_ms - state_ms > UNLOAD_MAX_MS) {
            state = State::PULL_OUT;
            state_ms = now_ms;
            lift_peak = 0;
        }
        break;
    case State::PULL_OUT:
        if (suspect_time >= SUSPECT_TIME && roll_change > ROLL_MUCH_FASTER && now_ms - state_ms > 300) {
            // it dropped again: the wing can carry less than it seemed
            unload(now_ms);
            wing_lift = constrain_float(lift_peak, 0.8f * wing_lift, wing_lift);
        }
        break;
    }

    if (state != State::WATCH) {
        update_pitch_rate(now_ms);
        if (no_stall(dt) && setting >= Action::SURFACES) {
            if (recovering()) {
                stop(now_ms, "recovery gave up", GIVE_UP_PAUSE_MS);
                gave_up = true;
            } else {
                stop_easing(now_ms);
            }
        }
    }

    if (recovering()) {
        worst_bank_deg = MAX(worst_bank_deg, fabsf(plane.ahrs.get_roll_deg()));
        lowest_height_m = MIN(lowest_height_m, height_m());

        ready_time = ready_to_hand_back() ? ready_time + dt : 0;
        if (ready_time > 0.3f) {
            stop(now_ms, "over");
            ease(now_ms, EASE_REPORT_AGAIN_MS);
        } else if (now_ms - start_ms > RECOVERY_MAX_MS) {
            // it does not get the aircraft level. If it dropped again just
            // now, taking the load off once more does not help either
            const bool keeps_dropping = now_ms - state_ms < 2000;
            stop(now_ms, in_control() ? "recovery timeout" : "not over",
                 keeps_dropping ? GIVE_UP_PAUSE_MS : 0);
            if (!keeps_dropping) {
                ease(now_ms, EASE_REPORT_AGAIN_MS);
            }
        }
    }

    log_write(now_ms);
}

bool StallRecovery::wants_lift_motors() const
{
    return setting == Action::LIFT_MOTORS && recovering() &&
           (state == State::UNLOAD || fabsf(plane.ahrs.get_roll_deg()) > 30);
}

// @LoggerMessage: STLR
// @Description: Wing drop detection and stall recovery (STALL_RECOVERY), logged while the aircraft rolls against the ailerons, during a recovery and while Ctl is not 0
// @Field: TimeUS: Time since system startup
// @Field: St: 0 watching, 1 the pull is limited because a wing may be dropping or has just dropped, 2 a wing has dropped and the load is taken off it, 3 rolling level and pulling out
// @Field: Ctl: bit 0 the recovery sets the pitch rate or limits it (St 1), bit 1 it asks for the lift motors, bit 2 it gave up and the flight mode must not push
// @Field: T: how long the aircraft has rolled against the ailerons
// @Field: As: equivalent airspeed
// @Field: N: load factor, 5 Hz low pass
// @Field: NW: load factor the wing can carry at this airspeed
// @Field: NT: load factor the recovery aims for
// @Field: QD: pitch rate the recovery asks for, or the highest one it allows (St 1)
// @Field: Lost: height lost so far
void StallRecovery::log_write(uint32_t now_ms)
{
#if HAL_LOGGING_ENABLED
    if ((state == State::WATCH && suspect_time < 0.05f && !limits_push()) || now_ms - last_log_ms < 20) {
        return;
    }
    last_log_ms = now_ms;
    const bool active = state != State::WATCH;
    AP::logger().WriteStreaming("STLR", "TimeUS,St,Ctl,T,As,N,NW,NT,QD,Lost",
                                "s--sn---km", "F--00---00", "QBBfffffff",
                                AP_HAL::micros64(),
                                uint8_t(state),
                                uint8_t((in_control() || limits_pull() ? 1U : 0U) |
                                        (wants_lift_motors() ? 2U : 0U) |
                                        (limits_push() ? 4U : 0U)),
                                suspect_time,
                                airspeed,
                                load,
                                (active ? wing_lift : lift_peak) * sq(airspeed),
                                active ? target_load : 0.0f,
                                active ? pitch_rate_dps : 0.0f,
                                recovering() ? start_height_m - lowest_height_m : 0.0f);
#endif
}
