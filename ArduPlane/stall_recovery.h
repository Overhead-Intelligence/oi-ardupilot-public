#pragma once

#include <stdint.h>

/*
  recovery from a stall in which one wing drops (STALL_RECOVERY)

  When a wing stalls in a turn or a pull-up, one side usually lets go first.
  That wing drops with the ailerons fully against it. Left alone, the pitch
  controller then makes it worse: it goes on pulling, and it adds turn
  coordination for the growing bank, so the wing stays stalled and the
  aircraft rolls on, often past 90 degrees.

  The recovery does what a pilot does: stop pulling until the wing flies
  again, roll the wings level, and pull out of the dive no harder than the
  wing can carry. Then it hands back, and lets go of the pull gently.

  It cannot see where the ailerons are, only where they should be. A jammed
  aileron rolls the aircraft against them too, and there an unloaded wing only
  costs height. So it starts only if the roll goes on getting faster while the
  wing carries load, and gives up as soon as taking the load off does not slow
  the roll down. After that it only keeps the flight mode from pushing while
  the aircraft is on its back with the nose far down.
 */
class StallRecovery {
public:
    // values of STALL_RECOVERY
    enum class Action : int8_t {
        DISABLED = 0,
        REPORT = 1,         // detect, report and log, change nothing
        SURFACES = 2,       // recover with the control surfaces
        LIFT_MOTORS = 3,    // the same, and start the lift motors at once
    };

    // look for a wing drop and run the recovery. Called every loop, before the
    // attitude controllers run
    void update();

    // true while the recovery flies the aircraft
    bool in_control() const { return recovering() && setting >= Action::SURFACES; }

    // true while the flight mode or the pilot flies, but must not pull too hard
    bool limits_pull() const { return state == State::EASE && setting >= Action::SURFACES; }

    // true while it flies, but must not push: the recovery gave up with the
    // aircraft on its back and the nose far down
    bool limits_push() const;

    // bank the recovery asks for
    int32_t get_nav_roll_cd() const;

    // pitch rate it asks for, or the highest one it allows, deg/s
    float get_pitch_rate_dps() const { return pitch_rate_dps; }

    // true while the lift motors should help
    bool wants_lift_motors() const;

private:
    enum class State : uint8_t {
        WATCH = 0,          // nothing wrong
        EASE = 1,           // a wing may be dropping, or has: pull less, no more than that
        UNLOAD = 2,         // a wing has dropped: take the load off it, roll level
        PULL_OUT = 3,       // it flies again: roll level and pull out
    };

    Action action() const;
    bool allowed() const;
    bool recovering() const { return state >= State::UNLOAD; }
    void measure(float dt);
    float slow_flight_lift() const;
    void learn_wing_lift();
    void start(uint32_t now_ms);
    void ease(uint32_t now_ms, uint32_t report_after_ms);
    void stop_easing(uint32_t now_ms);
    void unload(uint32_t now_ms);
    bool still_dropping() const;
    void stop(uint32_t now_ms, const char *how, uint32_t pause_for_ms = 0);
    void update_pitch_rate(uint32_t now_ms);
    bool no_stall(float dt);
    bool ready_to_hand_back() const;
    float height_m() const;
    void log_write(uint32_t now_ms);

    State state;
    Action setting;         // STALL_RECOVERY at the last update, DISABLED where it must not act
    float suspect_time;     // how long the aircraft has rolled against the ailerons, s
    float unloaded_time;    // how long it has with the load off the wing, s
    bool against_ailerons;  // it rolls against half aileron or more
    bool past_limit;        // the bank is past the roll limit and grows
    float roll_rate_lpf;    // 3 Hz low pass, deg/s
    float roll_change;      // how much faster than that the aircraft rolls, deg/s
    float most_roll_change;     // since half aileron works against the roll, deg/s
    float slowest_roll_rate;    // since it rolls against almost full aileron, deg/s
    bool dropping;          // a wing has dropped
    bool right_wing_dropped;    // the one that dropped, in a recovery
    float airspeed;         // equivalent airspeed, m/s
    float load;             // load factor, 5 Hz low pass
    float load_lpf;         // the same with a 3 Hz low pass after it
    float lift_peak;        // highest recent load factor per (m/s)^2 of airspeed
    float wing_lift;        // the same when the wing let go: the most it can make
    float wing_load;        // load factor the wing can carry at this airspeed
    float motor_load;       // load factor the lift motors carry
    float target_load;      // load factor the recovery aims for
    float pitch_rate_dps;   // pitch rate for that load
    float normal_rate_dps;  // pitch rate the flight mode would ask for in a recovery
    float ready_time;       // how long the aircraft has been ready to hand back, s
    float worst_bank_deg;
    float start_height_m;
    float lowest_height_m;
    uint32_t start_ms;      // of the recovery
    uint32_t state_ms;
    uint32_t report_ms;     // when to say that the pull is limited
    uint32_t stop_ms;
    uint32_t pause_ms;      // no new recovery for this long after stop_ms
    bool gave_up;           // the last recovery, because the wing was not stalled
    uint32_t ease_stop_ms;  // when limiting the pull did not help
    uint32_t last_update_ms;
    uint32_t last_log_ms;
};
