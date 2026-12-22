#pragma once

/*
  how far to turn down the VTOL roll and pitch gains while the wing and the
  lift motors share the aircraft

  In a transition both the control surfaces and the lift motors answer the
  same rate error, so together they answer too strongly, and lightly loaded
  lift motors answer late. The gains go down only while independent signals
  agree that the wing is flying, and any doubt gives full gains.

  No ArduPilot types in here, so that the same code can run on flight logs.
 */

#include <math.h>

class TransitionFade {
public:
    struct Input {
        bool forward;         // forward transition from VTOL
        bool back;            // VTOL flight that started from wing-borne flight
        bool airspeed_ok;     // a healthy airspeed sensor is in use
        float airspeed;       // m/s EAS
        float airspeed_min;   // m/s EAS
        float lift_load;      // lift motor throttle over hover throttle
        float elapsed_s;      // since the transition started, since the lift motors came on in a back transition
        float min_time_s;     // forward: full gains for this long
        float back_time_s;    // back: full gains again after this long
        float dt;             // s
    };

    // full gains above this lift motor load, all of the fade below the other
    static constexpr float LOAD_FULL_GAINS = 0.8f;
    static constexpr float LOAD_ALL_FADE = 0.3f;
    // part of airspeed_min at which the surfaces begin to count
    static constexpr float SPEED_START = 0.6f;
    // the gains go down in this time and come back in the other, s
    static constexpr float DOWN_TIME_S = 1.0f;
    static constexpr float UP_TIME_S = 0.25f;

    void reset() { fade = 0; }

    // 0 for full gains to 1 for all of the fade
    float update(const Input &in)
    {
        float target = 0;
        const float load_part = limit01((LOAD_FULL_GAINS - in.lift_load) / (LOAD_FULL_GAINS - LOAD_ALL_FADE));
        if (in.forward && in.airspeed_ok && in.elapsed_s >= in.min_time_s && in.airspeed_min > 0) {
            // the force of the surfaces goes with the square of the airspeed
            const float r = in.airspeed / in.airspeed_min;
            const float speed_part = limit01((r * r - SPEED_START * SPEED_START) / (1 - SPEED_START * SPEED_START));
            target = fminf(speed_part, load_part);
        } else if (in.back && in.back_time_s > 0) {
            // on a timer and not on airspeed, so that a pitot that sticks can
            // not hold the gains down
            target = fminf(limit01(2 * (1 - in.elapsed_s / in.back_time_s)), load_part);
        }
        fade = fmaxf(fminf(target, fade + in.dt / DOWN_TIME_S), fade - in.dt / UP_TIME_S);
        fade = limit01(fade);
        return fade;
    }

    // start a back transition: the wing carried the aircraft until now
    void start_back() { fade = 1; }

private:
    float fade = 0;
    static float limit01(float v) { return v > 0 ? (v < 1 ? v : 1) : 0; }
};
