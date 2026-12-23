#pragma once

#include <math.h>

/*
  What the wing says about the airspeed, without GPS.

  In wing-borne flight the wing's angle of attack is the pitch angle minus
  the climb angle. The lift it makes, as a fraction of the most it can make,
  is close to a straight line in that angle: 0 at the zero-lift angle and 1
  at the stall. The same fraction follows from the airspeed reading, the
  measured load factor and the stall speed: load x (stall speed / airspeed)^2.
  A pitot that reads wrong makes the two disagree.

  Rising and sinking air moves the climb angle, so the difference is low
  pass filtered, and the check only sees large errors.

  Plain floats and no other ArduPilot code, so it can be replayed on logs.
 */
class PitotWingModel
{
public:
    // time constant of the filter on the difference, s
    static constexpr float FILTER_TC = 4.0f;
    // below this angle above zero lift the wing's own airspeed means nothing
    static constexpr float MIN_LIFT_ANGLE_DEG = 1.0f;
    // past the stall the lift no longer grows with the angle, so a deeply
    // stalled wing must not give an airspeed far below the stall speed
    static constexpr float MAX_LIFT_ANGLE_SCALE = 1.3f;

    struct Input {
        float dt;               // time since the last update, s
        float eas;              // airspeed reading, m/s EAS
        float eas2tas;
        float pitch_deg;
        float roll_deg;
        float climb_rate;       // m/s, up positive
        float load_factor;      // measured, 1 in level flight
        float stall_speed;      // 1 g stall speed, m/s EAS
        float zero_lift_deg;    // angle of attack at which the wing makes no lift
        float stall_range_deg;  // from there to the stall
    };

    void reset() { diff_deg = 0; started = false; }

    // returns the filtered difference in degrees: positive when the wing
    // flies at a larger angle than the reading needs, so the pitot reads high
    float update(const Input &in)
    {
        const float eas = fmaxf(in.eas, 5.0f);
        angle_deg = angle_of_attack_deg(in, eas);

        const float ratio = in.stall_speed / eas;
        lift_fraction = fmaxf(in.load_factor, 0.0f) * ratio * ratio;
        expected_deg = in.zero_lift_deg + lift_fraction * in.stall_range_deg;

        const float alpha = in.dt / (in.dt + FILTER_TC);
        float diff = angle_deg - expected_deg;
        if (in.eas < in.stall_speed) {
            // a large angle is then a stall, and not a reading that is too high
            diff = fminf(diff, 0.0f);
        }
        diff_deg += alpha * (diff - diff_deg);

        // the airspeed at which the wing makes this lift at this angle. The
        // climb angle in it comes from this airspeed and not from the reading,
        // which may be the one that is wrong
        if (!started) {
            wing_eas = fmaxf(eas, in.stall_speed);
        }
        const float lift_angle_deg = angle_of_attack_deg(in, wing_eas) - in.zero_lift_deg;
        if (!started) {
            started = true;
            mean_lift_angle_deg = lift_angle_deg;
            mean_load = in.load_factor;
        }
        mean_lift_angle_deg += alpha * (lift_angle_deg - mean_lift_angle_deg);
        mean_load += alpha * (in.load_factor - mean_load);
        const float angle = fminf(fmaxf(mean_lift_angle_deg, MIN_LIFT_ANGLE_DEG), MAX_LIFT_ANGLE_SCALE * in.stall_range_deg);
        wing_eas = in.stall_speed * sqrtf(fmaxf(mean_load, 0.1f) * in.stall_range_deg / angle);
        stall_eas = in.stall_speed * sqrtf(fminf(fmaxf(mean_load, 0.0f), 1.0f));
        return diff_deg;
    }

    float angle_deg = 0;      // angle of attack from pitch and climb angle
    float expected_deg = 0;   // angle of attack the airspeed reading needs
    float lift_fraction = 0;  // of the most lift the wing can make, from the reading
    float diff_deg = 0;       // filtered angle_deg - expected_deg
    float wing_eas = 0;       // airspeed from the wing's angle and load, m/s EAS, filtered. Good to about 3 m/s
    float stall_eas = 0;      // stall speed at this load, or at 1 g if it is larger, m/s EAS, filtered. Needs no attitude

private:
    // angle of attack from the pitch angle and the climb angle at this airspeed
    static float angle_of_attack_deg(const Input &in, float eas)
    {
        const float rad2deg = 57.29578f;
        const float tas = fmaxf(eas * in.eas2tas, 8.0f);
        const float climb_angle_deg = asinf(fminf(fmaxf(in.climb_rate / tas, -0.6f), 0.6f)) * rad2deg;
        const float cos_roll = fmaxf(cosf(in.roll_deg / rad2deg), 0.5f);
        return (in.pitch_deg - climb_angle_deg) / cos_roll;
    }

    bool started = false;
    float mean_lift_angle_deg = 0;
    float mean_load = 1;
};
