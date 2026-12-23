#pragma once

/*
  the aircraft's weight from the speed of its lift motors

  A fixed pitch propeller makes thrust in proportion to air density and to its
  speed squared, less a part that grows with how fast it climbs through the
  air:

    weight * load factor = K * density ratio * sum(rpm^2 - B * climb rate * rpm)

  A QuadPlane usually climbs straight from the ground into its transition, so
  the climb is the only time to measure the weight before the wing has to
  carry it.

  No ArduPilot types in here, so that the same code can run on flight logs.
 */

#include <math.h>
#include <stdint.h>

class LiftWeightModel {
public:
    struct Input {
        float rpm_sum;        // sum of the lift motor speeds, rpm
        float rpm_sq_sum;     // sum of their squares, rpm^2
        float density_ratio;  // air density / 1.225 kg/m^3
        float climb_rate;     // m/s, up positive
        float load_factor;    // 1 in steady flight
        float dt;             // s
    };

    // samples needed before the weight means something, s
    static constexpr float MIN_TIME_S = 8.0f;

    void reset() { time_s = 0; index_sum = 0; load_sum = 0; }

    // true when a sample is close enough to a steady climb or hover. A
    // descent is not: the propellers then fly in their own wake
    static bool usable(const Input &in)
    {
        return in.climb_rate > -0.5f && in.climb_rate < 4.0f &&
               in.load_factor > 0.8f && in.load_factor < 1.2f &&
               in.density_ratio > 0.4f && in.density_ratio < 1.5f;
    }

    void update(const Input &in, float climb_coeff)
    {
        // in units of 1e7 rpm^2 so that K is a handy number
        index_sum += in.dt * in.density_ratio * (in.rpm_sq_sum - climb_coeff * in.climb_rate * in.rpm_sum) * 1e-7f;
        load_sum += in.dt * in.load_factor;
        time_s += in.dt;
    }

    bool valid() const { return time_s >= MIN_TIME_S && load_sum > 0 && index_sum > 0; }

    // weight in kg, only when valid()
    float weight(float k) const { return k * index_sum / load_sum; }

    float time_s = 0;

private:
    float index_sum = 0;
    float load_sum = 0;
};
