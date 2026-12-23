/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  Plans a height path over the ground ahead.

  In: the wanted height every few tens of metres, from a little behind the
  aircraft to as far ahead as is known. Out: a path that
   - ignores bumps shorter than the smoothing distance, but never cuts more
     than a set margin below the wanted height;
   - starts each climb early enough for the climb rate available, and doesn't
     descend faster than the aircraft can;
   - rounds crests and valleys to a set vertical acceleration.
  It also gives the smoother path that the throttle follows, so that speed
  absorbs the short climbs and descents.
 */
#pragma once

#include "AP_EnergyControl_config.h"

#if AP_ENERGYCONTROL_ENABLED

#include <AP_Math/AP_Math.h>

class AP_HeightPath {
public:
    static const uint8_t max_points = 72;

    struct Limits {
        float ground_speed;     // m/s
        float climb_rate;       // m/s, up
        float sink_rate;        // m/s, positive down
        float accel;            // m/s/s, for crests and valleys
        float smoothing;        // m, half width of the smoothing window
        float margin;           // m, furthest below the wanted height
        float energy_smoothing; // m, half width of the throttle's window
        float energy_band;      // m, furthest the throttle's path may be from the path
    };
    struct Point {
        float height, climb_rate, accel;
        float energy_height, energy_rate;
    };

    // plan over n wanted heights, spacing metres apart
    void plan(const float *wanted, uint8_t n, float spacing, const Limits &limits);

    // the path at a distance from the first point
    Point at(float distance, float ground_speed) const;

    bool valid() const { return _n >= 4; }

private:
    float _path[max_points];
    float _energy[max_points];
    uint8_t _n;
    float _ds;

    void smooth(const float *in, float *out, float half_width) const;
    static void sample(const float *v, uint8_t n, float x, float ds, float &value, float &slope, float &curve);
};

#endif  // AP_ENERGYCONTROL_ENABLED
