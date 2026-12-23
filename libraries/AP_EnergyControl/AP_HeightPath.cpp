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

#include "AP_HeightPath.h"

#if AP_ENERGYCONTROL_ENABLED

// C++11 needs this where the value is taken by reference, as in MIN()
const uint8_t AP_HeightPath::max_points;

// weighted mean over a triangular window. Has no lag, as it looks both ways
void AP_HeightPath::smooth(const float *in, float *out, float half_width) const
{
    const float w = half_width / _ds;
    const int16_t reach = int16_t(w);
    for (int16_t i = 0; i < _n; i++) {
        // near the ends the window narrows, to stay centred
        const int16_t r = MIN(reach, MIN(i, int16_t(_n - 1 - i)));
        const float width = MIN(w, r + 1.0f);
        float sum = in[i], weight = 1.0f;
        for (int16_t k = 1; k <= r; k++) {
            const float g = MAX(1.0f - k / width, 0.0f);
            sum += g * (in[i - k] + in[i + k]);
            weight += 2.0f * g;
        }
        out[i] = sum / weight;
    }
}

void AP_HeightPath::plan(const float *wanted, uint8_t n, float spacing, const Limits &limits)
{
    _n = MIN(n, max_points);
    _ds = MAX(spacing, 1.0f);
    if (_n < 4) {
        return;
    }
    const float V = MAX(limits.ground_speed, 5.0f);
    const float curve = MAX(limits.accel, 0.1f) / sq(V);        // 1/m
    const float up = MAX(limits.climb_rate, 0.2f) / V;
    const float down = MAX(limits.sink_rate, 0.2f) / V;

    // smooth, but keep above the wanted height less the margin
    float floor_[max_points];
    smooth(wanted, floor_, limits.smoothing);
    for (uint8_t i = 0; i < _n; i++) {
        floor_[i] = MAX(floor_[i], wanted[i] - limits.margin);
    }

    /*
      the lowest path over that which keeps to the slope limits and rounds
      the crests. Each point lifts its neighbours by its own height less a
      curve that starts as a parabola and becomes a straight slope
     */
    for (uint8_t i = 0; i < _n; i++) {
        _path[i] = floor_[i];
    }
    for (const bool ahead : { false, true }) {
        const float slope = ahead ? up : down;
        const float knee = slope / curve;
        float drop[max_points];
        for (uint8_t d = 1; d < _n; d++) {
            const float x = d * _ds;
            drop[d] = x < knee ? 0.5f * curve * sq(x) : slope * (x - 0.5f * knee);
        }
        for (uint8_t i = 0; i < _n; i++) {
            const uint8_t furthest = ahead ? _n - 1 - i : i;
            const float *point = &floor_[i];
            float best = _path[i];
            for (uint8_t d = 1; d <= furthest; d++) {
                point += ahead ? 1 : -1;
                best = MAX(best, *point - drop[d]);
            }
            _path[i] = best;
        }
    }

    /*
      round the valleys: take off a parabola, stretch a string over what is
      left, and put the parabola back
     */
    uint8_t hull[max_points];
    uint8_t m = 0;
    const auto bent = [&](uint8_t i) { return _path[i] - 0.5f * curve * sq(i * _ds); };
    for (uint8_t i = 0; i < _n; i++) {
        while (m >= 2) {
            const uint8_t a = hull[m - 2], b = hull[m - 1];
            if ((bent(b) - bent(a)) * (i - a) > (bent(i) - bent(a)) * (b - a)) {
                break;
            }
            m--;
        }
        hull[m++] = i;
    }
    for (uint8_t k = 0; k + 1 < m; k++) {
        const uint8_t a = hull[k], b = hull[k + 1];
        const float ya = bent(a), yb = bent(b);
        for (uint8_t i = a + 1; i < b; i++) {
            _path[i] = ya + (yb - ya) * (i - a) / float(b - a) + 0.5f * curve * sq(i * _ds);
        }
    }

    // the throttle's path: smoother still, within what speed can absorb
    float wide[max_points];
    smooth(_path, wide, limits.energy_smoothing);
    for (uint8_t i = 0; i < _n; i++) {
        wide[i] = constrain_float(wide[i], _path[i] - limits.energy_band, _path[i] + limits.energy_band);
    }
    smooth(wide, _energy, 2.5f * _ds);
}

// value, slope and curvature of a smooth curve near evenly spaced points
void AP_HeightPath::sample(const float *v, uint8_t n, float x, float ds, float &value, float &slope, float &curve)
{
    // quadratic B-spline, centred on the nearest point
    const float p = constrain_float(x / ds, 1.0f, n - 2.0f);
    const uint8_t i = constrain_float(floorf(p + 0.5f), 1.0f, n - 2.0f);
    const float t = p - i;      // -0.5 to 0.5
    const float a = v[i - 1], b = v[i], c = v[i + 1];
    value = 0.5f * sq(0.5f - t) * a + (0.75f - sq(t)) * b + 0.5f * sq(0.5f + t) * c;
    slope = ((t - 0.5f) * a - 2.0f * t * b + (t + 0.5f) * c) / ds;
    curve = (a - 2.0f * b + c) / sq(ds);
}

AP_HeightPath::Point AP_HeightPath::at(float distance, float ground_speed) const
{
    Point r {};
    if (_n < 4) {
        return r;
    }
    float slope, curve;
    sample(_path, _n, distance, _ds, r.height, slope, curve);
    r.climb_rate = slope * ground_speed;
    r.accel = curve * sq(ground_speed);
    sample(_energy, _n, distance, _ds, r.energy_height, slope, curve);
    r.energy_rate = slope * ground_speed;
    return r;
}

#endif  // AP_ENERGYCONTROL_ENABLED
