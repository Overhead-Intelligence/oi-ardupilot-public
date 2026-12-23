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
  Follows mission legs and loiter circles, as an alternative to the L1
  controller.

  L1 steers for a point a set distance ahead on the line. It knows nothing of
  how tightly the aircraft can turn, so it starts to roll out too late and
  crosses the line. This one works out, from the distance to the line, the
  course that a circle at a usable bank angle would have there if it ended
  exactly on the line, and flies that:
   - near the line it is a second order loop with PATH_PERIOD and PATH_DAMPING;
   - further away it is that circle, and further still a right angle;
   - the turn rate along the circle, and that of a loiter, is fed forward;
   - position and course are predicted over the time that a roll takes;
   - what turn rate the aircraft gets from its bank is learned in turns;
   - courses are turned into headings with the wind estimate, so it still
     points the right way when the wind is stronger than the airspeed.
  It also says how far before a waypoint to start the turn onto the next leg.

  Everything it doesn't do itself is passed on to L1, and with PATH_OPTIONS
  0 that is everything.
 */
#pragma once

#include "AP_PathControl_config.h"

#if AP_PATHCONTROL_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_Navigation/AP_Navigation.h>
#include <AP_L1_Control/AP_L1_Control.h>
#include <AP_AHRS/AP_AHRS.h>
#include "AP_HeightPath.h"

class AP_PathControl : public AP_Navigation {
public:
    AP_PathControl(AP_AHRS &ahrs, AP_L1_Control &L1)
        : _ahrs(ahrs)
        , _L1(L1)
    {
        AP_Param::setup_object_defaults(this, var_info);
    }

    /* Do not allow copies */
    CLASS_NO_COPY(AP_PathControl);

    enum class Option : uint8_t {
        LATERAL         = 0,    // follow lines and circles with this controller
        TURN_EARLY      = 1,    // start turns where the turn radius needs it
        HEIGHT_PATH     = 2,    // plan the height over terrain ahead for TECS
        RANGEFINDER     = 3,    // correct the terrain height with the rangefinder
    };
    bool option_is_set(Option option) const {
        return (_options.get() & (1U << uint8_t(option))) != 0;
    }

    // what the vehicle allows now. Set before each navigation update
    // equivalent airspeed now, and that of a stall in level flight. Limits
    // the bank so that a turn soon after a transition or a climb doesn't stall
    void set_stall_margin(float airspeed, float stall_speed);

    // roll_rate_dps is the limit on the roll rate, 0 for none
    void set_limits(bool allowed, float roll_limit_deg, float roll_rate_dps) {
        _allowed = allowed;
        _roll_limit_deg = roll_limit_deg;
        _roll_rate = is_positive(roll_rate_dps) ? constrain_float(roll_rate_dps, 20.0f, 90.0f) : 60.0f;
    }

    // limits for the height path over terrain
    AP_HeightPath::Limits height_limits(float ground_speed, float climb_rate, float sink_rate) const;

    float height_lead() const { return constrain_float(_height_lead, 0.0f, 3.0f); }
    float height_time_constant() const { return _height_tc; }
    float rangefinder_time_constant() const { return MAX(_rng_tc, 0.5f); }
    float rangefinder_limit() const { return MAX(_rng_max, 0.0f); }

    /* see AP_Navigation.h for the definitions and units of these
     * functions */
    int32_t nav_roll_cd(void) const override;
    float lateral_acceleration(void) const override;
    int32_t nav_bearing_cd(void) const override;
    int32_t bearing_error_cd(void) const override;
    int32_t target_bearing_cd(void) const override;
    float crosstrack_error(void) const override;
    float crosstrack_error_integrator(void) const override;
    float turn_distance(float wp_radius) const override;
    float turn_distance(float wp_radius, float turn_angle) const override;
    float loiter_radius(const float radius) const override;
    void update_waypoint(const class Location &prev_WP, const class Location &next_WP, float dist_min = 0.0f) override;
    void update_loiter(const class Location &center_WP, float radius, int8_t loiter_direction) override;
    void update_heading_hold(int32_t navigation_heading_cd) override;
    void update_level_flight(void) override;
    bool reached_loiter_target(void) override;
    void set_data_is_stale(void) override;
    bool data_is_stale(void) const override;
    void set_reverse(bool reverse) override;

    static const struct AP_Param::GroupInfo var_info[];

private:
    AP_AHRS &_ahrs;
    AP_L1_Control &_L1;

    AP_Int8 _options;
    AP_Float _period;
    AP_Float _damping;
    AP_Float _roll_tc;
    AP_Float _bank_use;
    AP_Float _xtrack_i;
    AP_Float _height_acc;
    AP_Float _height_smooth;
    AP_Float _height_margin;
    AP_Float _rng_tc;
    AP_Float _rng_max;
    AP_Float _height_tc;
    AP_Float _height_lead;
    AP_Float _bank_rate;

    bool _allowed;
    bool _reverse;
    bool _active;               // the last update was done here, not by L1
    bool _stale = true;
    float _roll_limit_deg = 30;
    float _roll_rate = 60;

    // state of the aircraft, north and east
    struct {
        Location loc;
        Vector2f ground;        // velocity over the ground
        Vector2f wind;
        Vector2f air;           // velocity through the air
        float ground_speed;
        float airspeed;
        float turn_accel;       // sideways, from the bank angle now
    } _now;

    // outputs
    float _lat_accel;           // m/s/s, right positive
    float _course_dem;          // rad
    float _course_error;        // rad
    float _track_error;         // m, in the sense of L1's crosstrack_error()
    int32_t _target_bearing_cd;

    // the leg being flown
    Vector2f _leg;              // direction
    float _leg_length;          // m, of the whole leg
    Location _leg_end;

    // turn rate that this aircraft gets from its bank, against that of a
    // coordinated level turn. Learned in turns
    float _turn_gain = 1.0f;
    uint32_t _turn_gain_ms;
    void learn_turn_gain(float roll);

    float _accel_i;             // m/s/s, takes out a roll trim error
    uint32_t _last_waypoint_ms;

    struct {
        Location center;
        float radius;
        int8_t direction;
        bool reached;
        uint32_t last_ms;
    } _loiter;

    bool usable();
    float turn_accel_limit() const;

    // demanded bank, limited in rate
    float bank_rate() const { return constrain_float(_bank_rate, 10.0f, 90.0f); }
    void set_lat_accel(float accel);
    float _bank_dem;
    uint32_t _bank_ms;

    // bank that leaves a margin above the stall at the present airspeed
    float _speed_bank_deg = 65;
    float ground_speed_along(const Vector2f &direction) const;
    float follow(const Vector2f &tangent, float error, float curvature, float to_start);
};

#endif  // AP_PATHCONTROL_ENABLED
