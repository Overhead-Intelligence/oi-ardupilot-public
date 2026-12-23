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

#include "AP_PathControl.h"

#if AP_PATHCONTROL_ENABLED

const AP_Param::GroupInfo AP_PathControl::var_info[] = {
    // @Param: OPTIONS
    // @DisplayName: Path following options
    // @Description: Which parts of path following are used. Lateral path control: lines and circles are followed by this controller in place of L1, except in takeoff, landing and VTOL flight. Turn early: the turn onto the next leg starts where a turn at PATH_BANK_USE ends on that leg, in place of at WP_RADIUS, unless the waypoint sets its own acceptance radius. A 90 degree turn then passes inside the waypoint by about 0.4 times the turn radius. Needs lateral path control. Terrain height path: when terrain following with TECS, the height is planned over the terrain ahead, as far as TERRAIN_LOOKAHD. Rangefinder terrain correction: the height of the terrain in the terrain database is corrected with the rangefinder while it's in range. Needs terrain height path.
    // @Bitmask: 0:Lateral path control,1:Turn early,2:Terrain height path,3:Rangefinder terrain correction
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 1, AP_PathControl, _options, 0),

    // @Param: PERIOD
    // @DisplayName: Path control period
    // @Description: Period of the loop that holds the aircraft on a line. Smaller holds it more tightly in gusts and works the roll more. Needs to be at least about 15 times PATH_ROLL_TC.
    // @Range: 8 40
    // @Units: s
    // @User: Standard
    AP_GROUPINFO("PERIOD", 2, AP_PathControl, _period, 12.0f),

    // @Param: DAMPING
    // @DisplayName: Path control damping
    // @Description: Damping ratio of the loop that holds the aircraft on a line.
    // @Range: 0.6 1.2
    // @User: Advanced
    AP_GROUPINFO("DAMPING", 3, AP_PathControl, _damping, 0.85f),

    // @Param: ROLL_TC
    // @DisplayName: Roll time constant
    // @Description: How long the aircraft takes to follow a change of demanded roll. Position and course are predicted this far ahead.
    // @Range: 0.1 2
    // @Units: s
    // @User: Standard
    AP_GROUPINFO("ROLL_TC", 4, AP_PathControl, _roll_tc, 0.6f),

    // @Param: BANK_USE
    // @DisplayName: Bank used for planned turns
    // @Description: How much of the turn rate at the roll limit is used for the turn onto a line, though never more than a 45 degree bank gives. The rest is kept for gusts. Smaller makes wider turns that start earlier.
    // @Range: 0.5 1
    // @User: Advanced
    AP_GROUPINFO("BANK_USE", 5, AP_PathControl, _bank_use, 0.85f),

    // @Param: XTRACK_I
    // @DisplayName: Path control integrator
    // @Description: How quickly a steady distance from the line, as from a roll trim error, is taken out. 0 disables it.
    // @Range: 0 0.1
    // @User: Advanced
    AP_GROUPINFO("XTRACK_I", 6, AP_PathControl, _xtrack_i, 0.03f),

    // @Param: HGT_ACC
    // @DisplayName: Height path vertical acceleration
    // @Description: Vertical acceleration with which the height path over terrain rounds crests and valleys.
    // @Range: 0.3 3
    // @Units: m/s/s
    // @User: Advanced
    AP_GROUPINFO("HGT_ACC", 7, AP_PathControl, _height_acc, 2.0f),

    // @Param: HGT_SMTH
    // @DisplayName: Height path smoothing distance
    // @Description: Bumps in the terrain shorter than about this distance are averaged out of the height path, by no more than PATH_HGT_MRGN downwards.
    // @Range: 0 1000
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("HGT_SMTH", 8, AP_PathControl, _height_smooth, 100.0f),

    // @Param: HGT_MRGN
    // @DisplayName: Height path smoothing margin
    // @Description: The furthest that smoothing may put the height path below the commanded height above terrain.
    // @Range: 0 20
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("HGT_MRGN", 9, AP_PathControl, _height_margin, 0.0f),

    // @Param: RNG_TC
    // @DisplayName: Rangefinder correction time constant
    // @Description: How quickly the terrain height follows the rangefinder. When the ground is nearer than the terrain data says, it follows three times as fast. Smaller follows the ground more closely, and trees and buildings too.
    // @Range: 1 60
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("RNG_TC", 10, AP_PathControl, _rng_tc, 6.0f),

    // @Param: RNG_MAX
    // @DisplayName: Rangefinder correction limit
    // @Description: The most that the rangefinder may raise the height above what the terrain database gives. It may lower it by half as much.
    // @Range: 0 50
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("RNG_MAX", 11, AP_PathControl, _rng_max, 20.0f),

    // @Param: HGT_TC
    // @DisplayName: Height path time constant
    // @Description: How quickly TECS closes a height error when it follows the height path, in place of TECS_TIME_CONST if that's longer.
    // @Range: 2 10
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("HGT_TC", 12, AP_PathControl, _height_tc, 2.5f),

    // @Param: HGT_LEAD
    // @DisplayName: Height path lead
    // @Description: How long the aircraft takes to change its climb rate. The climb rate of the height path is taken this far ahead.
    // @Range: 0 3
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("HGT_LEAD", 13, AP_PathControl, _height_lead, 1.0f),

    // @Param: BANK_RATE
    // @DisplayName: Bank rate
    // @Description: How fast the demanded bank may change, so that it doesn't jump at a waypoint. Turns are started early enough to allow for it.
    // @Range: 15 90
    // @Units: deg/s
    // @User: Advanced
    AP_GROUPINFO("BANK_RATE", 14, AP_PathControl, _bank_rate, 30.0f),

    AP_GROUPEND
};

AP_HeightPath::Limits AP_PathControl::height_limits(float ground_speed, float climb_rate, float sink_rate) const
{
    const float smoothing = MAX(_height_smooth, 0.0f);
    return {
        ground_speed,
        climb_rate,
        sink_rate,
        _height_acc,
        smoothing,
        MAX(_height_margin, 0.0f),
        smoothing,
        0.0f
    };
}

/*
  read the state of the aircraft. False if L1 has to do it
 */
bool AP_PathControl::usable()
{
    if (!_allowed || _reverse || !option_is_set(Option::LATERAL)) {
        return false;
    }
    if (!_ahrs.get_location(_now.loc)) {
        return false;
    }
    _now.ground = _ahrs.groundspeed_vector();
    _now.wind = _ahrs.wind_estimate().xy();
    _now.air = _now.ground - _now.wind;
    _now.ground_speed = _now.ground.length();
    _now.airspeed = _now.air.length();
    // not flying forwards through the air
    if (_now.airspeed < 5.0f ||
        fabsf(wrap_PI(_now.air.angle() - _ahrs.get_yaw_rad())) > M_PI_2) {
        return false;
    }
    const float roll = constrain_float(_ahrs.get_roll_rad(), -radians(60), radians(60));
    learn_turn_gain(roll);
    _now.turn_accel = _turn_gain * GRAVITY_MSS * tanf(roll);
    return true;
}

/*
  aircraft turn a little slower than their bank angle says, as they slip or
  sink in turns: 8% is typical, and some do by a quarter
 */
void AP_PathControl::learn_turn_gain(float roll)
{
    const uint32_t now_ms = AP_HAL::millis();
    const float dt = MIN((now_ms - _turn_gain_ms) * 0.001f, 0.2f);
    _turn_gain_ms = now_ms;
    if (fabsf(roll) < radians(12)) {
        return;
    }
    const float ratio = _ahrs.get_yaw_rate_earth() * _now.airspeed / (GRAVITY_MSS * tanf(roll));
    // rolling in or out, or a gust, says nothing about it
    if (ratio < 0.4f || ratio > 1.4f) {
        return;
    }
    const float time_constant = 5.0f;
    _turn_gain = constrain_float(_turn_gain + (ratio - _turn_gain) * dt / time_constant, 0.7f, 1.1f);
}

/*
  the load that the wing can carry with the airspeed 15% above that of a
  stall at that load. Always leave enough bank to turn
 */
void AP_PathControl::set_stall_margin(float airspeed, float stall_speed)
{
    float bank = 65.0f;
    if (is_positive(stall_speed)) {
        const float load = sq(airspeed / (1.15f * stall_speed));
        bank = load > 1.0f ? degrees(acosf(1.0f / load)) : 0.0f;
    }
    _speed_bank_deg = constrain_float(bank, 15.0f, 65.0f);
}

/*
  change the demanded bank no faster than PATH_BANK_RATE. A jump from one bank
  to the other loads the wing while the aircraft is slow to follow
 */
void AP_PathControl::set_lat_accel(float accel)
{
    const uint32_t now_ms = AP_HAL::millis();
    float dt = (now_ms - _bank_ms) * 0.001f;
    _bank_ms = now_ms;
    if (dt > 0.5f) {
        // taking over: carry on from the bank there is
        _bank_dem = _ahrs.get_roll_rad();
        dt = 0.1f;
    }
    const float limit = radians(_speed_bank_deg);
    const float change = radians(bank_rate()) * dt;
    const float bank = constrain_float(atanf(accel / GRAVITY_MSS), -limit, limit);
    _bank_dem += constrain_float(bank - _bank_dem, -change, change);
    _lat_accel = GRAVITY_MSS * tanf(_bank_dem);
}

// sideways acceleration used for planned turns
float AP_PathControl::turn_accel_limit() const
{
    // some aircraft may bank much further than is any use for this: height and
    // speed suffer, and rolling in takes longer than the tighter turn saves
    const float full = GRAVITY_MSS * tanf(radians(constrain_float(MIN(_roll_limit_deg, _speed_bank_deg), 5.0f, 65.0f)));
    return _turn_gain * MIN(full * constrain_float(_bank_use, 0.3f, 1.0f), GRAVITY_MSS * tanf(radians(45)));
}

// ground speed that this airspeed gives on a course
float AP_PathControl::ground_speed_along(const Vector2f &direction) const
{
    const float across = _now.wind % direction;
    const float speed = _now.wind * direction + safe_sqrt(sq(_now.airspeed) - sq(across));
    return MAX(speed, 0.3f * _now.airspeed);
}

/*
  sideways acceleration that follows a path.
  tangent: direction of the path at the nearest point
  error: distance from the path, right positive
  curvature: of the path, 1/m, right positive
  to_start: distance along the path to where it starts, negative if past it
 */
float AP_PathControl::follow(const Vector2f &tangent, float error, float curvature, float to_start)
{
    const Vector2f right { -tangent.y, tangent.x };
    const float path_course = tangent.angle();
    const float speed = MAX(_now.ground_speed, 0.3f * _now.airspeed);
    // sideways to the airspeed isn't quite sideways to the ground speed
    const float cos_drift = MAX((_now.air * _now.ground) / MAX(_now.airspeed * _now.ground_speed, 0.1f), 0.3f);

    // predict over the time that a roll takes
    const float lag = constrain_float(_roll_tc, 0.0f, 2.0f);
    const float along = _now.ground * tangent;
    const float path_turn_rate = curvature * along;
    const float across_accel = _now.turn_accel * (along / speed) - path_turn_rate * along;
    const float e = error + (_now.ground * right) * lag + 0.5f * across_accel * sq(lag);
    const float course = wrap_PI((_now.ground_speed > 1.0f ? _now.ground : _now.air).angle() - path_course) +
                         (_now.turn_accel / speed - path_turn_rate) * lag;

    // the circle: with the speed it will have on the path, if that's more
    // than now, and what the curve of the path itself leaves
    const float path_speed = MAX(speed, ground_speed_along(tangent));
    const float accel_limit = turn_accel_limit();
    const float accel = MAX(accel_limit - 0.8f * fabsf(curvature) * sq(path_speed), 0.25f * accel_limit);
    const float R = sq(path_speed) / accel;

    // the loop near the path: course error decays at rate K, and the wanted
    // course is slope times the distance
    const float omega = M_2PI / MAX(_period, 2.0f);
    const float K = 2.0f * constrain_float(_damping, 0.3f, 2.0f) * omega;
    const float slope = sq(omega) / (K * MAX(speed, 0.5f * _now.airspeed));

    // angle between the path and the wanted course, and its change with distance
    const float distance = fabsf(e);
    const float right_angle = M_PI_2;
    const float join = 1.0f / (slope * R);      // angle at which the line and the circle have the same slope
    float angle, angle_slope = 0.0f;
    const float join_distance = join / slope;
    if (join > 0.8f * right_angle || distance < join_distance) {
        angle = slope * distance;
        if (angle < right_angle) {
            angle_slope = slope;
        } else {
            angle = right_angle;
        }
    } else {
        const float offset = join_distance - R * (1.0f - cosf(join));
        const float c = 1.0f - (distance - offset) / R;
        if (c > 0.0f) {
            angle = acosf(MIN(c, 1.0f));
            angle_slope = 1.0f / (R * MAX(sinf(angle), 0.05f));
        } else {
            angle = right_angle;
        }
    }
    if (is_positive(to_start)) {
        // before the start, don't cut in ahead of it: at most straight for it
        const float to_it = atan2f(distance, to_start);
        if (to_it < angle) {
            angle = to_it;
            angle_slope = 0.0f;
        }
    }
    const float wanted = e > 0 ? -angle : angle;
    _course_dem = wrap_PI(path_course + wanted);

    // the heading that gives this course in this wind. The heading is predicted
    // too, so on a circle the course has to be the one wanted by then
    const float course_then = _course_dem + path_turn_rate * lag;
    const Vector2f course_vector { cosf(course_then), sinf(course_then) };
    const float wind_across = _now.wind % course_vector;
    const float wind_along = _now.wind * course_vector;
    const float wind_speed = _now.wind.length();
    Vector2f air_dem;
    if (fabsf(wind_across) < 0.98f * _now.airspeed && (wind_along > 0 || wind_speed < _now.airspeed)) {
        const float air_along = safe_sqrt(sq(_now.airspeed) - sq(wind_across));
        const Vector2f course_right { -course_vector.y, course_vector.x };
        air_dem = course_vector * air_along + course_right * wind_across;
    } else {
        // it can't be flown: drift as little as possible to the wrong side
        air_dem = course_vector * safe_sqrt(sq(wind_speed) - sq(_now.airspeed)) - _now.wind;
    }
    const float heading = _now.air.angle() + _now.turn_accel / _now.airspeed * lag;
    const float heading_error = wrap_PI(air_dem.angle() - heading);
    _course_error = wrap_PI(_course_dem - _now.ground.angle());

    // turn rate over the ground: of the circle onto the path, while on it,
    // and of the path itself
    float rate = -angle_slope * _now.ground_speed * sinf(course);
    rate = constrain_float(rate, -accel / speed, accel / speed);
    rate *= linear_interpolate(1.0f, 0.0f, fabsf(heading_error), 0.6f, 1.0f);
    rate += path_turn_rate / MAX(1.0f - curvature * e, 0.4f) * (along > 0 ? 1.0f : 0.0f);

    return (_now.airspeed * K * constrain_float(heading_error, -1.2f, 1.2f) + speed * rate / cos_drift) / _turn_gain + _accel_i;
}

void AP_PathControl::update_waypoint(const Location &prev_WP, const Location &next_WP, float dist_min)
{
    if (!usable()) {
        _active = false;
        _loiter.last_ms = 0;
        _L1.update_waypoint(prev_WP, next_WP, dist_min);
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    float dt = (now_ms - _last_waypoint_ms) * 0.001f;
    if (!_active || dt > 1.0f) {
        _accel_i = 0.0f;
        dt = 0.0f;
    }
    _last_waypoint_ms = now_ms;
    if (!_active) {
        _leg_end = {};
    }
    _active = true;
    _stale = false;
    _loiter.last_ms = 0;

    const Vector2f to_next = _now.loc.get_distance_NE(next_WP);
    _target_bearing_cd = _now.loc.get_bearing_to(next_WP);

    Vector2f leg = prev_WP.get_distance_NE(next_WP);
    const float leg_length = leg.length();
    // the start moves along with the aircraft when there is no line to follow
    _leg_length = next_WP.same_loc_as(_leg_end) ? MAX(_leg_length, leg_length) : leg_length;
    _leg_end = next_WP;
    float along = 0.0f;         // distance flown along the leg
    float error = 0.0f;
    if (leg_length > 1.0f) {
        leg /= leg_length;
        const Vector2f from_prev = prev_WP.get_distance_NE(_now.loc);
        along = from_prev * leg;
        error = leg % from_prev;
    }
    _track_error = -error;

    if (leg_length <= 1.0f || along > leg_length + 3.0f * _now.ground_speed) {
        // no line to follow, or well past the waypoint: straight for it
        leg = to_next.length() > 1.0f ? to_next.normalized() : _now.air / _now.airspeed;
        along = error = 0.0f;
    }
    _leg = leg;

    set_lat_accel(follow(leg, error, 0.0f, -along));

    // take out what a roll trim error leaves, on the line and flying straight
    if (_xtrack_i <= 0) {
        _accel_i = 0.0f;
    } else if (fabsf(error) < 10.0f && fabsf(_course_error) < radians(10) && fabsf(_now.turn_accel) < 1.5f) {
        const float limit = 0.1f * GRAVITY_MSS;
        _accel_i = constrain_float(_accel_i - error * _xtrack_i * sq(M_2PI / MAX(_period, 2.0f)) * MIN(dt, 0.2f), -limit, limit);
    }
}

void AP_PathControl::update_loiter(const Location &center_WP, float radius, int8_t loiter_direction)
{
    if (!usable()) {
        _active = false;
        _loiter.last_ms = 0;
        _L1.update_loiter(center_WP, radius, loiter_direction);
        return;
    }
    if (!_active) {
        _accel_i = 0.0f;
    }
    _active = true;
    _stale = false;
    const uint32_t now_ms = AP_HAL::millis();
    const float direction = loiter_direction < 0 ? -1.0f : 1.0f;
    const float R = MAX(_L1.loiter_radius(fabsf(radius)), 1.0f);

    _target_bearing_cd = _now.loc.get_bearing_to(center_WP);
    const Vector2f from_center = center_WP.get_distance_NE(_now.loc);
    const float distance = from_center.length();
    // over the centre any direction out will do
    const Vector2f out = distance > 1.0f ? from_center / distance : -_now.air / _now.airspeed;
    const Vector2f tangent { -out.y * direction, out.x * direction };
    _track_error = distance - R;
    _leg = tangent;
    _leg_length = 0.0f;
    _leg_end = {};

    set_lat_accel(follow(tangent, -direction * _track_error, direction / R, 0.0f));

    // on the circle once the turn onto it is well under way. Keep that when
    // a gust pushes it off
    const bool same = _loiter.last_ms != 0 &&
                      now_ms - _loiter.last_ms < 500 &&
                      _loiter.direction == loiter_direction &&
                      is_equal(_loiter.radius, radius) &&
                      center_WP.same_loc_as(_loiter.center);
    const bool on_it = !is_positive(_track_error) ||
                       fabsf(wrap_PI(_course_dem - tangent.angle())) < radians(60);
    _loiter.reached = on_it || (same && _loiter.reached);
    _loiter.center = center_WP;
    _loiter.radius = radius;
    _loiter.direction = loiter_direction;
    _loiter.last_ms = MAX(now_ms, 1U);
}

void AP_PathControl::update_heading_hold(int32_t navigation_heading_cd)
{
    _active = false;
    _L1.update_heading_hold(navigation_heading_cd);
}

void AP_PathControl::update_level_flight(void)
{
    _active = false;
    _L1.update_level_flight();
}

/*
  distance before a waypoint at which to start the turn onto the next leg
 */
float AP_PathControl::turn_distance(float wp_radius, float turn_angle) const
{
    if (!_active || !option_is_set(Option::TURN_EARLY)) {
        if (_active) {
            // as L1 does, less its limit from the L1 distance
            return wp_radius * sq(_ahrs.get_EAS2TAS()) * MIN(fabsf(turn_angle), 90.0f) / 90.0f;
        }
        return _L1.turn_distance(wp_radius, turn_angle);
    }
    Vector2f next_leg = _leg;
    next_leg.rotate(radians(turn_angle));
    const float speed = MAX(_now.ground_speed, ground_speed_along(next_leg));
    // a sharper turn can't end on the line without starting very far out
    const float angle = MIN(fabsf(turn_angle), 120.0f);
    const float bank = degrees(atanf(turn_accel_limit() / (_turn_gain * GRAVITY_MSS)));
    const float roll_in = _roll_tc + 0.1f + 0.5f * bank / MIN(_roll_rate, bank_rate());
    const float distance = sq(speed) / turn_accel_limit() * tanf(radians(0.5f * angle)) +
                           _now.ground_speed * roll_in * MIN(angle / 30.0f, 1.0f);
    // turning back along the same line, an early start only takes away from
    // the start of the next leg
    const float fade = constrain_float((180.0f - fabsf(turn_angle)) / 60.0f, 0.0f, 1.0f);
    // fly at least a part of each leg
    return MAX(MIN(distance * fade, 0.75f * _leg_length), MIN(wp_radius, 0.75f * _leg_length));
}

float AP_PathControl::turn_distance(float wp_radius) const
{
    return turn_distance(wp_radius, 90.0f);
}

int32_t AP_PathControl::nav_roll_cd(void) const
{
    if (!_active) {
        return _L1.nav_roll_cd();
    }
    // as in AP_L1_Control::nav_roll_cd()
    const float pitch = constrain_float(_ahrs.get_pitch_rad(), -radians(60), radians(60));
    return constrain_float(rad_to_cd(atanf(_lat_accel / (GRAVITY_MSS * cosf(pitch)))), -_speed_bank_deg * 100.0f, _speed_bank_deg * 100.0f);
}

float AP_PathControl::lateral_acceleration(void) const
{
    return _active ? _lat_accel : _L1.lateral_acceleration();
}

int32_t AP_PathControl::nav_bearing_cd(void) const
{
    return _active ? wrap_180_cd(rad_to_cd(_course_dem)) : _L1.nav_bearing_cd();
}

int32_t AP_PathControl::bearing_error_cd(void) const
{
    return _active ? rad_to_cd(_course_error) : _L1.bearing_error_cd();
}

int32_t AP_PathControl::target_bearing_cd(void) const
{
    return _active ? wrap_180_cd(_target_bearing_cd) : _L1.target_bearing_cd();
}

float AP_PathControl::crosstrack_error(void) const
{
    return _active ? _track_error : _L1.crosstrack_error();
}

float AP_PathControl::crosstrack_error_integrator(void) const
{
    return _active ? _accel_i : _L1.crosstrack_error_integrator();
}

float AP_PathControl::loiter_radius(const float radius) const
{
    return _L1.loiter_radius(radius);
}

bool AP_PathControl::reached_loiter_target(void)
{
    return _active ? (_loiter.last_ms != 0 && _loiter.reached) : _L1.reached_loiter_target();
}

void AP_PathControl::set_data_is_stale(void)
{
    _stale = true;
    _L1.set_data_is_stale();
}

bool AP_PathControl::data_is_stale(void) const
{
    return _active ? _stale : _L1.data_is_stale();
}

void AP_PathControl::set_reverse(bool reverse)
{
    _reverse = reverse;
    _L1.set_reverse(reverse);
}

#endif  // AP_PATHCONTROL_ENABLED
