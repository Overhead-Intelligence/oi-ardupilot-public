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
  Speed and height control for cruise flight, as an alternative to TECS.

  - Pitch flies the height path. Speed has no part in it until it nears the
    edge of the allowed range, where it limits the climb or descent.
  - Throttle flies the energy of the path, slowly: the climb that is planned,
    the drag of the turn and a small correction. It does not chase gusts.
  - Airspeed is used slowly, blended with the accelerometers, for the
    throttle; and faster, only below a threshold, to protect against a stall.
  - The angle of the wing shows the airspeed roughly. It stands in for the
    sensor while that is out, and shows when it reads too much or too little,
    as when it's blocked.
 */
#pragma once

#include "AP_EnergyControl_config.h"

#if AP_ENERGYCONTROL_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_FixedWing.h>
#include <AP_TECS/AP_TECS.h>
#include "AP_HeightPath.h"

class AP_EnergyControl {
public:
    AP_EnergyControl(AP_AHRS &ahrs, const AP_FixedWing &parms, AP_TECS &tecs, uint32_t log_bitmask)
        : _ahrs(ahrs)
        , aparm(parms)
        , _tecs(tecs)
        , _log_bitmask(log_bitmask)
    {
        AP_Param::setup_object_defaults(this, var_info);
    }

    CLASS_NO_COPY(AP_EnergyControl);

    bool enabled() const { return _enable > 0; }

    // a height path that knows where it is going, in place of the height demand
    // for the next update only. climb_needed is the climb rate that clears the
    // ground ahead: above TECS_CLMB_MAX, the engine may give all it has
    void set_path(const AP_HeightPath::Point &path, float climb_needed) { _path = path; _climb_needed = climb_needed; _have_path = true; }

    // limits to plan such a path with. ground_speed is the highest expected along it
    AP_HeightPath::Limits path_limits(float ground_speed) const;

    // run the controller at 50 Hz, after AP_TECS::update_50hz(). hgt_dem in m
    // above home, EAS_dem in m/s, load_factor from the demanded bank,
    // throttle_now the throttle being flown, 0 to 1, pitch_trim in radians what
    // the vehicle adds to the pitch demand
    void update(float hgt_dem, float EAS_dem, float load_factor, float throttle_now, float pitch_trim);

    // outputs: throttle 0 to 1, pitch in radians
    float get_throttle_demand() const { return _throttle_dem; }
    float get_pitch_demand_rad() const { return _pitch_dem; }

    // 0, or the pitch demand when it has to go below the usual limit: an
    // aircraft that falls steeply stays stalled with the nose held up there
    float get_pitch_below_limit_rad() const { return _pitch_below_limit; }

    // start again from the present state on the next update. keep_trim takes
    // the present throttle as the one that holds the present speed and climb
    void reset(bool keep_trim) { _need_reset = true; _keep_trim = keep_trim; }

    // home has moved up by this much, so all heights above it are less
    void offset_altitude(float alt_offset);

    // airspeed is measured, or has been for long enough to do without
    bool speed_known() const { return _tecs.use_airspeed() || _wing.learned_s >= wing_learn_min_s; }

    // the ground ahead needs more climb than is normally used
    bool full_climb() const { return _have_path && _climb_needed > _tecs.get_max_climbrate(); }

    static const struct AP_Param::GroupInfo var_info[];

    enum class Status : uint8_t {
        PLANNED_PATH = 1U << 0,     // following a planned path
        AIRSPEED     = 1U << 1,     // airspeed is measured, and believed
        FULL_CLIMB   = 1U << 2,     // the ground ahead needs more climb than TECS_CLMB_MAX
        WING_LIMIT   = 1U << 3,     // the nose is held down so that the wing doesn't stall
        PITCH_UNSURE = 1U << 4,     // the navigation filter has only the airspeed to go by
        PITCH_SWINGS = 1U << 5,     // the pitch swings, so it's driven less
        WING_STALLED = 1U << 6,     // the wing lifts far less than its angle should, so the nose goes down
    };

private:
    AP_AHRS &_ahrs;
    const AP_FixedWing &aparm;
    AP_TECS &_tecs;
    const uint32_t _log_bitmask;

    AP_Int8  _enable;
    AP_Float _hgt_tc;
    AP_Float _hgt_damp;
    AP_Float _hgt_i;
    AP_Float _thr_tc;
    AP_Float _thr_i;
    AP_Float _thr_climb;
    AP_Float _spd_filt;
    AP_Float _spd_load;
    AP_Float _spd_tc;
    AP_Float _path_acc;
    AP_Float _path_smooth;
    AP_Float _path_margin;
    AP_Float _path_band;
    AP_Float _thr_learn;

    bool pitch_is_sure() const;
    void update_climb_rate(float dt, bool restart);
    void update_speed(float dt, bool restart);
    bool sensor_blocked(float sensor, float raw, float dt, bool restart, bool back);
    void update_wing_speed(float load, float sensor, float dt, bool restart);
    void update_reference(float hgt_dem, float dt, bool restart);
    void update_limits(float EAS_dem, float load_factor, float throttle_now, float dt, bool restart);
    float gain_in_swing(float dt, bool restart);
    float nose_limit(float lo, float hi, float dt);
    void update_pitch(float dt, bool restart);
    void update_throttle(float throttle_now, float dt, bool restart);

    struct SpeedFilter {
        float speed;    // m/s true
        float bias;     // m/s/s
        void update(float meas, float vdot, float omega, float dt) {
            const float err = meas - speed;
            bias += err * sq(omega) * dt;
            speed += (vdot + bias + 1.4142f * omega * err) * dt;
        }
    };

    uint64_t _last_us;
    bool _need_reset = true;
    bool _keep_trim;
    bool _have_speed;       // airspeed is measured, and believed
    bool _pitch_sure;       // the navigation filter has more than the airspeed to go by
    Vector3f _wind;         // average over 30 s, as long as the airspeed sensor is trusted
    float _wind_s;          // how long that has been learned, up to 30 s
    uint8_t _log_count;
    bool _have_path;
    AP_HeightPath::Point _path;
    float _climb_needed;    // m/s, to clear the ground ahead

    // measurements
    float _height, _climb, _vdot, _load;
    // for the climb rate while the navigation filter gives no velocity
    struct {
        bool running;
        float height;       // m
        float bias;         // m/s/s
        float quick_s;      // for how long it still follows the barometer quickly, s
    } _climb_filter;
    SpeedFilter _slow, _mid, _fast;

    // airspeed from the angle of the wing, for when the sensor is out
    static constexpr float wing_learn_min_s = 60;
    // angle that lifts the weight at cruise speed, 12 deg. If it's not quite
    // that, a change of speed looks a little larger or smaller than it is
    static constexpr float wing_lift_angle = 0.2094f;
    static constexpr float wing_min_cos_roll = 0.3f;
    struct {
        float angle;        // pitch less climb angle, rad
        float load;         // lift, g
        float zero;         // angle at which the wing makes no lift, as learned
        float lift;         // average lift while it was learned: 1 in level flight at cruise speed
        float learned_s;    // from this much flight, s
        SpeedFilter tas;
        float average;      // of tas
        float same;         // speed at which the wing takes the angle it was learned at, averaged
        float excess;       // what the airspeed sensor reads above tas, averaged
        float apart_s;      // for how long that has been too little, s
    } _wing;
    bool wing_angle_shows() const;
    float wing_speed(float angle, float load) const;
    float speed_missing(float missing, float wing_speed) const;

    // an airspeed sensor that reads wrong, as when it's blocked
    struct {
        bool active;        // it's taken for blocked, and not used
        int8_t side;        // 1 if it may read too little, -1 if too much, 0 if neither
        float speed;        // true airspeed by the accelerometers since then, or 0
        float unseen;       // how much more, or less, that is than the sensor reads, m/s
        float least;        // the lowest that has been
        float much_s;       // for how long the signs of it have been strong, s
        float good_s;       // how long it has read right again, or a third of the time without another sign, s
    } _blocked;
    float _reading;         // what the sensor reads, averaged over a second
    float _ground_more;     // how much more the speed over the ground less _wind is, averaged, m/s
    float _cruise;          // AIRSPEED_CRUISE when learning began, which TRIM_THROTTLE and wing_lift_angle are for

    // the path being flown
    float _hgt_dem_last, _dem_rate;
    float _ref_height, _ref_climb, _ref_accel;
    float _energy_height, _energy_rate;

    // speeds (true) and climb limits
    float _TAS_dem, _TAS_low, _TAS_high;
    float _TAS_level_low;           // _TAS_low without the load of a turn
    float _TAS_dem_rate;            // m/s/s
    float _turn_speed;              // added to the demanded speed in a turn, m/s
    float _energy_climb;            // measured rate of energy gain, m/s of climb
    float _climb_max, _climb_min;   // what can be flown now
    float _sustain_max, _sustain_min; // what can be held at the demanded speed

    float _pitch_I, _pitch_dem, _climb_dem;
    float _pitch_trim;              // added to _pitch_dem by the vehicle, rad
    float _pitch_below_limit;       // _pitch_dem while that's below the lower limit, rad
    float _swing_above, _swing_below; // how far the pitch lately went above and below _pitch_dem, rad
    float _swing_s;                 // for how long that has been much, s
    static constexpr float swing_lasts_s = 60; // after that it isn't an upset but the pitch loop
    bool _wing_limit;               // no higher nose, as the wing would stall
    float _sinking;                 // how fast the air sinks, by the angle that the lift doesn't explain, m/s
    float _most_lift_s;             // time until that is believed again, as the wing had nearly its most lift, s
    struct {
        float sign_s;               // how long that angle has been so large that the wing may have stalled, s
        float sign_sum;             // by how much, added up over that time, rad s
        bool now;                   // it lasted, so the wing has stalled
    } _stall;
    float _stalled_s;               // positive while the wing counts as stalled and for 5 s after, s
    float _throttle_I, _throttle_dem, _throttle_lpf;
    // when nothing is urgent throttle is smoothed over this time, else errors
    // are taken out within no more than this
    static constexpr float throttle_smooth_s = 2;
    static constexpr float throttle_quick_tc = 9;
    float _throttle_calm;           // before the protection against flying too slow or too fast
    float _level_speed, _level_s;   // demanded speed that _throttle_I is for, and how long it has been learned, s
    float _throttle_I_known;        // _throttle_I while the airspeed was measured, averaged
    float _throttle_trim;           // TRIM_THROTTLE that both add to: the last one with a measured airspeed, 0 to 1
    float _known_s;                 // over this much flight, s
    float _energy_lost;             // climb that is missing for the throttle, as in air that sinks, m/s
    float _effect = 1.0f;           // throttle that a climb really takes, relative to ENRG_THR_CLMB

    // nothing shows the airspeed: the sensor is out, and the angle of the wing
    // and the accelerometers show it only if the pitch is right
    bool blind() const { return !_have_speed && !_pitch_sure; }

    // demanded speed without what is added in a turn
    float level_TAS_dem() const { return _TAS_dem - _turn_speed * _ahrs.get_EAS2TAS(); }

    float climb_per_throttle() const;
    void write_log(uint64_t now) const;
};

#endif  // AP_ENERGYCONTROL_ENABLED
