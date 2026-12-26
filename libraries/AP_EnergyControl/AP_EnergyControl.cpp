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

#include "AP_EnergyControl.h"

#if AP_ENERGYCONTROL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

// C++11 needs this where the value is taken by reference, as in MIN()
constexpr float AP_EnergyControl::throttle_quick_tc;
constexpr float AP_EnergyControl::wing_lift_angle;

const AP_Param::GroupInfo AP_EnergyControl::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Energy controller enable
    // @Description: When enabled this controller flies pitch and throttle in place of TECS in cruise flight. TECS still flies takeoff, landing, inverted flight and VTOL transitions. With STALL_PREVENTION, turns are flown faster than the demanded airspeed by as much as they raise the lowest airspeed: about 14% of AIRSPEED_STALL at 40 degrees of bank. It also doesn't raise the nose so far above the flight path that the wing would stall. In the first minute it works that out from PTCH_TRIM_DEG, so that has to be right to a few degrees.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_EnergyControl, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: HGT_TC
    // @DisplayName: Height time constant
    // @Description: Time to take out a height error with pitch. Smaller holds height tighter and works the elevator harder.
    // @Range: 2 10
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("HGT_TC", 2, AP_EnergyControl, _hgt_tc, 6.0f),

    // @Param: HGT_DAMP
    // @DisplayName: Climb rate damping
    // @Description: Gain from climb rate error to pitch. More holds height better in rough air. When it's too high the aircraft pitches up and down: a light one, whose flight path follows the nose at once, about once a second, and any aircraft whose pitch gains make it slow to follow.
    // @Range: 0 2
    // @User: Advanced
    AP_GROUPINFO("HGT_DAMP", 3, AP_EnergyControl, _hgt_damp, 0.5f),

    // @Param: HGT_I
    // @DisplayName: Climb rate integrator
    // @Description: Rate at which pitch trims out a steady climb rate error, such as from an updraft or a change of weight.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("HGT_I", 4, AP_EnergyControl, _hgt_i, 0.1f),

    // @Param: THR_TC
    // @DisplayName: Throttle energy time constant
    // @Description: Time to take out an error in total energy with throttle on a straight line. Larger gives a steadier throttle and lets airspeed wander further in rough air. In a turn, when it's flying too slowly and without a measured airspeed no more than 9 seconds is used, and half of that until a new demanded speed is reached.
    // @Range: 5 40
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("THR_TC", 5, AP_EnergyControl, _thr_tc, 20.0f),

    // @Param: THR_I
    // @DisplayName: Level throttle learning time
    // @Description: Time over which the throttle that holds level flight is learned. After a change of the demanded speed it is learned within seconds.
    // @Range: 10 120
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("THR_I", 6, AP_EnergyControl, _thr_i, 20.0f),

    // @Param: THR_CLMB
    // @DisplayName: Climb rate per full throttle
    // @Description: Change in climb rate at constant speed for 100% change in throttle, near cruise. 0 uses TECS_CLMB_MAX plus TECS_SINK_MIN, which is usually too small.
    // @Range: 0 30
    // @Units: m/s
    // @User: Advanced
    AP_GROUPINFO("THR_CLMB", 7, AP_EnergyControl, _thr_climb, 0.0f),

    // @Param: SPD_FILT
    // @DisplayName: Speed filter frequency
    // @Description: The throttle follows the airspeed sensor below this frequency and the accelerometers above it.
    // @Range: 0.05 2
    // @Units: rad/s
    // @User: Advanced
    AP_GROUPINFO("SPD_FILT", 8, AP_EnergyControl, _spd_filt, 0.2f),

    // @Param: SPD_LOAD
    // @DisplayName: Airspeed error with load
    // @Description: How far the airspeed sensor reads low for each extra g of lift. Added back before the airspeed is used here. 0 for no correction.
    // @Range: 0 12
    // @Units: m/s
    // @User: Advanced
    AP_GROUPINFO("SPD_LOAD", 9, AP_EnergyControl, _spd_load, 0.0f),

    // @Param: SPD_TC
    // @DisplayName: Speed limit time constant
    // @Description: How quickly climb and descent are given up, and the throttle acts, as airspeed nears its minimum or maximum. Smaller holds the path for longer and turns more sharply at the edge.
    // @Range: 1 10
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("SPD_TC", 10, AP_EnergyControl, _spd_tc, 3.0f),

    // @Param: PATH_ACC
    // @DisplayName: Path vertical acceleration
    // @Description: Vertical acceleration used to start and stop climbs and descents.
    // @Range: 0.3 3
    // @Units: m/s/s
    // @User: Advanced
    AP_GROUPINFO("PATH_ACC", 11, AP_EnergyControl, _path_acc, 1.0f),

    // @Param: PATH_SMTH
    // @DisplayName: Terrain smoothing distance
    // @Description: When terrain following, bumps in the terrain shorter than about this distance are averaged out of the height path, by no more than ENRG_PATH_MRGN downwards.
    // @Range: 0 1000
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("PATH_SMTH", 12, AP_EnergyControl, _path_smooth, 300.0f),

    // @Param: PATH_MRGN
    // @DisplayName: Terrain smoothing margin
    // @Description: When terrain following, the furthest that smoothing may put the height path below the commanded height above terrain.
    // @Range: 0 20
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("PATH_MRGN", 13, AP_EnergyControl, _path_margin, 3.0f),

    // @Param: PATH_BAND
    // @DisplayName: Throttle path band
    // @Description: When terrain following, how far the smoother path that the throttle follows may be from the height path. Airspeed makes up the difference: 4m is about 1.7m/s at 23m/s.
    // @Range: 0 15
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("PATH_BAND", 14, AP_EnergyControl, _path_band, 4.0f),

    // @Param: THR_LRN
    // @DisplayName: Throttle effect learning
    // @Description: How much climbing and descending it takes to learn what climb the throttle buys, as climb rate squared times time: at 120 a climb of 3 m/s corrects most of an error in ENRG_THR_CLMB in 13 seconds, one of 1 m/s in two minutes. What is learned stays between half and twice ENRG_THR_CLMB and is forgotten at reboot. 0 uses ENRG_THR_CLMB as it is.
    // @Range: 0 600
    // @User: Advanced
    AP_GROUPINFO("THR_LRN", 15, AP_EnergyControl, _thr_learn, 120.0f),

    AP_GROUPEND
};

// climb rate gained per unit of throttle, before what is learned in flight
float AP_EnergyControl::climb_per_throttle() const
{
    if (is_positive(_thr_climb)) {
        return _thr_climb;
    }
    return MAX(_tecs.get_max_climbrate() + _tecs.get_min_sinkrate(), 1.0f);
}

/*
  The airspeed sensor may be all that tells the navigation filter how the
  aircraft speeds up and slows down, as without GPS. Its pitch is then only as
  good as that sensor, and wrong by several degrees soon after that fails.
 */
bool AP_EnergyControl::pitch_is_sure() const
{
    // DCM has no velocity either without GPS, and no status
    Vector3f vel;
    nav_filter_status status;
    return _ahrs.get_velocity_NED(vel) &&
           (!_ahrs.get_filter_status(status) ||
            (status.flags.horiz_pos_rel && !status.flags.dead_reckoning && !status.flags.const_pos_mode));
}

/*
  The climb rate is that of the navigation filter, as in TECS. DCM without GPS
  has none. TECS then works it out from the barometer and the accelerometers and
  follows the barometer within a third of a second. So a jump of the pressure
  looks like a fall, and like a stalled wing, for which the nose would go far
  down. A real fall shows in the accelerometers too. So here they count for the
  first seconds and the barometer only corrects them slowly: when it jumps by
  10 m the climb rate is off by 4 m/s at most.

  Taking over without a climb rate it has to find that first, so then it's as
  quick as in TECS for two seconds. TECS's own is no use for that: it may begin
  with the height of long ago, and be off by hundreds of m/s.
 */
void AP_EnergyControl::update_climb_rate(float dt, bool restart)
{
    Vector3f vel;
    if (_ahrs.get_velocity_NED(vel)) {
        _climb = _tecs.get_climb_rate();
        _climb_filter = {};
        return;
    }
    if (restart) {
        _climb = 0.0f;
        _climb_filter = {};
        _climb_filter.quick_s = 2.0f;
    }
    if (!_climb_filter.running) {
        _climb_filter.running = true;
        _climb_filter.height = _height;
    }
    // the same filter as in TECS, with all three poles at omega
    const float omega = is_positive(_climb_filter.quick_s) ? 3.0f : 0.5f;
    _climb_filter.quick_s = MAX(_climb_filter.quick_s - dt, 0.0f);
    const float err = _height - _climb_filter.height;
    _climb_filter.bias += err * omega * sq(omega) * dt;
    _climb += (_climb_filter.bias - (_ahrs.get_accel_ef().z + GRAVITY_MSS) + 3.0f * sq(omega) * err) * dt;
    _climb_filter.height += (_climb + 3.0f * omega * err) * dt;
}

/*
  Three speed estimates from the same sensors. The slow one is the
  accelerometers corrected by the airspeed sensor, so gusts and errors that
  come and go in a few seconds don't reach the throttle. The other two are
  for protection: thrust can't answer a gust of a second or two, so its one
  is slower than the one that limits the climb.
 */
void AP_EnergyControl::update_speed(float dt, bool restart)
{
    // the angle of the wing shows nothing until the climb rate is known
    restart |= is_positive(_climb_filter.quick_s);
    _vdot = _tecs.get_VXdot();

    const float load = -_ahrs.get_accel().z / GRAVITY_MSS;
    _load = restart ? load : _load + (load - _load) * dt / (dt + 0.2f);

    float EAS;
    const bool have_speed = _tecs.use_airspeed() && _ahrs.airspeed_EAS(EAS);
    const bool back = !_have_speed;
    const bool start = restart || back;
    _have_speed = have_speed;
    _pitch_sure = pitch_is_sure();
    if (!have_speed) {
        // update_limits() works out what to use instead
        update_wing_speed(load, 0.0f, dt, restart);
        return;
    }
    const float raw = MAX(EAS * _ahrs.get_EAS2TAS(), 3.0f);
    // the sensor reads low when the wing lifts harder
    EAS += _spd_load * constrain_float(_load - 1.0f, -0.6f, 0.6f);
    const float sensor = MAX(EAS * _ahrs.get_EAS2TAS(), 3.0f);
    if (sensor_blocked(sensor, raw, dt, restart, back)) {
        _have_speed = false;
        update_wing_speed(load, sensor, dt, restart);
        return;
    }
    // a sensor that reads too much brings the aircraft to the stall. What it
    // reads above the speed that the wing's angle shows isn't believed, up to
    // 5 m/s, if it's more than 1 m/s and lasts longer than a gust
    const float TAS = MAX(sensor - constrain_float(speed_missing(_wing.excess - 1.0f, _wing.average), 0.0f, 5.0f), 3.0f);

    if (start) {
        _slow = { TAS, 0.0f };
        _mid = { TAS, 0.0f };
        _fast = { TAS, 0.0f };
        update_wing_speed(load, sensor, dt, restart);
        return;
    }
    _slow.update(TAS, _vdot, MAX(_spd_filt, 0.02f), dt);
    _mid.update(TAS, _vdot, 0.5f, dt);
    _fast.update(TAS, _vdot, 2.0f, dt);
    _slow.speed = MAX(_slow.speed, 3.0f);
    _mid.speed = MAX(_mid.speed, 3.0f);
    _fast.speed = MAX(_fast.speed, 3.0f);
    update_wing_speed(load, sensor, dt, restart);

    // the navigation filter learns the wind from the sensor, so what that reads
    // wrong ends up in the wind. This one stops when the reading is in doubt
    Vector3f wind;
    if (_blocked.side == 0 && fabsf(_wing.excess) < 2.0f && _ahrs.wind_estimate(wind)) {
        _wind_s = MIN(_wind_s + dt, 30.0f);
        _wind += (wind - _wind) * (dt / _wind_s);
    }
}

/*
  A blocked pitot tube goes on showing the airspeed that it had or, as the air
  trapped in it keeps its pressure, less after a descent and more after a climb.
  With a blocked static port it's the other way round. Flown by too low a
  reading the aircraft would dive at full throttle without end, as the speed that
  it gains never shows. By too high a reading it would slow down until it stalls.

  That's also what gives the sensor away. From the moment that it reads less than
  the gliding speed, or 3 m/s more than the demanded speed, what the
  accelerometers show was gained or lost and what the angle of the wing shows
  above or below the reading are added up. The sensor isn't used at 10 m/s
  together, or at more than 5 for 6 s. Without GPS the navigation filter
  believes the sensor and takes the acceleration for a nose that points higher,
  so both signs are needed, and fade again. While the wing isn't learned the
  accelerometers alone have to do, at 4 m/s for too low a reading and at 7 m/s
  for too high a one. A jump of the reading counts too, but for the first 4 m/s:
  that may be a gust.

  A reading that is only a little too low shows by the wing alone, and slowly: it
  isn't used when that has shown 3 m/s more for 30 s.

  Both signs can be wrong as well: the wing's in air that sinks or rises for
  long, the accelerometers' after a hard pull-up. So a reading that agrees to
  4 m/s with the speed over the ground less the wind from before the doubt is
  taken for right, if something other than the airspeed shows that speed. If
  nothing does, the wing doesn't count while it's stalled and for 5 s after: its
  angle is far larger then, and without a sensor nothing would end the next stall.

  It's used again when for 10 s it's off by less than 2 m/s to that side. While
  the wing isn't learned nothing can show that a low reading was right after
  all, so then it's tried again after 30 s. Too high a one isn't: slowing down
  for it ends in a stall. And no sensor is used again while the pitch isn't sure:
  that follows what the sensor reads, so the wing would agree with it.

  By then it may be wrong to the other side, as after a long descent with a
  blocked static port. So whenever a sensor comes back, also when something else
  had it switched off, how far it is from the wing's speed counts as the first
  sign: that's what was flown by until then.
 */
bool AP_EnergyControl::sensor_blocked(float sensor, float raw, float dt, bool restart, bool back)
{
    const bool was_active = _blocked.active;
    if (was_active) {
        // not used for now, but it's there
        restart = back = false;
    }
    // averaged, as in turbulence the correction for lift swings about. And
    // without it once in doubt: in a turn it would lift a reading that is stuck
    const float now = _blocked.side != 0 ? raw : sensor;
    _reading = restart || back ? now : _reading + (now - _reading) * dt / (dt + 1.0f);
    const bool wing_known = _wing.learned_s >= wing_learn_min_s;
    Vector3f vel;
    const bool ground_known = wing_known && _pitch_sure && is_positive(_wind_s) && _ahrs.get_velocity_NED(vel);
    if (ground_known) {
        const float more = (vel - _wind).length() - _reading;
        _ground_more = restart || back ? more : _ground_more + (more - _ground_more) * dt / (dt + 2.0f);
    }

    // a wing that takes less angle than reckoned with shows a speed too near to
    // the one where it was learned, so here and below that has to be passed
    const bool apart = wing_known && _reading < _TAS_dem && _wing.excess < -3.0f && _wing.average > _wing.same + 1.0f;
    _wing.apart_s = apart && !restart ? _wing.apart_s + dt : 0.0f;

    int8_t side = 0;
    if (_reading < 0.5f * (_TAS_level_low + level_TAS_dem()) || _wing.apart_s > 30.0f) {
        side = 1;
    } else if (_reading > level_TAS_dem() + 3.0f) {
        side = -1;
    }

    if (was_active) {
        if (wing_known ? -_blocked.side * _wing.excess < 2.0f : side != _blocked.side) {
            _blocked.good_s += dt;
        } else {
            _blocked.good_s = wing_known || _blocked.side < 0 ? 0.0f : _blocked.good_s + 0.33f * dt;
        }
        if (!_pitch_sure) {
            _blocked.good_s = 0.0f;
        }
        if (_blocked.good_s < 10.0f) {
            return true;
        }
        back = true;
    }

    bool wrong = false;
    if (restart || side == 0 || (back && !(wing_known && _pitch_sure))) {
        _blocked = {};
    } else {
        if (back || _blocked.side != side) {
            _blocked = {};
            _blocked.side = side;
            _blocked.speed = back ? _wing.tas.speed : _slow.speed;
            _blocked.unseen = side * (_blocked.speed - sensor);
            _blocked.least = back ? 0.0f : MIN(_blocked.unseen, 4.0f);
        }
        _blocked.speed += _vdot * dt;
        _blocked.unseen += (side * (_blocked.speed - sensor) - _blocked.unseen) * dt / (dt + 1.0f);
        // forgotten over 20 s, so that the drift of the accelerometers doesn't add up
        _blocked.least = MIN(_blocked.least + (_blocked.unseen - _blocked.least) * dt / 20.0f, _blocked.unseen);
        const float gain = _blocked.unseen - _blocked.least;
        float more = 0.0f;
        if (wing_known && wing_angle_shows() && (ground_known || !is_positive(_stalled_s))) {
            const float beyond = side * (_wing.tas.speed - _wing.same) + (side > 0 ? 2.0f : 0.0f);
            more = MAX(MIN(side * (_wing.tas.speed - _reading), 3.0f * beyond), 0.0f);
        }
        const bool agrees = ground_known && fabsf(_ground_more) < 4.0f;
        const float enough = wing_known ? 10.0f : side > 0 ? 4.0f : 7.0f;
        _blocked.much_s = wing_known && gain + more > 5.0f && !agrees ? _blocked.much_s + dt : 0.0f;
        wrong = !agrees && (gain + more >= enough || _blocked.much_s >= 6.0f || _wing.apart_s > 30.0f);
    }
    if (wrong) {
        _blocked = {};
        _blocked.active = true;
        _blocked.side = side;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Energy: airspeed reads too %s, not used", side > 0 ? "low" : "high");
    } else if (was_active) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Energy: airspeed used again");
    }
    return wrong;
}

/*
  The angle of the wing tells the airspeed too: the slower, the more angle the
  same lift takes. It's rough, as air that rises or sinks at 1 m/s looks like a
  few m/s of airspeed. So it's only used while the sensor is out, and to notice
  a sensor that reads wrong. What the angle is without lift is learned while the
  sensor works and the speed is about right: "sensor" is what it reads, or 0.
 */
void AP_EnergyControl::update_wing_speed(float load, float sensor, float dt, bool restart)
{
    if (!is_positive(_wing.learned_s)) {
        // kept from then on: it's the same aircraft when the pilot sets another speed
        _cruise = MAX(float(aparm.airspeed_cruise), 5.0f);
    }
    if (!wing_angle_shows()) {
        // until it does again
        _wing.tas.speed = MAX(_wing.tas.speed + _vdot * dt, 5.0f);
        return;
    }
    // not by a sensor that may be blocked
    const float V = MAX(MAX(_slow.speed, _blocked.speed), 5.0f);
    const float angle = (_ahrs.get_pitch_rad() - asinf(constrain_float(_climb / V, -0.5f, 0.5f))) / constrain_float(_ahrs.cos_roll(), 0.7f, 1.0f);
    const float a = restart ? 1.0f : dt / (dt + 3.0f);
    _wing.angle += (angle - _wing.angle) * a;
    _wing.load += (load - _wing.load) * a;

    const float cruise = _cruise * _ahrs.get_EAS2TAS();
    // air that sinks takes more angle, which looks like less speed, and air that
    // rises less. It's the air when that angle comes with energy lost or gained
    float air = 0.0f;
    if (_have_speed && _wing.learned_s >= wing_learn_min_s) {
        const float lost = _energy_lost * linear_interpolate(0.0f, 1.0f, fabsf(_energy_lost), 1.0f, 2.5f);
        const float shown = V * (_wing.angle - _wing.zero - wing_lift_angle * _wing.load * sq(cruise / V));
        air = constrain_float(shown, MIN(lost, 0.0f), MAX(lost, 0.0f)) / V;
    }
    if (_have_speed && fabsf(_slow.speed - _TAS_dem) < 3.0f) {
        // average of the last two minutes, or of the last hour while the two
        // disagree, to not learn the error of a sensor that goes wrong
        _wing.learned_s = MIN(_wing.learned_s + dt, 120.0f);
        const float k = (fabsf(_wing.excess) > 1.0f ? 0.03f : 1.0f) * dt / _wing.learned_s;
        const float lift = _wing.load * sq(cruise / MAX(sensor, 5.0f));
        _wing.zero += (_wing.angle - air - wing_lift_angle * lift - _wing.zero) * k;
        _wing.lift += (lift - _wing.lift) * k;
    }
    const float TAS = wing_speed(_wing.angle - air, _wing.load);
    if (restart || _wing.learned_s < 1.0f) {
        _wing.tas = { TAS, 0.0f };
    } else {
        _wing.tas.update(TAS, _vdot, 0.2f, dt);
    }
    // the speed at which the load of now takes the angle that was learned
    const float same = cruise * sqrtf(MAX(_wing.load, 0.3f) / MAX(_wing.lift, 0.1f));
    if (_wing.learned_s < wing_learn_min_s) {
        _wing.average = _wing.tas.speed;
        _wing.same = same;
        return;
    }
    const float k = dt / (dt + 10.0f);
    _wing.same += (same - _wing.same) * k;
    _wing.average += (_wing.tas.speed - _wing.average) * k;
    if (is_positive(sensor)) {
        _wing.excess = constrain_float(_wing.excess + (sensor - _wing.tas.speed - _wing.excess) * k, -6.0f, 6.0f);
    } else {
        // what was wrong with it says nothing about when it comes back
        _wing.excess = 0.0f;
    }
}

// banked too steeply, inverted or falling steeply the pitch says nothing about it
bool AP_EnergyControl::wing_angle_shows() const
{
    return _ahrs.cos_roll() > wing_min_cos_roll && fabsf(_climb) < 0.4f * MAX(MAX(_slow.speed, _blocked.speed), 5.0f);
}

// true airspeed at which the wing takes this angle for this load
float AP_EnergyControl::wing_speed(float angle, float load) const
{
    return _cruise * _ahrs.get_EAS2TAS() * sqrtf(wing_lift_angle * MAX(load, 0.3f) / MAX(angle - _wing.zero, 0.25f * wing_lift_angle));
}

/*
  How much of the speed that seems to be missing by the wing's angle to count.
  How much angle this wing takes isn't known. If it's less than reckoned with,
  the speed shown is too low while the angle is smaller than where it was
  learned, and too high while it's larger. So it counts only while the angle
  isn't smaller, which means at the speed where it was learned or below that,
  or at a higher one in a turn
 */
float AP_EnergyControl::speed_missing(float missing, float wing_speed) const
{
    return MIN(missing, 3.0f * (_wing.same + 0.5f - wing_speed));
}

/*
  Speeds to stay between, and the climb and descent rates that the engine and
  the speed margin allow. Climbing beyond what the engine can hold spends
  speed, so it's allowed in proportion to the speed in hand.
 */
void AP_EnergyControl::update_limits(float EAS_dem, float load_factor, float throttle_now, float dt, bool restart)
{
    const float EAS2TAS = _ahrs.get_EAS2TAS();
    // the lowest speed in straight flight, and the one for this load
    float level_low = aparm.airspeed_min;
    float low = level_low;
    if (aparm.stall_prevention) {
        level_low = MAX(level_low, float(aparm.airspeed_stall));
        low = is_positive(aparm.airspeed_stall) ? MAX(low, aparm.airspeed_stall * sqrtf(load_factor)) : low * sqrtf(load_factor);
    }
    _TAS_low = MAX(low * EAS2TAS, 3.0f);
    _TAS_level_low = MAX(level_low * EAS2TAS, 3.0f);
    _TAS_high = MAX(float(aparm.airspeed_max) * EAS2TAS, _TAS_low + 1.0f);

    // fly a turn faster by as much as it raises the lowest speed, so that the
    // margin over that stays what it is in straight flight, or 30 %, which is
    // plenty. Soon, as the turn is there at once, but slowly back, as the next
    // turn may follow
    const float raised = MIN(low - level_low, MAX(1.3f * low - MAX(EAS_dem, level_low), 0.0f));
    if (restart) {
        _turn_speed = raised;
    }
    _turn_speed += (raised - _turn_speed) * dt / (dt + (raised > _turn_speed ? 5.0f : 20.0f));
    const float dem = constrain_float((MAX(EAS_dem, level_low) + _turn_speed) * EAS2TAS, _TAS_level_low, _TAS_high);
    // change the demanded speed gently
    _TAS_dem_rate = restart ? 0.0f : constrain_float((dem - _TAS_dem) / dt, -0.5f, 0.5f);
    _TAS_dem = restart ? dem : _TAS_dem + _TAS_dem_rate * dt;

    // it may be far too fast, without a measured speed to show it
    bool too_fast = blind();
    if (!_have_speed) {
        // fly on as if at the demanded speed: pitch holds the height, and the
        // throttle is the one for that climb and turn. That alone lets the speed
        // drift down to the stall, so the wing's angle must show at least 1 m/s
        // more than the demanded speed. Too fast doesn't count, as in a strong
        // updraft the angle shows that when it isn't so
        float TAS = _TAS_dem;
        if (blind()) {
            // by an angle that's wrong it would dive for speed that it has
            TAS -= 1.0f;
        } else if (_wing.learned_s >= wing_learn_min_s) {
            const float V = _wing.tas.speed - 1.0f;
            TAS -= MAX(speed_missing(_TAS_dem - V, V), 0.0f);
        }
        // the same goes for a wing that has changed, as with ice. The speed over
        // the ground shows when it's 10 m/s faster than it seems. The wind may
        // have changed too, so that never counts as faster than is asked for
        Vector3f vel;
        if (_pitch_sure && is_positive(_wind_s) && _ahrs.get_velocity_NED(vel)) {
            const float least = (vel - _wind).length() - 10.0f;
            TAS = MAX(TAS, MIN(least, _TAS_dem - 1.0f));
            too_fast = least > _TAS_dem;
        }
        _slow = { MAX(TAS, 3.0f), 0.0f };
        _mid = _slow;
        _fast = _slow;
    }

    const float speed_to_height = _slow.speed / GRAVITY_MSS;
    // the accelerometers need the pitch to show how the speed changes
    const float energy_climb = _climb + (blind() ? 0.0f : _vdot + _slow.bias) * speed_to_height;
    if (restart) {
        _energy_climb = energy_climb;
        _throttle_lpf = throttle_now;
    }
    const float a = dt / (dt + 2.0f);
    _energy_climb += (energy_climb - _energy_climb) * a;
    _throttle_lpf += (throttle_now - _throttle_lpf) * a;

    const float K = climb_per_throttle() / _effect;
    float hold_max = _energy_climb + (_tecs.get_throttle_max() - _throttle_lpf) * K;
    if (too_fast) {
        // height that full throttle can't hold means a weak engine, or far too
        // much speed. If it's the speed, giving up height is a dive without end
        hold_max = MAX(hold_max, 0.5f);
    }
    // without throttle it never has to climb to not get too fast. If it seems
    // so, then the engine is stronger than its settings say
    const float hold_min = MIN(_energy_climb + (_tecs.get_throttle_min() - _throttle_lpf) * K, 0.0f);
    const float per_speed = speed_to_height / MAX(_spd_tc, 0.5f);

    // near the lowest speed there's no time to wait for throttle that isn't
    // there yet: the nose has to come down until it is
    const float wait = constrain_float((_fast.speed - _TAS_low) / MAX(0.5f * (_TAS_dem - _TAS_low), 0.5f), 0.0f, 1.0f);
    const float hold_now = _energy_climb + (hold_max - _energy_climb) * (_have_speed ? wait : 1.0f);

    // height that full throttle can't hold, as when the engine stops, is given
    // up at a gliding speed well above the lowest one
    const float glide = 0.5f * (_TAS_low + _TAS_dem);
    // speed that isn't measured can't be spent, but a lack of it counts
    const float margin = MIN(_fast.speed - _TAS_low, 0.8f * (_slow.speed - glide));
    const float in_hand = _have_speed ? margin : MIN(margin, 0.0f);
    const float to_spare = _have_speed ? _TAS_high - _fast.speed : 0.0f;
    _climb_max = hold_now + in_hand * per_speed;
    _climb_min = MIN(hold_min - to_spare * per_speed, _climb_max);

    // the plan keeps the demanded speed, give or take a little
    const float slack = 0.05f * _TAS_dem;
    _sustain_max = hold_max + (_slow.speed - _TAS_dem + slack) * speed_to_height / 10.0f;
    _sustain_min = hold_min + (_slow.speed - _TAS_dem - slack) * speed_to_height / 10.0f;
}

/*
  The path to fly. With a planned path (terrain following) it's followed as
  given. Otherwise the height demand is followed with limited climb rate and
  acceleration, without lagging behind a steady climb.
 */
void AP_EnergyControl::update_reference(float hgt_dem, float dt, bool restart)
{
    if (restart) {
        // carry on from here, but out of a dive or a steep climb at once
        _ref_height = _height;
        _ref_climb = constrain_float(_climb, -_tecs.get_max_sinkrate(), _tecs.get_max_climbrate());
        _ref_accel = 0.0f;
        _hgt_dem_last = hgt_dem;
        _dem_rate = 0.0f;
        _energy_height = _ref_height;
        _energy_rate = _ref_climb;
    }

    float target = hgt_dem, target_rate, target_accel = 0.0f;
    const float climb_lim = constrain_float(_sustain_max, 0.5f, full_climb() ? _climb_needed : _tecs.get_max_climbrate());
    const float sink_lim = constrain_float(-_sustain_min, 0.5f, _tecs.get_max_sinkrate());
    if (_have_path) {
        target = _path.height;
        target_rate = _path.climb_rate;
        target_accel = _path.accel;
        _dem_rate = target_rate;
    } else {
        // slope of the demand. A step is not a slope, and one that is too steep
        // to fly doesn't make it right to climb while still above it
        const float step = constrain_float(hgt_dem - _hgt_dem_last, -1.0f, 1.0f);
        _dem_rate += (step / dt - _dem_rate) * dt / (dt + 1.0f);
        target_rate = constrain_float(_dem_rate, -_tecs.get_max_sinkrate(), _tecs.get_max_climbrate());
    }
    _hgt_dem_last = hgt_dem;

    const float accel = MAX(_path_acc, 0.1f);
    const float k = 0.4f;
    const float err = target - _ref_height;
    // close the gap no faster than can be stopped at half the allowed acceleration
    const float closing = constrain_float(k * err, -safe_sqrt(accel * fabsf(err)), safe_sqrt(accel * fabsf(err)));
    // never plan on more climb or descent than can be held at the demanded
    // speed: a long climb would otherwise be paid for with airspeed
    const float rate = constrain_float(target_rate + closing, -sink_lim, climb_lim);
    // stop harder where a climb or descent would go more than 2 m past the
    // target, as when a height is to be held at once in the middle of a climb
    const float dir = is_negative(_ref_climb) ? -1.0f : 1.0f;
    const float to_stop = MAX(dir * _ref_climb - MAX(dir * target_rate, 0.0f), 0.0f);
    const float stop = constrain_float(0.5f * sq(to_stop) / MAX(dir * err + 2.0f, 0.5f), accel, MAX(accel, 3.0f));
    _ref_accel = target_accel + constrain_float((rate - _ref_climb) * 4.0f * k, -stop, stop);
    _ref_height += _ref_climb * dt + 0.5f * _ref_accel * sq(dt);
    _ref_climb += _ref_accel * dt;

    // the throttle flies the energy of the path that is really being flown.
    // If that has fallen behind the plan, throttle and pitch must agree on it
    _energy_height = _ref_height;
    _energy_rate = _ref_climb;
    if (_have_path) {
        _energy_height += _path.energy_height - _path.height;
        _energy_rate += _path.energy_rate - _path.climb_rate;
    }
}

/*
  Part of the height gains to use. A pitch loop with hardly any damping, as with
  wrong gains or a CG far off, swings when it's driven. So it's driven less while
  the pitch goes to both sides of what was asked for, and further than it does
  in rough air.
 */
float AP_EnergyControl::gain_in_swing(float dt, bool restart)
{
    if (restart) {
        _swing_above = 0.0f;
        _swing_below = 0.0f;
    } else {
        // remembered for about 20 s, as the slowest swing takes that long
        const float keep = 1.0f - dt / 20.0f;
        const float above = _ahrs.get_pitch_rad() - _pitch_trim - _pitch_dem;
        _swing_above = MAX(above, _swing_above * keep);
        _swing_below = MAX(-above, _swing_below * keep);
    }
    const float swing = degrees(MIN(_swing_above, _swing_below));
    // once is an upset, but when it goes on for a minute it's the pitch loop
    const float before = _swing_s;
    _swing_s = swing > 3.0f && !restart ? _swing_s + dt : 0.0f;
    if (before < swing_lasts_s && _swing_s >= swing_lasts_s) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Energy: pitch swings, check its gains and the CG");
    }
    return linear_interpolate(1.0f, 0.2f, swing, 3.0f, 6.0f);
}

/*
  The highest nose that doesn't stall the wing. More angle than lifts the weight
  at the lowest speed stalls it, and it stays stalled for as long as the nose is
  held up while the aircraft falls. So the nose goes no further than that above
  the flight path. In the first minute, before the wing is learned, that's worked
  out from the pitch that is set for level flight.

  In sinking air it has to be higher above the path to hold height, without more
  angle for the wing. That's no danger while this speed and bank leave the wing
  some angle in hand, so then it may go further by that and a half, up to what
  air sinking at 3 m/s takes: with more, letting go of a stick that pushed the
  nose down would pull it up into a stall.

  Air that sinks faster than that shows by an angle that is larger than the lift
  takes. So does a wing that has stalled, but that had nearly its most lift just
  before. So such an angle is taken for sinking air only if it grows while the
  wing has lift in hand. When it gets smaller that counts at once: a stalled wing
  shows too much of it, never too little.

  More than 15 degrees of it is a stall, if it lasts: gusts show as much for a
  second or so. The speed over the ground has to show it too, as any dive looks
  like a stall to an airspeed that reads too low. The wing may stall earlier than
  thought, and then the limit above would hold it in the stall. So from then on
  the nose goes no further above the path than in level cruise, where any wing
  flies. That ends when it's down there, or when the wing lifts less than a
  stalled one does: it flies, and what is left of the angle is sinking air.

  A pitch loop that swings by itself can stall the wing at every peak. That isn't
  the limit's doing, and pulling the nose down would only drive the swing.

  In a steep fall the limit is below the lower pitch limit. Held up there the
  wing would stay stalled, so then the nose goes below it, and further for as
  long as it doesn't follow, down to 57 degrees at most. But by a wrong airspeed
  that would be a dive without end, so only if the speed over the ground shows the
  same path. Without GPS nothing shows that, so then only once the wing counts as
  stalled, and for 5 s after: an airspeed that reads too low makes the wing seem
  to need so much angle that it never does.
 */
float AP_EnergyControl::nose_limit(float lo, float hi, float dt)
{
    const bool wing_known = _wing.learned_s >= wing_learn_min_s;
    if (!aparm.stall_prevention || blind() || !(wing_known || _have_speed) || _ahrs.cos_roll() <= wing_min_cos_roll) {
        _sinking = 0.0f;
        _stall = {};
        _stalled_s = 0.0f;
        return hi;
    }
    // that may be set a little too low
    const float zero = wing_known ? _wing.zero : _pitch_trim + radians(2) - wing_lift_angle;
    const float speed = MAX(_fast.speed, 5.0f), cruise = _cruise * _ahrs.get_EAS2TAS();
    const float cos_roll = constrain_float(_ahrs.cos_roll(), 0.5f, 1.0f);
    const float pitch = _ahrs.get_pitch_rad();
    const float most = wing_lift_angle * sq(cruise / _TAS_level_low);
    const float safe = MIN(wing_lift_angle, 0.9f * most);

    // the path over the ground, less the wind. In a steep fall through sinking
    // air the airspeed shows too steep a path
    Vector3f vel;
    const bool fall_known = _pitch_sure && is_positive(_wind_s) && _ahrs.get_velocity_NED(vel);
    const float along = fall_known ? MAX((vel - _wind).xy().length(), 5.0f) : speed;

    const float takes = wing_lift_angle * _load * sq(cruise / speed);
    const float angle = (pitch - asinf(constrain_float((_climb + _sinking) / speed, -0.95f, 0.95f))) / cos_roll - zero;
    float shown = constrain_float(speed * sinf(pitch - (zero + takes) * cos_roll) - _climb, 0.0f, 12.0f);
    // The alarm takes no more than 4 m/s of that angle for sinking air. What is
    // left after a stall counts as that, so if the wing let go again at once,
    // the angle of that stall would pass for sinking air, and nothing end it
    const float unexplained = (pitch - asinf(constrain_float((_climb + MIN(_sinking, 4.0f)) / speed, -0.95f, 0.95f))) / cos_roll - zero;
    const float above = fall_known ? MIN(unexplained, (pitch - atan2f(_climb, along)) / cos_roll - zero) : unexplained;
    // whatever AIRSPEED_STALL says, no wing takes that much more than in cruise
    const float stalls = MIN(most, wing_lift_angle + radians(15));
    const float over = above - MAX(stalls, takes + radians(15));
    if (_stall.now) {
        if (above < 1.1f * safe || takes < 0.08f * stalls) {
            _stall = {};
            _most_lift_s = 0.0f;
            _sinking = _have_speed && wing_known ? shown : 0.0f;
        }
    } else if (_have_speed && (wing_known || is_positive(_most_lift_s)) && _swing_s < swing_lasts_s && is_positive(over)) {
        _stall.sign_s += dt;
        _stall.sign_sum += over * dt;
        if (_stall.sign_s > 1.5f || _stall.sign_sum > radians(5)) {
            _stall.now = true;
            _sinking = 0.0f;
        }
    } else {
        _stall = {};
    }
    _most_lift_s = _stall.now || takes > 0.9f * most ? 8.0f : MAX(_most_lift_s - dt, 0.0f);
    float tc = 0.2f;
    if (!_have_speed || !wing_known || (shown > _sinking && (angle > 0.9f * most || is_positive(_most_lift_s)))) {
        shown = 0.0f;
        tc = 1.0f;
    } else if (shown > _sinking) {
        tc = 0.5f;
    }
    _sinking += (shown - _sinking) * dt / (dt + tc);

    _stalled_s = _stall.now ? 5.0f : MAX(_stalled_s - dt, 0.0f);

    const float reach = _stall.now ? safe : most;
    float path = asinf(constrain_float(_climb / speed, -0.9f, 0.9f));
    float lowest = lo;
    if (fall_known) {
        const float fall = atan2f(_climb + _sinking, along);
        if (!_have_speed) {
            path = MAX(path, fall);
        }
        lowest = constrain_float(fall + (zero + reach) * cos_roll - _pitch_trim, -1.0f, lo);
    } else if (is_positive(_stalled_s)) {
        lowest = constrain_float(path + (zero + reach) * cos_roll - _pitch_trim, lo - radians(40), lo);
    }
    const float in_hand = MAX(most - wing_lift_angle * sq(cruise / speed) / cos_roll, 0.0f);
    const float allowed = _stall.now ? 0.0f : MIN(1.5f * in_hand, 3.0f / speed) * linear_interpolate(0.0f, 1.0f, path, radians(-40), radians(-30));
    float top = constrain_float(path + (zero + reach + MAX(allowed, _sinking / speed)) * cos_roll - _pitch_trim, lowest, hi);
    if (top < lo) {
        top = MAX(top - constrain_float(pitch - _pitch_trim - top, 0.0f, lo - top), -1.0f);
    }
    return top;
}

// pitch flies the path
void AP_EnergyControl::update_pitch(float dt, bool restart)
{
    const float V = MAX(_slow.speed, 5.0f);
    const float lo = _tecs.get_pitch_min_rad(), hi = _tecs.get_pitch_max_rad();
    const float gain = gain_in_swing(dt, restart);
    const float err = gain * (_ref_height - _height);
    const float climb_dem = constrain_float(_ref_climb + err / MAX(_hgt_tc, 1.0f), _climb_min, _climb_max);
    // no more than the pitch limits allow, as that would take long to take back
    const float limited = constrain_float(climb_dem, V * sinf(lo), V * sinf(hi));
    // begin with what is being flown, and change it no faster than the wing can
    // follow: pulling up takes lift, and at the lowest speed there's none to
    // spare. Out of a dive or a very steep climb is urgent, so then with all
    // that the speed allows
    if (restart) {
        _climb_dem = _climb;
    }
    const float lift = (sq(_fast.speed / _TAS_low) - 1.0f) * GRAVITY_MSS;
    const float up = constrain_float(lift, 0.3f, _climb_dem < -_tecs.get_max_sinkrate() ? 7.0f : 3.0f);
    const float down = _climb_dem > _tecs.get_max_climbrate() ? 7.0f : 3.0f;
    _climb_dem = constrain_float(limited, _climb_dem - down * dt, _climb_dem + up * dt);

    const float climb_err = _climb_dem - _climb;
    const float ff = (_climb_dem + gain * _hgt_damp * climb_err + 0.5f * _ref_accel) / V;
    if (restart) {
        _pitch_I = _ahrs.get_pitch_rad() - _pitch_trim - ff;
        if (_wing.learned_s >= wing_learn_min_s) {
            // the nose may just be on its way up or down, so begin no further
            // than 2 degrees from the angle that is known to fly level, at this
            // speed or, if that's too low, at the demanded one
            const float known = _wing.zero + wing_lift_angle * sq(_cruise * _ahrs.get_EAS2TAS() / MAX(V, _TAS_dem)) - _pitch_trim;
            _pitch_I = constrain_float(_pitch_I, known - 0.035f, known + 0.035f);
        }
    }
    // what is left for it is the angle of the wing, and that has its limits
    _pitch_I = constrain_float(_pitch_I, -0.35f, 0.35f);
    const float unlimited = ff + _pitch_I;

    const float top = nose_limit(lo, hi, dt);
    _wing_limit = unlimited > top && top < hi;

    if (!((unlimited > top && is_positive(climb_err)) || (unlimited < lo && is_negative(climb_err)))) {
        _pitch_I += gain * _hgt_i * climb_err / V * dt;
    }
    _pitch_dem = MIN(MAX(unlimited, lo), top);
    _pitch_below_limit = _pitch_dem < lo ? _pitch_dem : 0.0f;
}

// throttle flies the energy
void AP_EnergyControl::update_throttle(float throttle_now, float dt, bool restart)
{
    const float K = climb_per_throttle() / _effect;
    const float speed_to_height = _slow.speed / GRAVITY_MSS;
    const float hi = _tecs.get_throttle_max(), lo = _tecs.get_throttle_min();

    // drag of the turn, from the same parameter as TECS
    const float turn = _tecs.get_roll_comp() / GRAVITY_MSS * (1.0f / constrain_float(sq(_ahrs.cos_roll()), 0.25f, 1.0f) - 1.0f);

    // On a straight line, fast enough and near the path nothing is urgent, so
    // there throttle is moved slowly and smoothly. In a turn, when it gets slow or
    // more than 5 m too low, without a measured speed and until a new demanded
    // speed is reached it has to be quicker
    float hurry = 1.0f;
    if (_have_speed && is_positive(_level_s)) {
        const float bank = 5.0f * (1.0f / constrain_float(sq(_ahrs.cos_roll()), 0.25f, 1.0f) - 1.0f);
        const float slow = (_TAS_dem - _slow.speed - 0.5f) / 1.5f;
        const float low = (_energy_height - _height - 5.0f) / 10.0f;
        hurry = constrain_float(MAX(MAX(bank, slow), low), 0.0f, 1.0f);
    }
    const float calm_tc = MAX(_thr_tc, 2.0f);
    const float quick_tc = MIN(calm_tc, throttle_quick_tc);
    const float tc = is_positive(_level_s) ? calm_tc + (quick_tc - calm_tc) * hurry : 0.5f * quick_tc;

    // energy error in metres of height. No more than would use half the throttle
    const float err_lim = 0.5f * K * tc;
    float too_low = _energy_height - _height;
    if (blind()) {
        // when it's too high, that may have been paid for with speed
        too_low = MAX(too_low, 0.0f);
    }
    const float err = constrain_float(too_low + (_TAS_dem - _slow.speed) * speed_to_height, -err_lim, err_lim);

    // act fast on low airspeed, but only once part of the margin is gone
    // and never so close to the demanded speed that ordinary wander sets it off
    const float safe = MAX(_TAS_dem, _TAS_low);
    const float guard = MIN(_TAS_low + 0.7f * (safe - _TAS_low), safe - 1.2f);
    float recover = MAX(guard - _mid.speed, 0.0f) * speed_to_height / MAX(_spd_tc, 0.5f);

    // and on far too much, if the wing's angle agrees: a sensor that reads too
    // much must not take the throttle off
    const float fast = _wing.learned_s < wing_learn_min_s ? _mid.speed : MIN(_mid.speed, _wing.tas.speed + 3.0f);
    recover -= MAX(fast - MIN(_TAS_dem + 6.0f, _TAS_high), 0.0f) * speed_to_height / MAX(_spd_tc, 0.5f);

    // while the demanded speed changes, push for it, but only for speed that
    // isn't there yet: every turn changes it, and most are flown fast enough
    const float missing = is_positive(_TAS_dem_rate) ? _TAS_dem - _slow.speed : _slow.speed - _TAS_dem;
    const float push = _TAS_dem_rate * constrain_float(missing, 0.0f, 1.0f);

    // rate of energy gain wanted, in m/s of climb: for the path, a change of speed, the turn and the error
    const float effort = _energy_rate + push * speed_to_height + turn;
    const float wanted = effort + err / tc;
    const float trim = 0.01f * aparm.throttle_cruise;
    // level flight takes more throttle at a higher speed
    const float faster = powf(constrain_float(_TAS_dem / MAX(_cruise * _ahrs.get_EAS2TAS(), 3.0f), 0.5f, 1.5f), 1.5f);
    const float level_speed = level_TAS_dem();
    if (!is_positive(_throttle_trim)) {
        _throttle_trim = trim;
    }
    if (_have_speed || (restart && _keep_trim)) {
        // what has been learned stays right when the parameter changes
        _throttle_I += _throttle_trim - trim;
        _throttle_I_known += _throttle_trim - trim;
        _throttle_trim = trim;
    }
    if (restart) {
        if (_keep_trim) {
            _throttle_I = constrain_float((throttle_now - effort / K) / faster - trim, -0.5f * trim, 0.4f);
        }
        _throttle_dem = _throttle_calm = throttle_now;
        _level_s = _keep_trim ? 1000.0f : 0.0f;
        _level_speed = level_speed;
    }
    // Without a measured speed nothing shows when the level throttle is wrong, so
    // then the pilot can correct it: as long as the speed is missing it goes
    // towards the parameter, by no more than that has changed, and never the
    // other way. More asked for must not end in less
    const float learned = _throttle_trim + _throttle_I;
    const float change = trim - _throttle_trim;
    const float level_throttle = constrain_float(trim, MIN(learned, learned + change), MAX(learned, learned + change));
    // only the protection always acts at once
    _throttle_calm += (level_throttle * faster + wanted / K - _throttle_calm) * dt / (dt + throttle_smooth_s * (1.0f - hurry));
    _throttle_calm = constrain_float(_throttle_calm, lo, hi);
    const float unlimited = _throttle_calm + recover / K;

    /*
      Learn two numbers from the energy gained for the throttle really used:
      the throttle that holds level flight, and how much more or less throttle
      a climb or descent takes than thought. Both stop changing only when the
      energy error is gone, so together they are the integrator, but one that
      can't wind up while the throttle is at a limit. Level throttle is kept
      from going below half TRIM_THROTTLE in a long updraft, for when that ends.
      Far from the demanded speed, as in a stall or after a dive, only what helps
      to get back to it is learned
     */
    float miss = _throttle_lpf - learned * faster - (_energy_climb + turn) / K;
    // what the air takes or gives, as long as the level throttle hasn't followed
    _energy_lost = _known_s >= 60.0f ? K * (miss + (_throttle_I - _throttle_I_known) * faster) : 0.0f;
    const float too_fast = _slow.speed - _TAS_dem;
    if ((too_fast > 3.0f && is_positive(miss)) || (too_fast < -3.0f && is_negative(miss))) {
        miss = 0.0f;
    }
    // another speed takes another throttle, so then learn it anew: quickly until
    // that speed is reached, then as an average of the time since, until that's
    // as long as ENRG_THR_I. In a climb or descent it counts for less, as a wrong
    // throttle effect shows there too. Not for the speed added in a turn, which is
    // soon over
    const float level = 1.0f / (1.0f + sq(effort));
    if (fabsf(level_speed - _level_speed) > 1.5f) {
        _level_s = 0.0f;
        _level_speed = level_speed;
    }
    if (is_positive(_level_s) || fabsf(too_fast) < 0.3f) {
        _level_s = MIN(_level_s + dt * level, MAX(_thr_i, 5.0f));
    }
    // without a measured speed nothing shows whether it's right, and in every
    // turn it would creep up. So then it goes back to what it was before
    if (_have_speed) {
        _known_s = MIN(_known_s + dt, 120.0f);
        _throttle_I_known += (_throttle_I - _throttle_I_known) * dt / _known_s;
    } else {
        miss = 0.0f;
        if (_known_s > 30.0f) {
            _throttle_I += (_throttle_I_known - _throttle_I) * dt / 3.0f;
        }
    }
    // beyond these limits only after TRIM_THROTTLE was changed, and then no further
    _throttle_I = constrain_float(_throttle_I + miss * level * dt / MAX(_level_s, 5.0f), MIN(-0.5f * trim, _throttle_I), MAX(0.4f, _throttle_I));
    // a wrong level throttle looks like a wrong effect, so that comes second
    if (is_positive(_thr_learn) && _level_s >= MIN(15.0f, MAX(_thr_i, 5.0f))) {
        _effect = constrain_float(_effect + effort * miss * climb_per_throttle() * dt / MAX(_thr_learn, 10.0f), 0.5f, 2.0f);
    }

    float dem = constrain_float(unlimited, lo, hi);
    if (aparm.throttle_slewrate > 0) {
        const float step = 0.01f * aparm.throttle_slewrate * dt;
        dem = constrain_float(dem, _throttle_dem - step, _throttle_dem + step);
    }
    _throttle_dem = constrain_float(dem, lo, hi);
}

// limits for a path over terrain, a little inside what TECS is told the aircraft can do
AP_HeightPath::Limits AP_EnergyControl::path_limits(float ground_speed) const
{
    return {
        ground_speed,
        0.85f * _tecs.get_max_climbrate(),
        0.85f * _tecs.get_max_sinkrate(),
        _path_acc,
        MAX(_path_smooth, 0.0f),
        MAX(_path_margin, 0.0f),
        MAX(_path_smooth, 0.0f) * 1.33f,
        MAX(_path_band, 0.0f)
    };
}

void AP_EnergyControl::offset_altitude(float alt_offset)
{
    _ref_height -= alt_offset;
    _energy_height -= alt_offset;
    _climb_filter.height -= alt_offset;
    _hgt_dem_last -= alt_offset;
}

void AP_EnergyControl::update(float hgt_dem, float EAS_dem, float load_factor, float throttle_now, float pitch_trim)
{
    _pitch_trim = pitch_trim;
    const uint64_t now = AP_HAL::micros64();
    float dt = (now - _last_us) * 1.0e-6f;
    _last_us = now;
    const bool restart = _need_reset || dt > 0.5f;
    if (restart) {
        dt = 0.02f;
        _need_reset = false;
        _sinking = 0.0f;
        _stall = {};
        _stalled_s = 0.0f;
        _energy_lost = 0.0f;
    }
    dt = MAX(dt, 0.001f);

    _height = _tecs.get_height();
    update_climb_rate(dt, restart);

    update_speed(dt, restart);
    update_limits(EAS_dem, load_factor, throttle_now, dt, restart);
    update_reference(hgt_dem, dt, restart);
    update_pitch(dt, restart);
    update_throttle(throttle_now, dt, restart);

    // a bad value from a sensor must not stay in the states
    if (!isfinite(_pitch_I + _ref_height + _ref_climb + _dem_rate + _energy_climb + _throttle_lpf + _throttle_calm + _load + _energy_lost + _sinking + _climb_filter.height) ||
        !isfinite(_slow.speed + _slow.bias + _mid.speed + _mid.bias + _fast.speed + _fast.bias)) {
        _need_reset = true;
    }
    if (!isfinite(_wing.angle + _wing.load + _wing.zero + _wing.tas.speed + _wing.tas.bias) ||
        !isfinite(_blocked.speed + _blocked.unseen + _reading + _ground_more + _wind.length())) {
        _wing = {};
        _blocked = {};
        _reading = 0.0f;
        _ground_more = 0.0f;
        _wind.zero();
        _wind_s = 0.0f;
        _need_reset = true;
    }

#if HAL_LOGGING_ENABLED
    // log at 25 Hz
    if (_log_count++ % 2 == 0 && AP::logger().should_log(_log_bitmask)) {
        write_log(now);
    }
#endif
    _have_path = false;
}

#if HAL_LOGGING_ENABLED
void AP_EnergyControl::write_log(uint64_t now) const
{
    // @LoggerMessage: ENRG
    // @Vehicles: Plane
    // @Description: Energy controller: cruise speed and height control in place of TECS
    // @Field: TimeUS: Time since system startup
    // @Field: H: height
    // @Field: HR: height of the path being flown
    // @Field: CR: climb rate of the path
    // @Field: CD: climb rate demanded of pitch
    // @Field: Vs: slow true airspeed estimate, used by the throttle
    // @Field: Vf: faster true airspeed estimate, used by the throttle when far too slow or fast
    // @Field: Vw: true airspeed from the angle of the wing, used when the airspeed sensor is out or reads too much
    // @Field: Vd: demanded true airspeed
    // @Field: Cmx: highest climb rate allowed by engine and airspeed
    // @Field: Cmn: lowest climb rate allowed by engine and airspeed
    // @Field: HE: height of the path the throttle follows
    // @Field: TI: learned change to TRIM_THROTTLE
    // @Field: TE: learned throttle that a climb takes, relative to ENRG_THR_CLMB
    // @Field: PI: pitch integrator
    // @Field: S: status
    // @FieldBitmaskEnum: S: AP_EnergyControl::Status
    AP::logger().WriteStreaming("ENRG", "TimeUS,H,HR,CR,CD,Vs,Vf,Vw,Vd,Cmx,Cmn,HE,TI,TE,PI,S",
                                "smmnnnnnnnnm----", "F000000000000000", "QffffffffffffffB",
                                now,
                                double(_height), double(_ref_height), double(_ref_climb), double(_climb_dem),
                                double(_slow.speed), double(_mid.speed), double(_wing.tas.speed), double(_TAS_dem),
                                double(_climb_max), double(_climb_min),
                                double(_energy_height), double(_throttle_I), double(_effect), double(_pitch_I),
                                uint8_t((_have_path ? uint8_t(Status::PLANNED_PATH) : 0) | (_have_speed ? uint8_t(Status::AIRSPEED) : 0) |
                                        (full_climb() ? uint8_t(Status::FULL_CLIMB) : 0) | (_wing_limit ? uint8_t(Status::WING_LIMIT) : 0) |
                                        (_pitch_sure ? 0 : uint8_t(Status::PITCH_UNSURE)) | (is_positive(_swing_s) ? uint8_t(Status::PITCH_SWINGS) : 0) |
                                        (_stall.now ? uint8_t(Status::WING_STALLED) : 0)));
}
#endif  // HAL_LOGGING_ENABLED

#endif  // AP_ENERGYCONTROL_ENABLED
