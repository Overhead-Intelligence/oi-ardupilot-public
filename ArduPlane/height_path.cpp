#include "Plane.h"

/*
  The height over terrain, planned ahead for TECS (PATH_OPTIONS bit 2).

  Without this TECS is given the height above the ground right below, which it
  then follows some seconds late. Here the path is planned over the terrain
  ahead within the climb and sink rates, and TECS gets the height and the climb
  rate of the path at the place where the aircraft is.
 */

#if AP_PATHCONTROL_ENABLED

// is this wing-borne flight over terrain with TECS?
bool Plane::height_path_allowed()
{
    if (!path_controller.option_is_set(AP_PathControl::Option::HEIGHT_PATH) ||
        !control_mode->does_auto_throttle() ||
        throttle_suppressed ||
        flight_stage != AP_FixedWing::FlightStage::NORMAL ||
        auto_state.idle_mode) {
        return false;
    }
#if HAL_SOARING_ENABLED
    if (g2.soaring_controller.is_active()) {
        return false;
    }
#endif
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode() ||
        quadplane.in_assisted_flight() ||
        quadplane.in_frwd_transition()) {
        return false;
    }
#endif
    return true;
}

/*
  how far the terrain database is off, from the rangefinder. Called with the
  plan, at 5 Hz
 */
void Plane::height_path_rangefinder()
{
    auto &e = height_path;
    const uint32_t now_ms = MAX(AP_HAL::millis(), 1U);
    if (e.planned_ms == 0 || e.rng_ms == 0) {
        e.rng_offset = 0.0f;
        e.rng_ms = now_ms;
    }
    const float dt = MIN((now_ms - e.rng_ms) * 0.001f, 1.0f);
    e.rng_ms = now_ms;

    if (!path_controller.option_is_set(AP_PathControl::Option::RANGEFINDER)) {
        e.rng_offset = 0.0f;
        return;
    }
#if AP_RANGEFINDER_ENABLED && AP_TERRAIN_AVAILABLE
    float map_height;
    if (rangefinder_state.in_range &&
        labs(ahrs.roll_sensor) < 2500 &&
        terrain.height_above_terrain(map_height, false)) {
        // positive when the ground is nearer than the database says
        const float limit = path_controller.rangefinder_limit();
        const float error = constrain_float(map_height - rangefinder_state.height_estimate, -0.5f * limit, limit);
        // too low matters more than too high: climb for it sooner than descend
        float time_constant = path_controller.rangefinder_time_constant();
        if (error > e.rng_offset) {
            time_constant /= 3.0f;
        }
        e.rng_offset += (error - e.rng_offset) * dt / (time_constant + dt);
        e.rng_good_ms = now_ms;
        return;
    }
#endif
    // hold it through turns and short gaps, then let it go
    if (now_ms - e.rng_good_ms > 20000) {
        e.rng_offset -= e.rng_offset * dt / 30.0f;
    }
}

/*
  give TECS the path at the aircraft. Called at 10 Hz before each TECS update,
  with tecs_target_alt_cm set to what it flies without a path
 */
void Plane::height_path_demand()
{
    const auto &e = height_path;
    const uint32_t now_ms = AP_HAL::millis();
    if (e.planned_ms == 0 || now_ms - e.planned_ms > 1000 || !height_path_allowed()) {
        return;
    }
    if (control_mode == &mode_rtl && !rtl.done_climb) {
        return;
    }
    const float speed = MAX(ahrs.groundspeed(), 5.0f);
    const float distance = e.distance + speed * (now_ms - e.moved_ms) * 0.001f;
    const AP_HeightPath::Point p = e.path.at(distance, speed);
    tecs_target_alt_cm = (p.height + e.rng_offset) * 100;
    const float ahead = e.path.at(distance + speed * path_controller.height_lead(), speed).climb_rate;
    TECS_controller.set_height_path(p.climb_rate, ahead, path_controller.height_time_constant());
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: HPTH
    // @Vehicles: Plane
    // @Description: Height path over terrain, see PATH_OPTIONS
    // @Field: TimeUS: Time since system startup
    // @Field: H: height of the path at the aircraft, above home
    // @Field: CR: climb rate of the path
    // @Field: Need: climb rate that clears the terrain ahead
    // @Field: ROfs: height added because of the rangefinder
    // @Field: GS: ground speed that the path is planned with
    AP::logger().WriteStreaming("HPTH", "TimeUS,H,CR,Need,ROfs,GS", "smnnmn", "F00000", "Qfffff",
                                AP_HAL::micros64(),
                                (double)p.height,
                                (double)p.climb_rate,
                                (double)e.climb_needed,
                                (double)e.rng_offset,
                                (double)e.speed);
#endif
}

/*
  where the aircraft is going: this leg and, in a mission, the next one
 */
bool Plane::height_path_get_track(PathTrack &track)
{
#if AP_TERRAIN_AVAILABLE
    track = {};
    track.height[0] = track.height[1] = track.height[2] = track.height[3] = target_altitude.terrain_alt_cm * 0.01f;

    if (control_mode == &mode_cruise || control_mode == &mode_fbwb) {
        // straight on
        const Vector2f course = ahrs.groundspeed_vector();
        if (course.length() < 5.0f) {
            return false;
        }
        track.leg = course.normalized();
        track.leg_left = FLT_MAX;
        return true;
    }

    if (reached_loiter_target()) {
        return false;
    }

    const Vector2f to_wp = current_loc.get_distance_NE(next_WP_loc);
    Vector2f line = to_wp;
    if (auto_state.crosstrack) {
        const Vector2f from_prev = prev_WP_loc.get_distance_NE(next_WP_loc);
        if (from_prev.length() > 1.0f) {
            line = from_prev;
        }
    }
    if (line.length() < 1.0f) {
        return false;
    }
    track.leg = line.normalized();
    const float along = to_wp * track.leg;
    track.leg_left = MAX(along, 0.0f);
    track.to_line = to_wp - track.leg * along;

    float height;
    if (next_WP_loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN, height)) {
        track.height[1] = track.height[2] = track.height[3] = height;
    }

    // the leg after this one
    if (control_mode != &mode_auto) {
        return true;
    }
    const uint16_t this_id = mission.get_current_nav_cmd().id;
    AP_Mission::Mission_Command cmd;
    if ((this_id != MAV_CMD_NAV_WAYPOINT && this_id != MAV_CMD_NAV_SPLINE_WAYPOINT) ||
        !mission.get_next_nav_cmd(mission.get_current_nav_index() + 1, cmd)) {
        return true;
    }
    // direction, length and height of the leg from a waypoint to that of cmd
    const auto get_leg = [&](const Location &from, Location &to, Vector2f &leg, float &length, float &above) {
        switch (cmd.id) {
        case MAV_CMD_NAV_WAYPOINT:
        case MAV_CMD_NAV_SPLINE_WAYPOINT:
        case MAV_CMD_NAV_LOITER_UNLIM:
        case MAV_CMD_NAV_LOITER_TIME:
        case MAV_CMD_NAV_LOITER_TURNS:
        case MAV_CMD_NAV_LOITER_TO_ALT:
            break;
        default:
            return false;
        }
        to = cmd.content.location;
        if ((to.lat == 0 && to.lng == 0) ||
            (terrain_enabled_in_current_mode() && !to.change_alt_frame(Location::AltFrame::ABOVE_TERRAIN)) ||
            !to.terrain_alt || !to.get_alt_m(Location::AltFrame::ABOVE_TERRAIN, height)) {
            return false;
        }
        const Vector2f ne = from.get_distance_NE(to);
        if (ne.length() < 1.0f) {
            return false;
        }
        leg = ne.normalized();
        length = ne.length();
        above = height;
        return true;
    };
    Location next, last;
    if (!get_leg(next_WP_loc, next, track.next_leg, track.next_length, track.height[2])) {
        return true;
    }
    track.height[3] = track.height[2];
    if ((cmd.id == MAV_CMD_NAV_WAYPOINT || cmd.id == MAV_CMD_NAV_SPLINE_WAYPOINT) &&
        mission.get_next_nav_cmd(cmd.index + 1, cmd)) {
        get_leg(next, last, track.last_leg, track.last_length, track.height[3]);
    }
#endif
    return true;
}

/*
  plan the height path over the terrain ahead. Called at 5 Hz
 */
void Plane::height_path_plan()
{
#if AP_TERRAIN_AVAILABLE
    auto &e = height_path;
    PathTrack track;
    if (!height_path_allowed() ||
        !target_altitude.terrain_following ||
        g.terrain_lookahead <= 0 ||
        !height_path_get_track(track)) {
        e.planned_ms = 0;
        return;
    }

    // the points are fixed to the ground. A few are kept behind the aircraft,
    // for the smoothing
    const uint8_t behind = 11;
    const float spacing = MAX(g.terrain_lookahead / float(AP_HeightPath::max_points - behind - 1), 30.0f);
    const float home_amsl = ahrs.get_home().alt * 0.01f;

    /*
      plan with the ground speed that the wind makes of the demanded airspeed,
      the higher of this leg and the next so that a climb after turning
      downwind is started in time. Never with the present ground speed: when
      the path here is set by a climb far ahead, each small change of speed
      would move it by metres, and the aircraft would chase that
     */
    const Vector2f wind = ahrs.wind_estimate().xy();
    const float TAS = target_airspeed_cm * 0.01f * ahrs.get_EAS2TAS();
    const auto speed_along = [&](const Vector2f &leg) {
        return wind * leg + safe_sqrt(sq(TAS) - sq(wind % leg));
    };
    float speed = speed_along(track.leg);
    if (is_positive(track.next_length)) {
        speed = MAX(speed, speed_along(track.next_leg));
    }
    if (is_positive(track.last_length)) {
        speed = MAX(speed, speed_along(track.last_leg));
    }
    speed = MAX(speed, 5.0f);
    if (e.planned_ms == 0) {
        e.speed = speed;
    }
    e.speed += (speed - e.speed) * 0.01f;       // over 20 s

    // a turn cuts the corner or swings wide of it, by about this much and
    // over about this distance before and after the waypoint
    const float turn_radius = MIN(sq(e.speed) / (GRAVITY_MSS * tanf(radians(constrain_float(0.85f * roll_limit_cd * 0.01f, 10.0f, 45.0f)))), 400.0f);
    const float turn_width = 0.6f * turn_radius;
    const float turn_length = 1.5f * turn_radius;
    const bool turning = track.to_line.length() > 50.0f;
    const auto in_turn = [&](float ahead) {
        return (turning && ahead < turn_length) ||
               (is_positive(track.next_length) && fabsf(ahead - track.leg_left) < turn_length) ||
               (is_positive(track.last_length) && fabsf(ahead - track.leg_left - track.next_length) < turn_length);
    };

    // height above home wanted at a distance ahead, and how much of it is
    // height above the ground
    const auto wanted = [&](float ahead, float &height, float &above) {
        const float on_leg = MIN(ahead, track.leg_left);
        const float blend = MAX(300.0f, 3.0f * track.to_line.length());
        Vector2f ne = track.leg * on_leg + track.to_line * MIN(ahead / blend, 1.0f);
        if (ahead <= track.leg_left) {
            above = linear_interpolate(track.height[0], track.height[1], on_leg, 0.0f, track.leg_left);
        } else if (is_positive(track.last_length) && ahead - on_leg > track.next_length) {
            const float on_last = ahead - on_leg - track.next_length;
            ne += track.next_leg * track.next_length + track.last_leg * on_last;
            above = linear_interpolate(track.height[2], track.height[3], on_last, 0.0f, track.last_length);
        } else if (is_positive(track.next_length)) {
            ne += track.next_leg * (ahead - on_leg);
            above = linear_interpolate(track.height[1], track.height[2], ahead - on_leg, 0.0f, track.next_length);
        } else {
            ne += track.leg * (ahead - on_leg);
            above = track.height[1];
        }
        Location loc = current_loc;
        loc.offset(ne.x, ne.y);
        float ground;
        if (!terrain.height_amsl(loc, ground)) {
            return false;
        }
        if (is_positive(ahead) && in_turn(ahead)) {
            // the highest ground that the turn may pass over
            const Vector2f offsets[] { {turn_width, 0}, {-turn_width, 0}, {0, turn_width}, {0, -turn_width} };
            for (const auto &offset : offsets) {
                Location side = loc;
                side.offset(offset.x, offset.y);
                float side_ground;
                if (terrain.height_amsl(side, side_ground)) {
                    ground = MAX(ground, side_ground);
                }
            }
        }
        height = ground + above - home_amsl;
        return true;
    };

    height_path_rangefinder();

    // the aircraft has moved on since the last plan
    const uint32_t now_ms = MAX(AP_HAL::millis(), 1U);
    e.distance += MAX(ahrs.groundspeed(), 5.0f) * MIN((now_ms - e.moved_ms) * 0.001f, 1.0f);
    e.moved_ms = now_ms;

    float here, above;
    if (!wanted(0.0f, here, above)) {
        e.planned_ms = 0;
        return;
    }
    const float clearance = relative_altitude - (here - above);

    if (e.planned_ms == 0 || !is_equal(spacing, e.spacing)) {
        // no history yet: take the ground behind to be as here
        for (uint8_t i = 0; i <= behind; i++) {
            e.wanted[i] = here;
        }
        e.spacing = spacing;
        e.distance = behind * spacing;
    }
    while (e.distance >= (behind + 1) * spacing) {
        memmove(&e.wanted[0], &e.wanted[1], sizeof(e.wanted) - sizeof(e.wanted[0]));
        e.distance -= spacing;
    }
    uint8_t n = behind + 1;
    e.climb_needed = 0.0f;
    while (n < AP_HeightPath::max_points) {
        const float ahead = n * spacing - e.distance;
        if (!wanted(ahead, e.wanted[n], above)) {
            break;
        }
        // climb rate that passes this point with three quarters of the
        // commanded height to spare, or with as much as now if that's less
        const float lowest = e.wanted[n] - above + MIN(0.75f * above, clearance);
        e.climb_needed = MAX(e.climb_needed, (lowest - relative_altitude) * e.speed / MAX(ahead, 50.0f));
        n++;
    }
    if (n < behind + 4) {
        // not enough terrain data
        e.planned_ms = 0;
        return;
    }

    if (e.climb_needed > TECS_controller.get_max_climbrate()) {
        if (e.full_climb_ms == 0 || now_ms - e.full_climb_ms > 30000) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Full climb for the ground ahead");
        }
        e.full_climb_ms = now_ms;
    }

    e.path.plan(e.wanted, n, spacing,
                path_controller.height_limits(e.speed,
                                              0.85f * TECS_controller.get_max_climbrate(),
                                              0.85f * TECS_controller.get_max_sinkrate()));
    e.planned_ms = now_ms;
#endif
}

#endif  // AP_PATHCONTROL_ENABLED
