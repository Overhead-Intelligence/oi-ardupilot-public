#include "Plane.h"

/*
  Hand-over between TECS and the energy controller (ENRG_ENABLE), and the
  height path over terrain that the energy controller flies.

  TECS keeps running all the time. It works out the throttle and pitch limits
  that both keep to, and it flies takeoffs, landings, transitions and
  inverted flight.
 */

#if AP_ENERGYCONTROL_ENABLED

// is this wing-borne cruise, where the energy controller can fly?
bool Plane::energy_control_allowed()
{
    if (!control_mode->does_auto_throttle() ||
        throttle_suppressed ||
        flight_stage != AP_FixedWing::FlightStage::NORMAL ||
        auto_state.idle_mode ||
        fly_inverted() ||
        aparm.throttle_cruise <= 1) {
        return false;
    }
#if AP_SCRIPTING_ENABLED
    if (nav_scripting_active()) {
        return false;
    }
#endif
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    if (mode_auto.in_pullup()) {
        return false;
    }
#endif
#if HAL_SOARING_ENABLED
    if (g2.soaring_controller.is_active()) {
        return false;
    }
#endif
#if HAL_QUADPLANE_ENABLED
    if (quadplane.should_disable_TECS() ||
        quadplane.in_vtol_mode() ||
        quadplane.in_assisted_flight() ||
        quadplane.in_frwd_transition()) {
        return false;
    }
#endif
    // TECS sets the limits, so it has to have run
    return energy_control.tecs_ran_ms != 0 &&
           AP_HAL::millis() - energy_control.tecs_ran_ms < 300;
}

/*
  run the energy controller, or hand back to TECS. Called at 50 Hz, after
  TECS_controller.update_50hz()
 */
void Plane::energy_control_update()
{
    const uint32_t now_ms = AP_HAL::millis();
    // without an airspeed sensor from the start, TECS flies
    const bool allowed = energy_control_allowed() && energy_controller.speed_known();

    if (!allowed || !energy_controller.enabled()) {
        if (energy_control.active) {
            // TECS has followed along, so it carries on from here
            energy_control.active = false;
            energy_control.planned_ms = 0;
        }
        if (!allowed) {
            energy_control.tecs_cruise_ms = 0;
        } else if (energy_control.tecs_cruise_ms == 0) {
            energy_control.tecs_cruise_ms = now_ms;
        }
        return;
    }

    const float ground_speed = MAX(ahrs.groundspeed(), 5.0f);
    float throttle = energy_controller.get_throttle_demand();
    if (!energy_control.active) {
        // carry on from where TECS is. Its throttle is the right trim only if it had settled
        const bool settled = energy_control.tecs_cruise_ms != 0 &&
                             now_ms - energy_control.tecs_cruise_ms > 15000 &&
                             fabsf(airspeed_error) < 2.0f &&
                             labs(calc_altitude_error_cm()) < 1000;
        energy_controller.reset(settled);
        throttle = TECS_controller.get_throttle_demand() * 0.01f;
        energy_control.active = true;
        energy_control.planned_ms = 0;
    }
    energy_control.tecs_cruise_ms = 0;

    const float dt = constrain_float((now_ms - energy_control.updated_ms) * 0.001f, 0.0f, 0.2f);
    energy_control.updated_ms = now_ms;
    if (energy_control.planned_ms != 0) {
        energy_control.distance += ground_speed * dt;
        if (now_ms - energy_control.planned_ms < 1000) {
            energy_controller.set_path(energy_control.path.at(energy_control.distance, ground_speed), energy_control.climb_needed);
        }
    }

    // what stabilize_pitch() adds to the pitch demand
    const float pitch_trim = g.pitch_trim + 0.01f * SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * g.kff_throttle_to_pitch;

    energy_controller.update(tecs_target_alt_cm * 0.01f, target_airspeed_cm * 0.01f, stall_prot.tecs_lf, throttle, radians(pitch_trim));
}

// home has moved up by this much
void Plane::energy_control_offset_altitude(float alt_offset)
{
    energy_controller.offset_altitude(alt_offset);
    energy_control.planned_ms = 0;
}

/*
  where the aircraft is going: this leg and, in a mission, the next one
 */
bool Plane::energy_control_get_track(EnergyTrack &track)
{
#if AP_TERRAIN_AVAILABLE
    track = {};
    track.height[0] = track.height[1] = track.height[2] = target_altitude.terrain_alt_cm * 0.01f;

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
        track.height[1] = track.height[2] = height;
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
    switch (cmd.id) {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_SPLINE_WAYPOINT:
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_LOITER_TIME:
    case MAV_CMD_NAV_LOITER_TURNS:
    case MAV_CMD_NAV_LOITER_TO_ALT:
        break;
    default:
        return true;
    }
    Location loc = cmd.content.location;
    if (loc.lat == 0 && loc.lng == 0) {
        return true;
    }
    if (terrain_enabled_in_current_mode() && !loc.change_alt_frame(Location::AltFrame::ABOVE_TERRAIN)) {
        return true;
    }
    if (!loc.terrain_alt || !loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN, height)) {
        return true;
    }
    const Vector2f next = next_WP_loc.get_distance_NE(loc);
    if (next.length() < 1.0f) {
        return true;
    }
    track.next_length = next.length();
    track.next_leg = next.normalized();
    track.height[2] = height;
#endif
    return true;
}

/*
  plan the height path over the terrain ahead. Called at 5 Hz
 */
void Plane::energy_control_plan()
{
#if AP_TERRAIN_AVAILABLE
    auto &e = energy_control;
    EnergyTrack track;
    if (!e.active ||
        !target_altitude.terrain_following ||
        g.terrain_lookahead <= 0 ||
        (control_mode == &mode_rtl && !rtl.done_climb &&
         (g2.rtl_climb_min > 0 || flight_option_enabled(FlightOptions::CLIMB_BEFORE_TURN))) ||
        !energy_control_get_track(track)) {
        // no plan here, or RTL first has to climb, which only the height
        // demand of TECS knows about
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
    speed = MAX(speed, 5.0f);
    if (e.planned_ms == 0) {
        e.speed = speed;
    }
    e.speed += (speed - e.speed) * 0.01f;       // over 20 s

    // height above home wanted at a distance ahead, and how much of it is
    // height above the ground
    const auto wanted = [&](float ahead, float &height, float &above) {
        const float on_leg = MIN(ahead, track.leg_left);
        const float blend = MAX(300.0f, 3.0f * track.to_line.length());
        Vector2f ne = track.leg * on_leg + track.to_line * MIN(ahead / blend, 1.0f);
        if (ahead <= track.leg_left) {
            above = linear_interpolate(track.height[0], track.height[1], on_leg, 0.0f, track.leg_left);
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
        height = ground + above - home_amsl;
        return true;
    };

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

    const uint32_t now_ms = MAX(AP_HAL::millis(), 1U);
    if (e.climb_needed > TECS_controller.get_max_climbrate()) {
        if (e.full_climb_ms == 0 || now_ms - e.full_climb_ms > 30000) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Full climb for the ground ahead");
        }
        e.full_climb_ms = now_ms;
    }

    e.path.plan(e.wanted, n, spacing, energy_controller.path_limits(e.speed));
    e.planned_ms = now_ms;
#endif
}

#endif  // AP_ENERGYCONTROL_ENABLED
