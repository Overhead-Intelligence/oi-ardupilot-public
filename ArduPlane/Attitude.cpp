#include "Plane.h"

/*
  calculate speed scaling number for control surfaces. This is applied
  to PIDs to change the scaling of the PID with speed. At high speed
  we move the surfaces less, and at low speeds we move them more.
 */
float Plane::calc_speed_scaler(void)
{
    float aspeed, speed_scaler;
    if (ahrs.airspeed_EAS(aspeed)) {
        if (aspeed > auto_state.highest_airspeed && arming.is_armed_and_safety_off()) {
            auto_state.highest_airspeed = aspeed;
        }
        // ensure we have scaling over the full configured airspeed
        const float airspeed_min = MAX(aparm.airspeed_min, MIN_AIRSPEED_MIN);
        const float scale_min = MIN(0.5, g.scaling_speed / (2.0 * aparm.airspeed_max));
#if HAL_QUADPLANE_ENABLED
        float scale_max;
        if (quadplane.is_flying_vtol()) {
            // vtol aircraft can generate excessive large aero control surface deflections
            // during VTOL operation because the low airspeed can create large speed scaler
            // values at a flight condition where aero control surfaces have little influence.
            const float stall_airspeed_1g = is_positive(aparm.airspeed_stall)
                                            ? aparm.airspeed_stall : 0.7f * airspeed_min;
            scale_max = g.scaling_speed / stall_airspeed_1g;
        } else {
            // use the legacy scaling limit for FW flight
            scale_max = MAX(2.0, g.scaling_speed / (0.7 * airspeed_min));
        }
#else
        const float scale_max = MAX(2.0, g.scaling_speed / (0.7 * airspeed_min));
#endif
        if (aspeed > 0.0001f) {
            speed_scaler = g.scaling_speed / aspeed;
        } else {
            speed_scaler = scale_max;
        }
        speed_scaler = constrain_float(speed_scaler, scale_min, scale_max);

#if HAL_QUADPLANE_ENABLED
        if ((quadplane.in_vtol_mode() || quadplane.in_assisted_flight()) && arming.is_armed_and_safety_off()) {
            // when in VTOL modes limit surface movement at low speed to prevent instability
            float threshold = airspeed_min * 0.5;
            if (aspeed < threshold) {
                float new_scaler = linear_interpolate(0.001, g.scaling_speed / threshold, aspeed, 0, threshold);
                speed_scaler = MIN(speed_scaler, new_scaler);

                // we also decay the integrator to prevent an integrator from before
                // we were at low speed persistent at high speed
                rollController.decay_I();
                pitchController.decay_I();
                yawController.decay_I();
            }
        }
#endif
    } else if (arming.is_armed_and_safety_off()) {
        // scale assumed surface movement using throttle output
        float throttle_out = MAX(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle), 1);
        // we use a fixed value here as changing the trim throttle
        // value is often done at runtime - and changing that
        // shouldn't change the speed scaler here (it will change the
        // effective PID values)
        speed_scaler = sqrtf(AP_PLANE_TRIM_THROTTLE_DEFAULT / throttle_out);
        // This case is constrained tighter as we don't have real speed info
        speed_scaler = constrain_float(speed_scaler, 0.6f, 1.67f);
    } else {
        // no speed estimate and not armed, use a unit scaling
        speed_scaler = 1;
    }
    if (!plane.ahrs.using_airspeed_sensor()  && 
        (plane.flight_option_enabled(FlightOptions::SURPRESS_TKOFF_SCALING)) &&
        (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF)) { //scaling is suppressed during climb phase of automatic takeoffs with no airspeed sensor being used due to problems with inaccurate airspeed estimates
        return MIN(speed_scaler, 1.0f) ;
    }
    return speed_scaler;
}

/*
  return true if the current settings and mode should allow for stick mixing
 */
bool Plane::stick_mixing_enabled(void)
{
    if (!rc().has_valid_input()) {
        // never stick mix without valid RC
        return false;
    }
#if AP_FENCE_ENABLED
    const bool stickmixing = fence_stickmixing();
#else
    const bool stickmixing = true;
#endif
#if HAL_QUADPLANE_ENABLED
    if (control_mode == &mode_qrtl &&
        quadplane.poscontrol.get_state() >= QuadPlane::QPOS_POSITION1) {
        // user may be repositioning
        return false;
    }
    if (quadplane.in_vtol_land_poscontrol()) {
        // user may be repositioning
        return false;
    }
#endif
    if (control_mode->does_auto_throttle() && plane.control_mode->does_auto_navigation()) {
        // we're in an auto mode. Check the stick mixing flag
        if (g.stick_mixing != StickMixing::NONE &&
            g.stick_mixing != StickMixing::VTOL_YAW &&
            stickmixing) {
            return true;
        } else {
            return false;
        }
    }

    if (failsafe.rc_failsafe && g.fs_action_short == FS_ACTION_SHORT_FBWA) {
        // don't do stick mixing in FBWA glide mode
        return false;
    }

    // non-auto mode. Always do stick mixing
    return true;
}


/*
  this is the main roll stabilization function. It takes the
  previously set nav_roll calculates roll servo_out to try to
  stabilize the plane at the given roll
 */
void Plane::stabilize_roll()
{
    if (fly_inverted()) {
        // we want to fly upside down. We need to cope with wrap of
        // the roll_sensor interfering with wrap of nav_roll, which
        // would really confuse the PID code. The easiest way to
        // handle this is to ensure both go in the same direction from
        // zero
        nav_roll_cd += 18000;
        if (ahrs.roll_sensor < 0) nav_roll_cd -= 36000;
    }
    float roll_out = stabilize_roll_get_roll_out();

#if AP_PLANE_SYSTEMID_ENABLED
    const auto &systemid = plane.g2.systemid;
    if (systemid.is_running_fw()) {
        Vector3f offset;
        offset = systemid.get_output_offset();
        roll_out += offset.x * 100.0f;
    }
#endif 

    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, roll_out);
}

float Plane::stabilize_roll_get_roll_out()
{
    const float speed_scaler = get_speed_scaler();
#if HAL_QUADPLANE_ENABLED
    if (!quadplane.use_fw_attitude_controllers()) {
        // use the VTOL rate for control, to ensure consistency
        const auto &pid_info = quadplane.attitude_control->get_rate_roll_pid().get_pid_info();

        // scale FF to angle P
        if (quadplane.option_is_set(QuadPlane::Option::SCALE_FF_ANGLE_P)) {
            const float mc_angR = quadplane.attitude_control->get_angle_roll_p().kP()
                * quadplane.attitude_control->get_last_angle_P_scale().x;
            if (is_positive(mc_angR)) {
                rollController.set_ff_scale(MIN(1.0, 1.0 / (mc_angR * rollController.tau())));
            }
        }

        const float roll_out = rollController.get_rate_out(degrees(pid_info.target), speed_scaler);
        /* when slaving fixed wing control to VTOL control we need to decay the integrator to prevent
           opposing integrators balancing between the two controllers
        */
        rollController.decay_I();
        return roll_out;
    }
#endif

    bool disable_integrator = false;
    if (control_mode == &mode_stabilize && channel_roll->get_control_in() != 0) {
        disable_integrator = true;
    }
    return rollController.get_servo_out(nav_roll_cd - ahrs.roll_sensor, speed_scaler, disable_integrator,
                                        ground_mode && !(plane.flight_option_enabled(FlightOptions::DISABLE_GROUND_PID_SUPPRESSION)));
}

/*
  this is the main pitch stabilization function. It takes the
  previously set nav_pitch and calculates servo_out values to try to
  stabilize the plane at the given attitude.
 */
void Plane::stabilize_pitch()
{
    int8_t force_elevator = takeoff_tail_hold();
    if (force_elevator != 0) {
        // we are holding the tail down during takeoff. Just convert
        // from a percentage to a -4500..4500 centidegree angle
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 45*force_elevator);
        return;
    }

    float pitch_out = stabilize_pitch_get_pitch_out();

#if AP_PLANE_SYSTEMID_ENABLED
    const auto &systemid = plane.g2.systemid;
    if (systemid.is_running_fw()) {
        Vector3f offset;
        offset = systemid.get_output_offset();
        pitch_out += offset.y * 100.0f;
    }
#endif 

    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pitch_out);
}

float Plane::stabilize_pitch_get_pitch_out()
{
    const float speed_scaler = get_speed_scaler();
#if HAL_QUADPLANE_ENABLED
    if (!quadplane.use_fw_attitude_controllers()) {
        // use the VTOL rate for control, to ensure consistency
        const auto &pid_info = quadplane.attitude_control->get_rate_pitch_pid().get_pid_info();

        // scale FF to angle P
        if (quadplane.option_is_set(QuadPlane::Option::SCALE_FF_ANGLE_P)) {
            const float mc_angP = quadplane.attitude_control->get_angle_pitch_p().kP()
                * quadplane.attitude_control->get_last_angle_P_scale().y;
            if (is_positive(mc_angP)) {
                pitchController.set_ff_scale(MIN(1.0, 1.0 / (mc_angP * pitchController.tau())));
            }
        }

        const int32_t pitch_out = pitchController.get_rate_out(degrees(pid_info.target), speed_scaler);
        /* when slaving fixed wing control to VTOL control we need to decay the integrator to prevent
           opposing integrators balancing between the two controllers
        */
        pitchController.decay_I();
        return pitch_out;
    }
#endif
    // if LANDING_FLARE RCx_OPTION switch is set and in FW mode, manual throttle,throttle idle then set pitch to LAND_PITCH_DEG if flight option FORCE_FLARE_ATTITUDE is set
#if HAL_QUADPLANE_ENABLED
    const bool quadplane_in_frwd_transition = quadplane.in_frwd_transition();
#else
    const bool quadplane_in_frwd_transition = false;
#endif

    int32_t demanded_pitch = nav_pitch_cd + int32_t(g.pitch_trim * 100.0) + SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * g.kff_throttle_to_pitch;
    bool disable_integrator = false;
    if (control_mode == &mode_stabilize && channel_pitch->get_control_in() != 0) {
        disable_integrator = true;
    }
    /* force landing pitch if:
       - flare switch high
       - throttle stick at zero thrust
       - in fixed wing non auto-throttle mode
    */
    if (!quadplane_in_frwd_transition &&
        !control_mode->is_vtol_mode() &&
        !control_mode->does_auto_throttle() &&
        flare_mode == FlareMode::ENABLED_PITCH_TARGET &&
        throttle_at_zero()) {
        demanded_pitch = landing.get_pitch_cd();
    }

    return pitchController.get_servo_out(demanded_pitch - ahrs.pitch_sensor, speed_scaler, disable_integrator,
                                         ground_mode && !(plane.flight_option_enabled(FlightOptions::DISABLE_GROUND_PID_SUPPRESSION)));
}

/*
  this gives the user control of the aircraft in stabilization modes, only used in Stabilize Mode
  to be moved to mode_stabilize.cpp in future
 */
void ModeStabilize::stabilize_stick_mixing_direct()
{
    if (!plane.stick_mixing_enabled()) {
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (!plane.quadplane.allow_stick_mixing()) {
        return;
    }
#endif
    float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
    aileron = plane.channel_roll->stick_mixing(aileron);
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);

    float elevator = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator);
    elevator = plane.channel_pitch->stick_mixing(elevator);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
}

/*
  this gives the user control of the aircraft in stabilization modes
  using FBW style controls
 */
void Plane::stabilize_stick_mixing_fbw()
{
    if (!stick_mixing_enabled() ||
        control_mode == &mode_acro ||
        control_mode == &mode_fbwa ||
        control_mode == &mode_autotune ||
        control_mode == &mode_fbwb ||
        control_mode == &mode_cruise ||
#if HAL_QUADPLANE_ENABLED
        control_mode == &mode_qstabilize ||
        control_mode == &mode_qhover ||
        control_mode == &mode_qloiter ||
        control_mode == &mode_qland ||
        control_mode == &mode_qacro ||
#if QAUTOTUNE_ENABLED
        control_mode == &mode_qautotune ||
#endif
        !quadplane.allow_stick_mixing() ||
#endif  // HAL_QUADPLANE_ENABLED
        control_mode == &mode_training) {
        return;
    }
    // do FBW style roll stick mixing. We don't treat it linearly however. For
    // inputs up to half the maximum, we use linear addition to the nav_roll.
    // Above that it goes non-linear and ends up as 2x the maximum, to ensure
    // that the user can direct the plane in any direction with stick mixing.
    float roll_input = channel_roll->norm_input_dz();
    if (roll_input > 0.5f) {
        roll_input = (3*roll_input - 1);
    } else if (roll_input < -0.5f) {
        roll_input = (3*roll_input + 1);
    }
    nav_roll_cd += roll_input * roll_limit_cd;
    nav_roll_cd = constrain_int32(nav_roll_cd, -roll_limit_cd, roll_limit_cd);

    if (plane.g.stick_mixing == StickMixing::FBW_NO_PITCH) {
        return;
    }
    if ((control_mode == &mode_loiter) && (plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL))) {
        // loiter is using altitude control based on the pitch stick, don't use it again here
        return;
    }

    // do FBW-A style pitch stick mixing. Use the same non-linear approach as
    // roll, but based on the pitch range rather than the limits to ensure full
    // stick deflection can override either limit regardless of current
    // attitude.
    float pitch_input = channel_pitch->norm_input_dz();
    if (pitch_input > 0.5f) {
        pitch_input = (3*pitch_input - 1);
    } else if (pitch_input < -0.5f) {
        pitch_input = (3*pitch_input + 1);
    }
    if (fly_inverted()) {
        pitch_input = -pitch_input;
    }
    const float pitch_range = aparm.pitch_limit_max.get() - pitch_limit_min;
    nav_pitch_cd += pitch_input * (pitch_range / 2.0f) * 100;
    nav_pitch_cd = constrain_int32(nav_pitch_cd, pitch_limit_min*100, aparm.pitch_limit_max.get()*100);
}


/*
  stabilize the yaw axis. There are 3 modes of operation:

    - hold a specific heading with ground steering
    - rate controlled with ground steering
    - yaw control for coordinated flight    
 */
void Plane::stabilize_yaw()
{
    bool ground_steering = false;
    if (landing.is_flaring()) {
        // in flaring then enable ground steering
        ground_steering = true;
    } else {
        // otherwise use ground steering when no input control and we
        // are below the GROUND_STEER_ALT
        ground_steering = (channel_roll->get_control_in() == 0 && 
                                            fabsf(relative_altitude) < g.ground_steer_alt);
        if (!landing.is_ground_steering_allowed()) {
            // don't use ground steering on landing approach
            ground_steering = false;
        }
    }


    /*
      first calculate steering for a nose or tail
      wheel. We use "course hold" mode for the rudder when either performing
      a flare (when the wings are held level) or when in course hold in
      FBWA mode (when we are below GROUND_STEER_ALT)
     */
    float steering_output = 0.0;
    if (landing.is_flaring() ||
        (steer_state.hold_course_cd != -1 && ground_steering)) {
        steering_output = calc_nav_yaw_course();
    } else if (ground_steering) {
        steering_output = calc_nav_yaw_ground();
    }

    /*
      now calculate rudder for the rudder
     */
    const float rudder_output = calc_nav_yaw_coordinated();

    if (!ground_steering) {
        // Not doing ground steering, output rudder on steering channel
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, rudder_output);

    } else if (!SRV_Channels::function_assigned(SRV_Channel::k_steering)) {
        // Ground steering active but no steering output configured, output steering on rudder channel
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, steering_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, steering_output);

    } else {
        // Ground steering with both steering and rudder channels
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, steering_output);
    }

#if HAL_QUADPLANE_ENABLED
    // possibly recover from a spin
    quadplane.assist.output_spin_recovery();
#endif
}

/*
  main stabilization function for all 3 axes
 */
void Plane::stabilize()
{
    uint32_t now = AP_HAL::millis();
#if HAL_QUADPLANE_ENABLED
    if (quadplane.available()) {
        quadplane.transition->set_FW_roll_pitch(nav_pitch_cd, nav_roll_cd);
    }

    // the fixed wing autotune learns how the aircraft responds to
    // its control surfaces, so hold it while the VTOL motors help:
    // their thrust and vibration look like an oscillation and cut gains
    const bool vtol_motors_helping = quadplane.in_assisted_flight() || quadplane.in_vtol_mode();
    rollController.autotune_set_paused(vtol_motors_helping);
    pitchController.autotune_set_paused(vtol_motors_helping);
    yawController.autotune_set_paused(vtol_motors_helping);
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    if (plane.g2.systemid.is_running_fw()) {
        plane.g2.systemid.fw_update();
    }
#endif

    if (now - last_stabilize_ms > 2000) {
        // if we haven't run the rate controllers for 2 seconds then reset
        control_mode->reset_controllers();
    }
    last_stabilize_ms = now;

    if (control_mode == &mode_training ||
            control_mode == &mode_manual) {
        plane.control_mode->run();
#if AP_SCRIPTING_ENABLED
    } else if (nav_scripting_active()) {
        // scripting is in control of roll and pitch rates and throttle
        const float speed_scaler = get_speed_scaler();
        const float aileron = rollController.get_rate_out(nav_scripting.roll_rate_dps, speed_scaler);
        const float elevator = pitchController.get_rate_out(nav_scripting.pitch_rate_dps, speed_scaler);
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
        float rudder = 0;
        if (yawController.rate_control_enabled()) {
            rudder = nav_scripting.rudder_offset_pct * 45;
            if (nav_scripting.run_yaw_rate_controller) {
                rudder += yawController.get_rate_out(nav_scripting.yaw_rate_dps, speed_scaler, false);
            } else {
                yawController.reset_I();
            }
        }
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, rudder);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.nav_scripting.throttle_pct);
#endif
    } else {
        plane.control_mode->run();
    }

    /*
      see if we should zero the attitude controller integrators. 
     */
    if (is_zero(get_throttle_input()) &&
        fabsf(relative_altitude) < 5.0f && 
        fabsf(barometer.get_climb_rate()) < 0.5f &&
        ahrs.groundspeed() < 3) {
        // we are low, with no climb rate, and zero throttle, and very
        // low ground speed. Zero the attitude controller
        // integrators. This prevents integrator buildup pre-takeoff.
        rollController.reset_I();
        pitchController.reset_I();
        yawController.reset_I();

        // if moving very slowly also zero the steering integrator
        if (ahrs.groundspeed() < 1) {
            steerController.reset_I();            
        }
    }
}


/*
 * Set the throttle output.
 * This is called by TECS-enabled flight modes, e.g. AUTO, GUIDED, etc.
*/
void Plane::calc_throttle()
{
    if (aparm.throttle_cruise <= 1) {
        // user has asked for zero throttle - this may be done by a
        // mission which wants to turn off the engine for a parachute
        // landing
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        return;
    }

    // Read the TECS throttle output and set it to the throttle channel.
    float commanded_throttle = TECS_controller.get_throttle_demand();
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, commanded_throttle);
}

/*****************************************
* Calculate desired roll/pitch/yaw angles (in medium freq loop)
*****************************************/

/*
  calculate yaw control for coordinated flight
 */
int16_t Plane::calc_nav_yaw_coordinated()
{
    const float speed_scaler = get_speed_scaler();
    bool disable_integrator = false;
    int16_t rudder_in = rudder_input();

    int16_t commanded_rudder;
    bool using_rate_controller = false;

    // Received an external msg that guides yaw within g2.guided_timeout?
    if (control_mode->is_guided_mode() &&
            plane.guided_state.last_forced_rpy_ms.z > 0 &&
            millis() - plane.guided_state.last_forced_rpy_ms.z < g2.guided_timeout*1000.0f) {
        commanded_rudder = plane.guided_state.forced_rpy_cd.z;
    } else if (autotuning && g.acro_yaw_rate > 0 && yawController.rate_control_enabled()) {
        // user is doing an AUTOTUNE with yaw rate control
        const float rudd_expo = rudder_in_expo(true);
        const float yaw_rate = (rudd_expo/SERVO_MAX) * g.acro_yaw_rate;
        // add in the coordinated turn yaw rate to make it easier to fly while tuning the yaw rate controller
        const float coordination_yaw_rate = degrees(GRAVITY_MSS * tanf(cd_to_rad(nav_roll_cd))/MAX(aparm.airspeed_min,smoothed_airspeed));
        commanded_rudder = yawController.get_rate_out(yaw_rate+coordination_yaw_rate,  speed_scaler, false);
        using_rate_controller = true;
    } else {
        if (control_mode == &mode_stabilize && rudder_in != 0) {
            disable_integrator = true;
        }

        commanded_rudder = yawController.get_servo_out(speed_scaler, disable_integrator);

        // add in rudder mixing from roll
        commanded_rudder += SRV_Channels::get_output_scaled(SRV_Channel::k_aileron) * g.kff_rudder_mix;
        commanded_rudder += rudder_in;
    }

    if (!using_rate_controller) {
        /*
          When not running the yaw rate controller, we need to reset the rate
        */
        yawController.reset_rate_PID();
    }

    return constrain_int16(commanded_rudder, -4500, 4500);
}

/*
  calculate yaw control for ground steering with specific course
 */
int16_t Plane::calc_nav_yaw_course(void)
{
    // holding a specific navigation course on the ground. Used in
    // auto-takeoff and landing
    int32_t bearing_error_cd = nav_controller->bearing_error_cd();
    int16_t steering = steerController.get_steering_out_angle_error(bearing_error_cd);
    if (stick_mixing_enabled()) {
        steering = channel_rudder->stick_mixing(steering);
    }
    return constrain_int16(steering, -4500, 4500);
}

/*
  calculate yaw control for ground steering
 */
int16_t Plane::calc_nav_yaw_ground(void)
{
    if (gps.ground_speed() < 1 && 
        is_zero(get_throttle_input()) &&
        flight_stage != AP_FixedWing::FlightStage::TAKEOFF &&
        flight_stage != AP_FixedWing::FlightStage::ABORT_LANDING) {
        // manual rudder control while still
        steer_state.locked_course = false;
        steer_state.locked_course_err = 0;
        return rudder_input();
    }

    // if we haven't been steering for 1s then clear locked course
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - steer_state.last_steer_ms > 1000) {
        steer_state.locked_course = false;
    }
    steer_state.last_steer_ms = now_ms;

    float steer_rate = (rudder_input()/4500.0f) * g.ground_steer_dps;
    if (flight_stage == AP_FixedWing::FlightStage::TAKEOFF ||
        flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
        steer_rate = 0;
    }
    if (!is_zero(steer_rate)) {
        // pilot is giving rudder input
        steer_state.locked_course = false;        
    } else if (!steer_state.locked_course) {
        // pilot has released the rudder stick or we are still - lock the course
        steer_state.locked_course = true;
        if (flight_stage != AP_FixedWing::FlightStage::TAKEOFF &&
            flight_stage != AP_FixedWing::FlightStage::ABORT_LANDING) {
            steer_state.locked_course_err = 0;
        }
    }

    int16_t steering;
    if (!steer_state.locked_course) {
        // use a rate controller at the pilot specified rate
        steering = steerController.get_steering_out_rate(steer_rate);
    } else {
        // use a error controller on the summed error
        int32_t yaw_error_cd = -degrees(steer_state.locked_course_err)*100;
        steering = steerController.get_steering_out_angle_error(yaw_error_cd);
    }
    return constrain_int16(steering, -4500, 4500);
}


/*
  calculate a new nav_pitch_cd from the speed height controller
 */
void Plane::calc_nav_pitch()
{
    int32_t commanded_pitch = TECS_controller.get_pitch_demand();
    nav_pitch_cd = constrain_int32(commanded_pitch, pitch_limit_min*100, aparm.pitch_limit_max.get()*100);
    apply_load_factor_pitch_limit();
}


/*
  calculate a new nav_roll_cd from the navigation controller
 */
void Plane::calc_nav_roll()
{
    int32_t commanded_roll = nav_controller->nav_roll_cd();
    nav_roll_cd = constrain_int32(commanded_roll, -roll_limit_cd, roll_limit_cd);
    update_load_factor();
}

/*
  adjust nav_pitch_cd for STAB_PITCH_DOWN_CD. This is used to make
  keeping up good airspeed in FBWA mode easier, as the plane will
  automatically pitch down a little when at low throttle. It makes
  FBWA landings without stalling much easier.
 */
void Plane::adjust_nav_pitch_throttle(void)
{
    int8_t throttle = throttle_percentage();
    if (throttle >= 0 && throttle < aparm.throttle_cruise && flight_stage != AP_FixedWing::FlightStage::VTOL) {
        float p = (aparm.throttle_cruise - throttle) / (float)aparm.throttle_cruise;
        nav_pitch_cd -= g.stab_pitch_down * 100.0f * p;
    }
}


/*
  calculate a new aerodynamic_load_factor
 */
void Plane::update_load_factor(void)
{
    float demanded_roll = fabsf(nav_roll_cd*0.01f);
    if (demanded_roll > 85) {
        // limit to 85 degrees to prevent numerical errors
        demanded_roll = 85;
    }

    // loadFactor = liftForce / gravityForce, where gravityForce = liftForce * cos(roll) on balanced horizontal turn
    aerodynamic_load_factor = 1.0f / cosf(radians(demanded_roll));
    stall_prot.commanded_lf = aerodynamic_load_factor;

    update_measured_load_factor();
    if (stall_prot.measured_valid && stall_option_enabled(0)) {
        // an accelerated stall happens at the load the wing carries, not at
        // the load the demanded bank implies: a bank overshoot or a pull-up
        // loads the wing beyond 1/cos(demanded roll). Use the larger of the two
        // to raise the minimum airspeed in TECS. Use the sustained load, so
        // rough air does not keep raising the speed demand
        aerodynamic_load_factor = MAX(aerodynamic_load_factor, stall_prot.sustained_lf);
    }

    /*
      gust margin (STALL_GUST_K): a gust changes the angle of attack in a
      few hundredths of a second, faster than any control loop, so in rough
      air the only protection is speed. Raise the minimum airspeed TECS holds
      by the measured bumpiness: AIRSPEED_STALL x sqrt(load + K x bumpiness),
      never above AIRSPEED_MAX. Only TECS gets it; the roll limits do not
     */
    const uint32_t now_ms = AP_HAL::millis();
    const float dt = (now_ms - stall_prot.last_tecs_ms) * 0.001f;
    stall_prot.last_tecs_ms = now_ms;
    stall_prot.tecs_lf = aerodynamic_load_factor;
    if (stall_prot.measured_valid && stall_option_enabled(0) && is_positive(aparm.airspeed_stall)) {
        const float vs = aparm.airspeed_stall;
        float lf = aerodynamic_load_factor;
        if (is_positive(g2.stall_gust_k)) {
            lf += g2.stall_gust_k * stall_prot.gust_size;
        }
        // the measured load and the gust margin never ask TECS for more than
        // AIRSPEED_MAX: TECS would raise its maximum to match (a hard
        // pull-out asked 38 m/s against 30). The demanded bank's part is as before
        const float lf_max = sq(float(aparm.airspeed_max.get()) / vs);
        lf = MIN(lf, MAX(lf_max, stall_prot.commanded_lf));
        /*
          give TECS a minimum airspeed that moves smoothly. TECS takes a rise
          in its minimum at once, past its own rate limit, and lets it down
          at its rate limit, so a minimum that jitters in rough air biases its
          speed-rate demand: it then carries extra speed and height. Up at
          0.5 m/s/s (under TECS's own limit), down at 0.1 m/s/s
         */
        const float v_target = vs * sqrtf(MAX(lf, 0.01f));
        if (dt <= 0 || dt > 0.5f || !is_positive(stall_prot.tecs_vmin)) {
            stall_prot.tecs_vmin = v_target;
        } else {
            stall_prot.tecs_vmin += constrain_float(v_target - stall_prot.tecs_vmin, -0.1f * dt, 0.5f * dt);
        }
        stall_prot.tecs_lf = sq(stall_prot.tecs_vmin / vs);
    } else if (is_positive(aparm.airspeed_stall)) {
        // follow along, so taking over later is smooth
        stall_prot.tecs_vmin = aparm.airspeed_stall * sqrtf(MAX(aerodynamic_load_factor, 0.01f));
    }

    if (!is_positive(aparm.airspeed_stall) && stall_prot.measured_valid && stall_option_enabled(0) && aparm.airspeed_min > 0) {
        // without AIRSPEED_STALL, TECS scales AIRSPEED_MIN by the load
        // factor: keep the measured load under AIRSPEED_MAX there too.
        // The demanded bank's part is as before
        const float lf_max = sq(float(aparm.airspeed_max.get()) / float(aparm.airspeed_min.get()));
        stall_prot.tecs_lf = MIN(aerodynamic_load_factor, MAX(lf_max, stall_prot.commanded_lf));
    }

    apply_load_factor_roll_limits();
}

bool Plane::stall_option_enabled(uint8_t bit) const
{
    return aparm.stall_prevention && (g2.stall_options.get() & (1U<<bit)) != 0;
}

/*
  update the measured load factor, from the body Z accelerometer, and
  decide whether it can be used for stall protection: only when the
  wing carries the aircraft
 */
void Plane::update_measured_load_factor(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    const float dt = (now_ms - stall_prot.last_update_ms) * 0.001f;
    stall_prot.last_update_ms = now_ms;

    if (now_ms - stall_prot.last_pitch_ms > 500) {
        // the pitch limit has not run for a while: FBWA, STABILIZE and other
        // modes that do not take their pitch from TECS, and the VTOL landing
        // approach, which takes it from TECS directly. Its cap and its
        // flags mean nothing now, in the log or on the way back
        stall_prot.pitch_cap_deg = 90;
        stall_prot.active &= ~14U;
    }

    // specific force along body Z: -1 g in level flight
    const float n_raw = constrain_float(-ahrs.get_accel().z / GRAVITY_MSS, -2.0f, 6.0f);
    if (dt <= 0 || dt > 0.5f) {
        // first call or the update was not called for a while: restart the filter
        stall_prot.measured_lf = n_raw;
        stall_prot.measured_lf_rate = 0;
        stall_prot.sustained_lf = n_raw;
        stall_prot.fast_lf = n_raw;
    } else {
        // 2 Hz low pass: fast enough to see a pull-up, slow enough to reject gust spikes
        const float prev = stall_prot.measured_lf;
        stall_prot.measured_lf += calc_lowpass_alpha_dt(dt, 2.0f) * (n_raw - stall_prot.measured_lf);
        const float rate = (stall_prot.measured_lf - prev) / dt;
        stall_prot.measured_lf_rate += calc_lowpass_alpha_dt(dt, 5.0f) * (rate - stall_prot.measured_lf_rate);
        // 0.5 Hz: a sustained turn or pull-up, not the gusts of rough air
        stall_prot.sustained_lf += calc_lowpass_alpha_dt(dt, 0.5f) * (n_raw - stall_prot.sustained_lf);
        // 4 Hz: keeps the gusts, drops vibration
        stall_prot.fast_lf += calc_lowpass_alpha_dt(dt, 4.0f) * (n_raw - stall_prot.fast_lf);
    }
    // a roll-in or a pitch transient can take the wing from a safe load to
    // the stall in a few tenths of a second, faster than the filter. For the
    // pitch limit, look 0.2 s ahead while the load rises
    stall_prot.predicted_lf = stall_prot.measured_lf + 0.2f * MAX(stall_prot.measured_lf_rate, 0.0f);

    bool valid = aparm.stall_prevention && (g2.stall_options.get() & 0x07) != 0 &&
                 is_flying() && !fly_inverted() &&
                 flight_stage != AP_FixedWing::FlightStage::TAKEOFF &&
                 flight_stage != AP_FixedWing::FlightStage::LAND &&
                 flight_stage != AP_FixedWing::FlightStage::VTOL;
#if HAL_QUADPLANE_ENABLED
    if (quadplane.available()) {
        // lift motors add body Z force that the wing does not carry
        if (quadplane.in_vtol_mode() || quadplane.in_assisted_flight() ||
            quadplane.in_frwd_transition() || quadplane.tailsitter.active() ||
            (quadplane.transition != nullptr && !quadplane.transition->complete())) {
            valid = false;
        }
    }
#endif
    if (valid && !stall_prot.measured_valid) {
        stall_prot.valid_since_ms = now_ms;
    }
    stall_prot.measured_valid = valid;

    /*
      bumpiness for the gust margin: the 0.5 to 4 Hz part of the load factor
      (the turn's own load is slower, vibration faster), as a running size
      that rises within 2 s and falls over 20 s, because rough air comes in
      patches. Counted only while the wing carries the aircraft, from 3 s
      after it starts to, so a transition's own load change is not counted;
      held otherwise
     */
    if (valid && now_ms - stall_prot.valid_since_ms > 3000 && dt > 0 && dt <= 0.5f) {
        const float jolt_sq = sq(stall_prot.fast_lf - stall_prot.sustained_lf);
        float size_sq = sq(stall_prot.gust_size);
        const float tau = jolt_sq > size_sq ? 2.0f : 20.0f;
        size_sq += (1.0f - expf(-dt / tau)) * (jolt_sq - size_sq);
        stall_prot.gust_size = sqrtf(MAX(size_sq, 0.0f));
    }
}

/*
  the equivalent airspeed used for the load the wing can take. A pitot
  can read low under load and in sideslip, so optionally raise it toward
  the EKF's wind-triangle airspeed, by at most STALL_ASPD_XC
 */
float Plane::stall_margin_airspeed(void) const
{
    float aspd = smoothed_airspeed;
    if (stall_option_enabled(3) && is_positive(g2.stall_aspd_xc) && ahrs.using_airspeed_sensor()) {
        Vector3f air_vec;
        if (ahrs.airspeed_vector_TAS(air_vec)) {
            const float eas = air_vec.length() / MAX(ahrs.get_EAS2TAS(), 0.1f);
            aspd = MAX(aspd, MIN(eas, aspd + g2.stall_aspd_xc));
        }
    }
    return aspd;
}

// time constant of the pitch cap's release once the load is under the allowed load, s
#define PITCH_CAP_RELEASE_TC 0.3f

// fastest the pitch cap comes back, deg/s
#define PITCH_CAP_RELEASE_RATE 15.0f

// no new pitch cap while the allowed load factor is above this
#define PITCH_CAP_MAX_LF 2.5f

// how far under its height the pitch cap may ask for a descent, m, and the
// time constant with which it levels off there, s
#define PITCH_CAP_DIP 7.0f
#define PITCH_CAP_DIP_TC 1.0f

// no such limit while the bank is, or just was, this far beyond its demand, deg
#define PITCH_CAP_DIP_BANK 6.0f

/*
  the lowest the pitch cap may go, relative to PTCH_TRIM_DEG like
  nav_pitch_cd.

  The cap is set from where the nose is, so in rough air each gust took it
  further down: the nose walked down to -10 degrees with the wing nowhere
  near the stall, and the aircraft dipped 10 to 17 m in light turbulence
  before TECS pulled it up again. So the cap may ask for less sink the
  further the aircraft is under its height, and from PITCH_CAP_DIP down for
  level flight at the lowest. Leaving room for a climb of 2 m/s there cost
  more stalls and saved no height. Stepping in earlier, with 8 m and 2 s,
  kept a light aircraft from picking up speed 3 m under its height, and it
  went on porpoising against the cap in calm air. This only holds the cap
  up: the pitch demand stays what TECS asks for, or less.

  The price is speed. The aircraft trades less height for it, so in rough
  air it stalls briefly more often.

  Not while the bank overshoots its demand. There the wing does carry too
  much, giving up height is what unloads it, and a stall costs far more
  height than the dip
 */
float Plane::stall_pitch_cap_floor(float dt)
{
    // let the demand fade, so that rolling out of a turn is not taken for an
    // overshoot, and the overshoot too, so that a bank that swings around
    // its demand counts as one all the time
    stall_prot.bank_demand_deg = MAX(fabsf(nav_roll_cd * 0.01f), stall_prot.bank_demand_deg - 20.0f * dt);
    stall_prot.bank_over_deg = MAX(fabsf(ahrs.get_roll_deg()) - stall_prot.bank_demand_deg,
                                   stall_prot.bank_over_deg - 5.0f * dt);
    if (stall_prot.bank_over_deg > PITCH_CAP_DIP_BANK) {
        return -90;
    }
    const float sink_rate = MAX((PITCH_CAP_DIP - TECS_controller.get_height_error()) / PITCH_CAP_DIP_TC, 0.0f);
    const float tas = MAX(stall_prot.airspeed * ahrs.get_EAS2TAS(), 1.0f);
    return -degrees(asinf(MIN(sink_rate / tas, 1.0f)));
}

/*
  with STALL_OPTIONS bit 2, stop the pitch demand from rising while the
  measured load (0.2 s ahead while it rises) is above the allowed load. The cap sits below the
  current pitch, by 20 degrees per g of excess load (at most 10 degrees),
  but no lower than stall_pitch_cap_floor(), and comes back gradually once
  the load is under the allowed load
 */
void Plane::apply_load_factor_pitch_limit(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    float dt = (now_ms - stall_prot.last_pitch_ms) * 0.001f;
    if (dt > 0.5f) {
        // not called for a while: a cap left from before means nothing now,
        // and the bank is not an overshoot of the new demand
        dt = 0;
        stall_prot.pitch_cap_deg = 90;
        stall_prot.bank_demand_deg = fabsf(ahrs.get_roll_deg());
        stall_prot.bank_over_deg = 0;
    }
    stall_prot.last_pitch_ms = now_ms;
    stall_prot.active &= ~14U;
    const float floor_deg = stall_pitch_cap_floor(dt);
    if (!stall_prot.measured_valid || !stall_option_enabled(2) || !is_positive(aparm.airspeed_stall)) {
        // the load the wing can take needs the stall speed: AIRSPEED_MIN is
        // normally well above it, and would hold the aircraft off AIRSPEED_MIN
        stall_prot.pitch_cap_deg = 90;
        return;
    }
    /*
      the cap tightens at once while the load (0.2 s ahead) is over the
      allowed load, and once it is not comes back to the pitch TECS asks for
      along a smooth curve (time constant PITCH_CAP_RELEASE_TC), at no more
      than PITCH_CAP_RELEASE_RATE. Released at once, it switched on and off
      about twice a second in rough air and the step kept the elevator busy;
      released faster, the nose came back up into the next stall while the
      bank was still overshooting.

      In rough air every gust pushes the cap down at once and it comes back
      slowly, so the nose sinks and the aircraft speeds up. That ends where
      the wing could carry PITCH_CAP_MAX_LF, about 1.7 times the stall
      speed: there is no new cap above it. Without this, a light aircraft in
      strong turbulence flew from 157 m into the ground in SITL.

      The same holds at AIRSPEED_MAX, which can be the lower of the two
      speeds (AIRSPEED_STALL 19.5, AIRSPEED_MAX 30: 2.5 g is at 32.3 m/s):
      there TECS needs the nose up to slow down, and the cap held the
      aircraft above AIRSPEED_MAX for a third of a flight in strong
      turbulence.

      A cap still on comes back no faster there either. Let go at once, 12 to
      15 m under the height, the nose came up 25 degrees within a second. In
      4 of 296 flights that pull stalled the wing at 30 to 34 m/s and cost
      74 to 116 m
     */
    const float demand_deg = nav_pitch_cd * 0.01f;
    const bool fast = stall_prot.allowed_lf > PITCH_CAP_MAX_LF ||
                      stall_prot.airspeed >= aparm.airspeed_max;
    const float excess = stall_prot.predicted_lf - stall_prot.allowed_lf;
    const bool overloaded = excess > 0 && !fast;
    float target_deg = 90;
    if (overloaded) {
        // nav_pitch_cd is relative to PTCH_TRIM_DEG
        target_deg = ahrs.get_pitch_deg() - g.pitch_trim - MIN(20.0f * excess, 10.0f);
        if (target_deg < floor_deg) {
            target_deg = floor_deg;
            stall_prot.active |= 8U;
        }
    }
    if (target_deg < stall_prot.pitch_cap_deg) {
        stall_prot.pitch_cap_deg = target_deg;
    } else if (stall_prot.pitch_cap_deg < 90) {
        // come back toward the cap still needed, or once the load is under
        // the allowed load toward the pitch TECS asks for
        const float goal_deg = overloaded ? target_deg : demand_deg;
        if (goal_deg > stall_prot.pitch_cap_deg) {
            const float step_deg = (goal_deg - stall_prot.pitch_cap_deg) * (1.0f - expf(-dt / PITCH_CAP_RELEASE_TC));
            stall_prot.pitch_cap_deg += MIN(step_deg, PITCH_CAP_RELEASE_RATE * dt);
        }
    }
    if (!overloaded && stall_prot.pitch_cap_deg >= demand_deg - 0.5f) {
        // no longer holding the demand down: released
        stall_prot.pitch_cap_deg = 90;
    }
    if (stall_prot.pitch_cap_deg >= 90) {
        return;
    }
    const float cap_deg = stall_prot.pitch_cap_deg;
    stall_prot.active |= 2U;
    if (stall_prot.measured_lf > stall_prot.allowed_lf) {
        // the load itself, not only its prediction, is over: tell TECS too,
        // so its height integrator stops asking for more pitch. Not on the
        // prediction alone: in rough air TECS sizes its integrator limit
        // from this limit, and brief caps would keep holding it low
        TECS_controller.set_pitch_max(cap_deg);
        stall_prot.active |= 4U;
    }
    nav_pitch_cd = MIN(nav_pitch_cd, int32_t(cap_deg * 100));
    nav_pitch_cd = MAX(nav_pitch_cd, int32_t(pitch_limit_min * 100));
}

/*
  limit nav_roll_cd to ensure that the load factor does not take us below the
  sustainable airspeed
 */
void Plane::apply_load_factor_roll_limits(void)
{
    stall_prot.active &= ~1U;
#if HAL_QUADPLANE_ENABLED
    if (quadplane.available() && quadplane.transition->set_FW_roll_limit(roll_limit_cd)) {
        nav_roll_cd = constrain_int32(nav_roll_cd, -roll_limit_cd, roll_limit_cd);
        return;
    }
#endif

    if (!aparm.stall_prevention) {
        // stall prevention is disabled
        return;
    }
    if (fly_inverted()) {
        // no roll limits when inverted
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.tailsitter.active()) {
        // no limits while hovering
        return;
    }
#endif

    float stall_airspeed_1g = is_positive(aparm.airspeed_stall)
                                  ? aparm.airspeed_stall
                                  : aparm.airspeed_min;

    float max_load_factor =
        sq(smoothed_airspeed / MAX(stall_airspeed_1g, 1));

    // allow limiting roll command down to wings-level when necessary if
    // airspeed is accurate and airspeed stall is set (implying low load factor
    // overhead)
    const bool enforce_full_roll_limit =
        flight_option_enabled(FlightOptions::ENABLE_FULL_AERO_LF_ROLL_LIMITS) &&
        ahrs.using_airspeed_sensor() && is_positive(aparm.airspeed_stall);

    const float level_roll_limit_deg = g.level_roll_limit;
    float lf_roll_limit_deg = aparm.roll_limit;
    if (max_load_factor <= 1) {
        if (enforce_full_roll_limit) {
            lf_roll_limit_deg = level_roll_limit_deg;
        } else {
            // 25° limit to ensure maneuverability if airspeed estimate is wrong
            lf_roll_limit_deg = 25;
        }
    } else if (max_load_factor < aerodynamic_load_factor) {
        // the demanded nav_roll would take us past the aerodynamic
        // load limit. Limit our roll to a bank angle that will keep
        // the load within what the airframe can handle.
        lf_roll_limit_deg = degrees(acosf(1.0f / max_load_factor));

        // unless enforcing full limits, allow at least 25 degrees of roll to
        // ensure the aircraft can be manoeuvered with a bad airspeed estimate.
        // At 25 degrees the load factor is 1.1 (10%)
        if (!enforce_full_roll_limit && lf_roll_limit_deg < 25) {
            lf_roll_limit_deg = 25;
        }

        // always allow at least the wings level threshold to prevent flyaways
        if (lf_roll_limit_deg < level_roll_limit_deg) {
            lf_roll_limit_deg = level_roll_limit_deg;
        }
    }

    /*
      dynamic roll limit (STALL_OPTIONS bit 1). The limit above holds the
      demanded bank under the load available at this airspeed, assuming the
      aircraft pulls only what the demanded bank needs. After a bank overshoot
      or a pull-up it pulls more: the ratio of the measured load to the
      demanded bank's load (excess) says how much more. Lower the bank limit
      so that the demanded bank's load, times that excess, stays under the
      allowed load. The limit drops at once and recovers at 20 deg/s, so it
      acts only near the stall and does not chatter. It uses the filtered
      load without lead, so a gust does not hold the bank down.

      It needs the pitch limit (bit 2) as well: with only the bank limited
      TECS goes on raising the nose, the airspeed drops, and the wing
      carries more load than without any limit.
     */
    const uint32_t now_ms = AP_HAL::millis();
    const float dt = constrain_float((now_ms - stall_prot.last_roll_ms) * 0.001f, 0, 0.5f);
    stall_prot.last_roll_ms = now_ms;
    stall_prot.airspeed = stall_margin_airspeed();
    stall_prot.available_lf = sq(stall_prot.airspeed / MAX(stall_airspeed_1g, 1));
    // allow at least the load of a 25 degree level turn, as above, so a pitot
    // reading low does not stop the aircraft turning; with full roll limits
    // enforced, allow at least 1 g
    const float allowed_floor = enforce_full_roll_limit ? 1.0f : 1.0f / cosf(radians(25));
    stall_prot.allowed_lf = MAX(stall_prot.available_lf / MAX(g2.stall_lf_margin.get(), 1.0f), allowed_floor);
    float dyn_limit_deg = 90;
    if (stall_prot.measured_valid && stall_option_enabled(1) && stall_option_enabled(2) && is_positive(aparm.airspeed_stall)) {
        const float excess = MAX(stall_prot.measured_lf / MAX(stall_prot.commanded_lf, 1.0f), 1.0f);
        const float ratio = excess / stall_prot.allowed_lf;
        if (ratio >= 1) {
            dyn_limit_deg = 0;
        } else {
            dyn_limit_deg = degrees(acosf(ratio));
        }
        // keep 25 degrees, as above, so the aircraft can still turn in rough
        // air and with a bad airspeed estimate; the pitch limit below does
        // the rest. With full roll limits enforced allow down to level
        dyn_limit_deg = MAX(dyn_limit_deg, enforce_full_roll_limit ? level_roll_limit_deg : 25.0f);
    }
    if (dyn_limit_deg < stall_prot.roll_limit_deg) {
        stall_prot.roll_limit_deg = dyn_limit_deg;
    } else {
        stall_prot.roll_limit_deg = MIN(stall_prot.roll_limit_deg + 20.0f * dt, dyn_limit_deg);
    }
    if (stall_prot.roll_limit_deg < lf_roll_limit_deg) {
        lf_roll_limit_deg = stall_prot.roll_limit_deg;
        stall_prot.active |= 1U;
    } else {
        stall_prot.active &= ~1U;
    }

    nav_roll_cd = constrain_int32(nav_roll_cd, -lf_roll_limit_deg * 100, lf_roll_limit_deg * 100);
    roll_limit_cd = MIN(roll_limit_cd, lf_roll_limit_deg * 100);
}
