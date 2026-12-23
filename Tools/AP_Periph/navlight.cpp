/*
  OI-FLASH nav lights (Overhead-Intelligence/pcb-wingtip-led). One AP_Periph source for the W v1a
  board (OI-NavLight-W: white strobe) and the GW / RW v1b and v1c boards (OI-NavLight-2: white
  strobe and a steady colour nav light).

  WHAT THE LIGHT SHOWS, highest priority first
  1. Follow mode (boards that define AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT, W): while the flight
     controller keeps sending command 1 on that hardpoint, the LEDs follow LightsCommand light
     AP_PERIPH_NAVLIGHT_LIGHT_ID directly instead of strobing (a ship beacon's coded
     flash). Command 0, or none for AP_PERIPH_NAVLIGHT_FOLLOW_TIMEOUT_MS, ends it.
  2. The flight controller's light command: dronecan.protocol.FlexDebug ID AP_PERIPH_NAVLIGHT_CMD_ID
     from its lighting script (navlights.lua), used for AP_PERIPH_NAVLIGHT_TIMEOUT_MS
     after each one. Version 1, little-endian:
       u8 version, u8 strobe %, u8 colour %, u8 flags (0), u16 strobe period ms, u16 flash ms,
       u16 phase ms (where the flight controller's strobe period was when it built the message),
       u8 beat (the flight controller's strobe periods counted, mod 256)
  3. The vehicle state: ardupilot.indication.NotifyState, which ArduPilot broadcasts 20 times a
     second (CAN_Dx_UC_NTF_RT) without any script. Disarmed: strobe off, colour
     AP_PERIPH_NAVLIGHT_DISARM_COL_PCT. Armed and not flying: strobe AP_PERIPH_NAVLIGHT_ARMED_STB_PCT,
     colour AP_PERIPH_NAVLIGHT_ARMED_COL_PCT. Flying: both full.
  4. Nothing from the flight controller: the strobe at full and the colour light as its hardpoint
     set it (off from power-up), as the earlier firmware did.
  Hardpoint command 0 on AP_PERIPH_NAVLIGHT_HARDPOINT (strobe) or AP_PERIPH_NAVLIGHT_NAV_HARDPOINT
  (colour) turns that light off whatever the source.

  STROBE SYNC
  The strobe flashes on the board's own timer, so a CAN fault never stops it. The timer locks to
  the phase in the flight controller's light command; without one, to the light with the lowest
  node ID heard in the last AP_PERIPH_NAVLIGHT_TIMEOUT_MS (every light sends its phase in its status
  message); otherwise it runs free. All lights on a bus receive the same CAN frame at the same
  moment, so they flash together whatever the sender's timing jitter. A new reference, or an error
  over AP_PERIPH_NAVLIGHT_SNAP_MS, is taken at once; smaller errors are corrected a quarter at a time.

  BRIGHTNESS
  With AP_PERIPH_NAVLIGHT_PWM_CHAN the strobe enable is a PWM output (4 kHz) and the strobe flashes
  at the level asked for. The colour light (AP_PERIPH_NAVLIGHT_NAV_GPIO) runs a 100 Hz software PWM
  in 10 % steps from the 1 kHz timer thread.

  HEAT
  AP_PERIPH_NAVLIGHT_MCU_TEMP: the STM32L4's own sensor (ADC1 channel 17, corrected for the supply
  with VREFINT on channel 0 and the factory calibration); AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL: RT1 among
  the colour LEDs. Both are read at 10 Hz and filtered (time constant about 5 s). Heat only ever
  lowers what the source asks for.
  - Colour light: from 100 % at DERATE_START_C to DERATE_MIN_PCT at DERATE_FULL_C (RT1), and from
    MCU_DERATE_START_C to DERATE_MIN_PCT at MCU_DERATE_FULL_C. Never off for heat.
  - Strobe: from MCU_SHORT_C the flash is halved (not below AP_PERIPH_NAVLIGHT_SHORT_MIN_MS) until
    MCU_SHORT_RESUME_C; from MCU_SLOW_C it skips every other beat until MCU_RESUME_C. The eye
    integrates a flash over about 0.2 s, so a flash of half the length looks about 64 % as bright
    for half the heat; skipping beats keeps the flashes left in step with the other lights. Never
    dimmed or off for heat.
  - Follow mode (W): the LED energy is held to FOLLOW_DUTY_PCT on average in bursts of up to
    FOLLOW_BURST_MS, and the LEDs are held off from FOLLOW_HOT_C until FOLLOW_RESUME_C.
  If the MCU sensor reads implausible values, RT1 stands in for it.

  REPORTS, every AP_PERIPH_NAVLIGHT_REPORT_MS
  - uavcan.equipment.device.Temperature, device_id 100 x node ID + 1 (RT1) and + 2 (MCU);
  - the status, dronecan.protocol.FlexDebug ID AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID, version 2,
    little-endian (the first 8 bytes laid out as in version 1):
      u8 version, i16 RT1 0.1 C, i16 MCU 0.1 C (INT16_MIN: no reading), u8 colour % shown,
      u8 strobe flashes per minute (0: off), u8 flags, u8 strobe % shown, u8 source (0 none,
      1 light command, 2 vehicle state), u8 sync (0 free-running, 1 light command, 2 another
      light), u8 sync node, u16 strobe period ms, u16 flash ms shown, u16 phase ms, u8 beat,
      u8 vehicle state (bit 0 heard, 1 armed, 2 flying)
    flags: bit 0 colour on, 1 strobe slowed, 2 RT1 fault, 3 MCU sensor fault, 4 flash shortened,
    5 follow mode, 6 follow mode held off (duty cap or heat)
 */
#include "AP_Periph.h"

#ifdef AP_PERIPH_NAVLIGHT_GPIO

#include <dronecan_msgs.h>

#ifndef AP_PERIPH_NAVLIGHT_HARDPOINT
#define AP_PERIPH_NAVLIGHT_HARDPOINT 1
#endif
#ifndef AP_PERIPH_NAVLIGHT_PERIOD_MS
#define AP_PERIPH_NAVLIGHT_PERIOD_MS 1500
#endif
#ifndef AP_PERIPH_NAVLIGHT_ON_MS
#define AP_PERIPH_NAVLIGHT_ON_MS 150
#endif
#if defined(AP_PERIPH_NAVLIGHT_PWM_CHAN) && !defined(AP_PERIPH_NAVLIGHT_PWM_HZ)
#define AP_PERIPH_NAVLIGHT_PWM_HZ 4000
#endif
#ifndef AP_PERIPH_NAVLIGHT_REPORT_MS
#define AP_PERIPH_NAVLIGHT_REPORT_MS 1000
#endif
#ifndef AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID
#define AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID 60000
#endif
#ifndef AP_PERIPH_NAVLIGHT_CMD_ID
#define AP_PERIPH_NAVLIGHT_CMD_ID 60001
#endif
#ifndef AP_PERIPH_NAVLIGHT_TIMEOUT_MS
#define AP_PERIPH_NAVLIGHT_TIMEOUT_MS 3000
#endif
#ifndef AP_PERIPH_NAVLIGHT_DISARM_COL_PCT
#define AP_PERIPH_NAVLIGHT_DISARM_COL_PCT 10
#endif
#ifndef AP_PERIPH_NAVLIGHT_ARMED_STB_PCT
#define AP_PERIPH_NAVLIGHT_ARMED_STB_PCT 15
#endif
#ifndef AP_PERIPH_NAVLIGHT_ARMED_COL_PCT
#define AP_PERIPH_NAVLIGHT_ARMED_COL_PCT 30
#endif
#ifndef AP_PERIPH_NAVLIGHT_SNAP_MS
#define AP_PERIPH_NAVLIGHT_SNAP_MS 50
#endif
#ifndef AP_PERIPH_NAVLIGHT_SHORT_MIN_MS
#define AP_PERIPH_NAVLIGHT_SHORT_MIN_MS 50
#endif

// strobe periods accepted from a light command or another light's status
#define NAVLIGHT_PERIOD_MIN_MS 300U
#define NAVLIGHT_PERIOD_MAX_MS 10000U

// what sets the levels (navlight.source) and the strobe phase reference (navlight.sync)
#define NAVLIGHT_SRC_NONE       0
#define NAVLIGHT_SRC_COMMAND    1
#define NAVLIGHT_SRC_VEHICLE    2
#define NAVLIGHT_SYNC_FREE      0
#define NAVLIGHT_SYNC_COMMAND   1
#define NAVLIGHT_SYNC_LIGHT     2

// status flags
#define NAVLIGHT_FLAG_COLOUR_ON     (1U << 0)
#define NAVLIGHT_FLAG_STROBE_SLOW   (1U << 1)
#define NAVLIGHT_FLAG_RT1_FAULT     (1U << 2)
#define NAVLIGHT_FLAG_MCU_FAULT     (1U << 3)
#define NAVLIGHT_FLAG_STROBE_SHORT  (1U << 4)
#define NAVLIGHT_FLAG_FOLLOW        (1U << 5)
#define NAVLIGHT_FLAG_FOLLOW_HELD   (1U << 6)

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
#ifndef AP_PERIPH_NAVLIGHT_NAV_HARDPOINT
#define AP_PERIPH_NAVLIGHT_NAV_HARDPOINT 0
#endif
#ifndef AP_PERIPH_NAVLIGHT_DERATE_START_C
#define AP_PERIPH_NAVLIGHT_DERATE_START_C 70
#endif
#ifndef AP_PERIPH_NAVLIGHT_DERATE_FULL_C
#define AP_PERIPH_NAVLIGHT_DERATE_FULL_C 90
#endif
#ifndef AP_PERIPH_NAVLIGHT_DERATE_MIN_PCT
#define AP_PERIPH_NAVLIGHT_DERATE_MIN_PCT 30
#endif
#endif  // AP_PERIPH_NAVLIGHT_NAV_GPIO

#if defined(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL) && !defined(AP_PERIPH_NAVLIGHT_NAV_GPIO)
#error "RT1 (AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL) only dims the colour light (AP_PERIPH_NAVLIGHT_NAV_GPIO)"
#endif

#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
#ifndef AP_PERIPH_NAVLIGHT_TS_PIN
#define AP_PERIPH_NAVLIGHT_TS_PIN 253       // analog pin of ADC1 channel 17 (AP_PERIPH_NAVLIGHT_ADC_EXTRA_PINS)
#endif
#ifndef AP_PERIPH_NAVLIGHT_VREF_PIN
#define AP_PERIPH_NAVLIGHT_VREF_PIN 254     // analog pin of ADC1 channel 0
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_WARN_C
#define AP_PERIPH_NAVLIGHT_MCU_WARN_C 80
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_DERATE_START_C
#define AP_PERIPH_NAVLIGHT_MCU_DERATE_START_C 80
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_DERATE_FULL_C
#define AP_PERIPH_NAVLIGHT_MCU_DERATE_FULL_C 88
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_SHORT_C
#define AP_PERIPH_NAVLIGHT_MCU_SHORT_C 85
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_SHORT_RESUME_C
#define AP_PERIPH_NAVLIGHT_MCU_SHORT_RESUME_C 80
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_SLOW_C
#define AP_PERIPH_NAVLIGHT_MCU_SLOW_C 90
#endif
#ifndef AP_PERIPH_NAVLIGHT_MCU_RESUME_C
#define AP_PERIPH_NAVLIGHT_MCU_RESUME_C 85
#endif
#if !defined(STM32L431xx)
#error "the MCU temperature calibration addresses below are for the STM32L431"
#endif
// STM32L431 factory calibration (RM0394, DS11453), raw 12-bit readings taken at VDDA = 3.0 V
#define NAVLIGHT_TS_CAL1     (*(const volatile uint16_t *)0x1FFF75A8UL)   // temperature sensor at 30 C
#define NAVLIGHT_TS_CAL2     (*(const volatile uint16_t *)0x1FFF75CAUL)   // temperature sensor at 130 C
#define NAVLIGHT_VREFINT_CAL (*(const volatile uint16_t *)0x1FFF75AAUL)   // VREFINT
#endif  // AP_PERIPH_NAVLIGHT_MCU_TEMP

#ifdef AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT
#ifndef AP_PERIPH_NAVLIGHT_LIGHT_ID
#define AP_PERIPH_NAVLIGHT_LIGHT_ID 0
#endif
#ifndef AP_PERIPH_NAVLIGHT_FOLLOW_TIMEOUT_MS
#define AP_PERIPH_NAVLIGHT_FOLLOW_TIMEOUT_MS 3000
#endif
#ifndef AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT
#define AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT 30
#endif
#ifndef AP_PERIPH_NAVLIGHT_FOLLOW_BURST_MS
#define AP_PERIPH_NAVLIGHT_FOLLOW_BURST_MS 1500
#endif

static_assert(AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT > 0 && AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT < 100,
              "follow duty must be between 1 and 99 %");

// Energy credit of the follow-mode duty cap, in % x ms: it grows by the duty percentage every
// millisecond and the LEDs spend their brightness (0 to 100) per millisecond on, so a full store
// lasts one burst at full brightness.
static constexpr int32_t NAVLIGHT_CREDIT_MAX =
    int32_t(AP_PERIPH_NAVLIGHT_FOLLOW_BURST_MS) * (100 - AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT);
static constexpr uint32_t NAVLIGHT_CAP_MSG_MS = 10000;
#endif  // AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT

extern const AP_HAL::HAL &hal;

static uint16_t navlight_get_u16(const uint8_t *p)
{
    return uint16_t(p[0]) | uint16_t(uint16_t(p[1]) << 8);
}

static void navlight_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = uint8_t(v & 0xFFU);
    p[1] = uint8_t(v >> 8);
}

// drive the strobe's LED driver enable at 0 to 100 % brightness
static void navlight_output(uint8_t pct)
{
#ifdef AP_PERIPH_NAVLIGHT_PWM_CHAN
    // brushed mode: 1000 us is 0 % duty and 2000 us is 100 % (always high)
    hal.rcout->write(AP_PERIPH_NAVLIGHT_PWM_CHAN, 1000 + 10 * uint16_t(pct));
#else
    hal.gpio->write(AP_PERIPH_NAVLIGHT_GPIO, pct > 0 ? 1 : 0);
#endif
}

#if defined(AP_PERIPH_NAVLIGHT_MCU_TEMP) || defined(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL)
// one-pole low-pass of a 10 Hz reading, time constant about 5 s (the board heats over minutes, so the
// lag costs nothing and short wobbles do not move the limits); restarts after a bad reading
static void navlight_filter(float &state, bool &valid, bool ok, float sample)
{
    if (!ok) {
        valid = false;
        return;
    }
    state = valid ? state + 0.02f * (sample - state) : sample;
    valid = true;
}
#endif

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
// colour duty in percent: 100 up to start_c, falling linearly to DERATE_MIN_PCT at full_c, and
// DERATE_MIN_PCT from there up (never off)
static float navlight_derate(float temp_c, float start_c, float full_c)
{
    if (temp_c <= start_c) {
        return 100.0f;
    }
    if (temp_c >= full_c) {
        return AP_PERIPH_NAVLIGHT_DERATE_MIN_PCT;
    }
    return 100.0f - (temp_c - start_c) * (100.0f - AP_PERIPH_NAVLIGHT_DERATE_MIN_PCT) / (full_c - start_c);
}

// 10 % PWM step for a duty in percent. The step only moves when the duty is more than 7 % away
// from it (2 % past the halfway point), so a level sitting on a boundary cannot flicker the light
// between two steps.
static uint8_t navlight_tenths(float pct, uint8_t tenths)
{
    if (fabsf(pct - tenths * 10.0f) < 7.0f) {
        return tenths;
    }
    return uint8_t(constrain_float((pct + 5.0f) * 0.1f, 0.0f, 10.0f));
}
#endif  // AP_PERIPH_NAVLIGHT_NAV_GPIO

#ifdef AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL
// RT1 temperature from the NTC voltage (NTC to GND, 10k pull-up to 3.3 V, B25/50 = 3380 K);
// false for a missing (open) or shorted NTC
static bool navlight_ntc_temp(float volts, float &temp_c)
{
    const float vref = 3.3f;
    if (volts < 0.05f || volts > vref - 0.05f) {
        return false;
    }
    const float r_ntc = 10000.0f * volts / (vref - volts);
    temp_c = 1.0f / (1.0f / 298.15f + logf(r_ntc / 10000.0f) / 3380.0f) - 273.15f;
    return true;
}
#endif

#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
// MCU die temperature from the averaged ADC counts of the internal sensor (ts) and VREFINT (vref).
// The calibration was taken at VDDA = 3.0 V; ts * VREFINT_CAL / vref is the reading the sensor
// would give at 3.0 V, whatever the actual supply. False if anything is implausible.
static bool navlight_mcu_temp(float ts, float vref, float &temp_c)
{
    const float cal1 = NAVLIGHT_TS_CAL1;
    const float cal2 = NAVLIGHT_TS_CAL2;
    const float vrefint_cal = NAVLIGHT_VREFINT_CAL;
    if (cal1 < 500.0f || cal2 < cal1 + 100.0f || cal2 > 4000.0f ||
        vrefint_cal < 1000.0f || vrefint_cal > 2000.0f || vref < 1000.0f || ts < 100.0f) {
        return false;
    }
    temp_c = 30.0f + (130.0f - 30.0f) * (ts * vrefint_cal / vref - cal1) / (cal2 - cal1);
    return temp_c > -40.0f && temp_c < 150.0f;
}
#endif

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
// 1 kHz timer thread: 100 Hz software PWM in 10 % steps on the colour LED enable
void AP_Periph_FW::navlight_nav_timer()
{
    uint8_t pwm_step = navlight.pwm_phase + 1;
    if (pwm_step >= 10) {
        pwm_step = 0;
    }
    navlight.pwm_phase = pwm_step;
    const bool lit = navlight.nav_enabled && pwm_step < navlight.nav_duty_tenths;
    if (lit != navlight.nav_on) {
        navlight.nav_on = lit;
        hal.gpio->write(AP_PERIPH_NAVLIGHT_NAV_GPIO, lit ? 1 : 0);
    }
}
#endif

#if defined(AP_PERIPH_NAVLIGHT_MCU_TEMP) || defined(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL)
// 10 Hz: read the temperatures, set the colour light's heat limit and the strobe's heat steps
void AP_Periph_FW::navlight_thermal_update()
{
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    float limit_pct = 100.0f;
#endif

#ifdef AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL
    if (navlight.ntc == nullptr) {
        navlight.ntc = hal.analogin->channel(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL);
    }
    float rt1_c = 0;
    const bool rt1_ok = navlight.ntc != nullptr && navlight_ntc_temp(navlight.ntc->voltage_average(), rt1_c);
    navlight_filter(navlight.rt1_c, navlight.rt1_valid, rt1_ok, rt1_c);
    limit_pct = navlight.rt1_valid ? navlight_derate(navlight.rt1_c, AP_PERIPH_NAVLIGHT_DERATE_START_C, AP_PERIPH_NAVLIGHT_DERATE_FULL_C)
                                   : AP_PERIPH_NAVLIGHT_DERATE_MIN_PCT;
#endif

#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
    if (navlight.mcu_ts == nullptr) {
        navlight.mcu_ts = hal.analogin->channel(AP_PERIPH_NAVLIGHT_TS_PIN);
    }
    if (navlight.mcu_vref == nullptr) {
        navlight.mcu_vref = hal.analogin->channel(AP_PERIPH_NAVLIGHT_VREF_PIN);
    }
    float mcu_c = 0;
    const bool mcu_ok = navlight.mcu_ts != nullptr && navlight.mcu_vref != nullptr &&
                        navlight_mcu_temp(navlight.mcu_ts->read_average(), navlight.mcu_vref->read_average(), mcu_c);
    navlight_filter(navlight.mcu_c, navlight.mcu_valid, mcu_ok, mcu_c);

    // the temperature that protects the MCU, Y1 and J1: the MCU's own, or RT1 if the MCU sensor
    // reads implausibly (RT1 sits among the colour LEDs, so it errs hot)
    const char *hot_src = "MCU";
    float hot_c = navlight.mcu_c;
    bool have_hot = navlight.mcu_valid;
#ifdef AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL
    if (!have_hot && navlight.rt1_valid) {
        hot_src = "RT1";
        hot_c = navlight.rt1_c;
        have_hot = true;
    }
#endif
    if (have_hot) {
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
        limit_pct = MIN(limit_pct, navlight_derate(hot_c, AP_PERIPH_NAVLIGHT_MCU_DERATE_START_C, AP_PERIPH_NAVLIGHT_MCU_DERATE_FULL_C));
#endif
        if (!navlight.strobe_short && hot_c >= AP_PERIPH_NAVLIGHT_MCU_SHORT_C) {
            navlight.strobe_short = true;
            can_printf_severity(MAV_SEVERITY_WARNING, "NavLight %s %dC: strobe flash halved", hot_src, int(hot_c));
        } else if (navlight.strobe_short && hot_c <= AP_PERIPH_NAVLIGHT_MCU_SHORT_RESUME_C) {
            navlight.strobe_short = false;
            can_printf_severity(MAV_SEVERITY_INFO, "NavLight %s %dC: strobe flash back to full length", hot_src, int(hot_c));
        }
        if (!navlight.strobe_slow && hot_c >= AP_PERIPH_NAVLIGHT_MCU_SLOW_C) {
            navlight.strobe_slow = true;
            can_printf_severity(MAV_SEVERITY_WARNING, "NavLight %s %dC: strobe skips every other flash", hot_src, int(hot_c));
        } else if (navlight.strobe_slow && hot_c <= AP_PERIPH_NAVLIGHT_MCU_RESUME_C) {
            navlight.strobe_slow = false;
            can_printf_severity(MAV_SEVERITY_INFO, "NavLight %s %dC: strobe back to every flash", hot_src, int(hot_c));
        }
    }

#if defined(AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT) && defined(AP_PERIPH_NAVLIGHT_FOLLOW_HOT_C)
    if (!navlight.mcu_hot && navlight.mcu_valid && navlight.mcu_c >= AP_PERIPH_NAVLIGHT_FOLLOW_HOT_C) {
        navlight.mcu_hot = true;
        can_printf_severity(MAV_SEVERITY_WARNING, "NavLight MCU %dC: follow mode held off", int(navlight.mcu_c));
    } else if (navlight.mcu_hot && navlight.mcu_valid && navlight.mcu_c <= AP_PERIPH_NAVLIGHT_FOLLOW_RESUME_C) {
        navlight.mcu_hot = false;
        can_printf_severity(MAV_SEVERITY_INFO, "NavLight MCU %dC: follow mode back", int(navlight.mcu_c));
    }
#endif
#endif  // AP_PERIPH_NAVLIGHT_MCU_TEMP

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    navlight.colour_limit = limit_pct;
#endif
}
#endif  // AP_PERIPH_NAVLIGHT_MCU_TEMP || AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL

/*
  Lock the strobe timer to a reference: its strobe period, where it was in that period (phase_ms)
  when it built the message, its beat count, and when the message arrived here (rx_ms, the CAN
  receive time of its first frame). Every light on the bus gets the same frame at the same moment.
 */
void AP_Periph_FW::navlight_sync(uint8_t ref, uint8_t ref_node, uint16_t ref_period_ms, uint16_t ref_phase_ms,
                                 uint8_t ref_beat, uint32_t rx_ms)
{
    if (ref_period_ms < NAVLIGHT_PERIOD_MIN_MS || ref_period_ms > NAVLIGHT_PERIOD_MAX_MS || ref_phase_ms >= ref_period_ms) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    const uint32_t period = ref_period_ms;

    // the reference's period began ref_phase_ms before the frame arrived; move that start on to the
    // last one at or before now (the frame can wait in the receive queue)
    uint32_t start = rx_ms - ref_phase_ms;
    const uint32_t periods = (now - start) / period;
    start += periods * period;
    const uint8_t beat_now = uint8_t(ref_beat + periods);

    const bool same = navlight.sync == ref && navlight.sync_node == ref_node && navlight.period_ms == period;
    navlight.sync = ref;
    navlight.sync_node = ref_node;
    navlight.sync_ms = now;

    // error between the reference's period start and ours, wrapped into +-period/2
    int32_t err = int32_t(start - navlight.flash_start_ms) % int32_t(period);
    if (err > int32_t(period / 2)) {
        err -= int32_t(period);
    } else if (err < -int32_t(period / 2)) {
        err += int32_t(period);
    }
    if (!same || err > int32_t(AP_PERIPH_NAVLIGHT_SNAP_MS) || err < -int32_t(AP_PERIPH_NAVLIGHT_SNAP_MS)) {
        // a new reference, a new period or a large error: take the reference's timing at once
        navlight.period_ms = uint16_t(period);
        navlight.flash_start_ms = start;
        navlight.beat = beat_now;
        return;
    }

    // a quarter of the error each time, then our start of the period that holds now
    uint32_t ours = navlight.flash_start_ms + uint32_t(err / 4);
    while (int32_t(now - ours) >= int32_t(period)) {
        ours += period;
    }
    while (int32_t(now - ours) < 0) {
        ours -= period;
    }
    navlight.flash_start_ms = ours;
    // our period and the reference's can straddle a period boundary: count beats from the nearer one
    const int32_t lead = int32_t(ours - start);
    navlight.beat = uint8_t(beat_now + (lead > int32_t(period / 2) ? 1 : (lead < -int32_t(period / 2) ? -1 : 0)));
}

// once a second: the temperatures and the status message
void AP_Periph_FW::navlight_report()
{
    const uint8_t node_id = canardGetLocalNodeID(&dronecan.canard);
    if (node_id == CANARD_BROADCAST_NODE_ID) {
        return;     // no node ID from the flight controller yet
    }

#if defined(AP_PERIPH_NAVLIGHT_MCU_TEMP) || defined(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL)
    // uavcan.equipment.device.Temperature, one per sensor with a valid reading; the flight
    // controller's AP_TemperatureSensor DroneCAN backend matches TEMPn_MSG_ID to device_id
    auto send_temp = [this](uint16_t device_id, float temp_c, bool hot) {
        uavcan_equipment_device_Temperature pkt {};
        pkt.device_id = device_id;
        pkt.temperature = C_TO_KELVIN(temp_c);
        pkt.error_flags = hot ? UAVCAN_EQUIPMENT_DEVICE_TEMPERATURE_ERROR_FLAG_OVERHEATING : 0;
        uint8_t buffer[UAVCAN_EQUIPMENT_DEVICE_TEMPERATURE_MAX_SIZE];
        const uint16_t len = uavcan_equipment_device_Temperature_encode(&pkt, buffer, !canfdout());
        canard_broadcast(UAVCAN_EQUIPMENT_DEVICE_TEMPERATURE_SIGNATURE,
                         UAVCAN_EQUIPMENT_DEVICE_TEMPERATURE_ID,
                         CANARD_TRANSFER_PRIORITY_LOW,
                         buffer,
                         len);
    };
#endif

    int16_t rt1_dc = INT16_MIN;     // 0.1 C, INT16_MIN = no reading
    int16_t mcu_dc = INT16_MIN;
    uint8_t flags = 0;
#ifdef AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL
    if (navlight.rt1_valid) {
        send_temp(node_id * 100U + 1U, navlight.rt1_c, navlight.rt1_c > AP_PERIPH_NAVLIGHT_DERATE_START_C);
        rt1_dc = int16_t(lrintf(navlight.rt1_c * 10.0f));
    } else {
        flags |= NAVLIGHT_FLAG_RT1_FAULT;
    }
#endif
#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
    if (navlight.mcu_valid) {
        send_temp(node_id * 100U + 2U, navlight.mcu_c, navlight.mcu_c > AP_PERIPH_NAVLIGHT_MCU_WARN_C);
        mcu_dc = int16_t(lrintf(navlight.mcu_c * 10.0f));
    } else {
        flags |= NAVLIGHT_FLAG_MCU_FAULT;
    }
    if (navlight.strobe_slow) {
        flags |= NAVLIGHT_FLAG_STROBE_SLOW;
    }
    if (navlight.strobe_short) {
        flags |= NAVLIGHT_FLAG_STROBE_SHORT;
    }
#endif

    uint8_t colour_shown = 0;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    if (navlight.nav_enabled && navlight.nav_duty_tenths > 0) {
        flags |= NAVLIGHT_FLAG_COLOUR_ON;
        colour_shown = uint8_t(navlight.nav_duty_tenths * 10U);
    }
#endif

    bool following = false;
#ifdef AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT
    following = navlight.follow;
    if (navlight.follow) {
        flags |= NAVLIGHT_FLAG_FOLLOW;
    }
    if (navlight.follow_held) {
        flags |= NAVLIGHT_FLAG_FOLLOW_HELD;
    }
#endif

    const uint32_t now = AP_HAL::millis();
    const uint16_t period = navlight.period_ms > 0 ? navlight.period_ms : uint16_t(AP_PERIPH_NAVLIGHT_PERIOD_MS);
    const uint32_t since = now - navlight.flash_start_ms;
    const uint16_t phase = uint16_t(since < period ? since : period - 1U);
    uint8_t fpm = 0;
    if (!following && navlight.strobe_pct > 0) {
        bool slow = false;
#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
        slow = navlight.strobe_slow;
#endif
        fpm = uint8_t(MIN(60000U / period / (slow ? 2U : 1U), 255U));
    }
    uint8_t vehicle = 0;
    if (navlight.notify_ms != 0 && now - navlight.notify_ms <= AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
        vehicle = 1U | (navlight.armed ? 2U : 0U) | (navlight.flying ? 4U : 0U);
    }

    uint8_t payload[20];
    payload[0] = 2;
    navlight_put_u16(&payload[1], uint16_t(rt1_dc));
    navlight_put_u16(&payload[3], uint16_t(mcu_dc));
    payload[5] = colour_shown;
    payload[6] = fpm;
    payload[7] = flags;
    payload[8] = following ? 0 : navlight.strobe_pct;
    payload[9] = navlight.source;
    payload[10] = navlight.sync;
    payload[11] = navlight.sync_node;
    navlight_put_u16(&payload[12], period);
    navlight_put_u16(&payload[14], navlight.flash_ms);
    navlight_put_u16(&payload[16], phase);
    payload[18] = navlight.beat;
    payload[19] = vehicle;

    // static: the message struct carries a 255-byte array, too big for the main thread's stack
    static dronecan_protocol_FlexDebug fd;
    static uint8_t buffer[DRONECAN_PROTOCOL_FLEXDEBUG_MAX_SIZE];
    fd.id = AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID;
    fd.u8.len = sizeof(payload);
    memcpy(fd.u8.data, payload, sizeof(payload));
    const uint16_t len = dronecan_protocol_FlexDebug_encode(&fd, buffer, !canfdout());
    canard_broadcast(DRONECAN_PROTOCOL_FLEXDEBUG_SIGNATURE,
                     DRONECAN_PROTOCOL_FLEXDEBUG_ID,
                     CANARD_TRANSFER_PRIORITY_LOW,
                     buffer,
                     len);
}

void AP_Periph_FW::navlight_update()
{
    const uint32_t now = AP_HAL::millis();

    if (navlight.period_ms == 0) {
        navlight.period_ms = AP_PERIPH_NAVLIGHT_PERIOD_MS;
        navlight.flash_ms = AP_PERIPH_NAVLIGHT_ON_MS;
        navlight.flash_start_ms = now;
    }

#ifdef AP_PERIPH_NAVLIGHT_PWM_CHAN
    if (!navlight.pwm_started) {
        navlight.pwm_started = true;
        const uint32_t mask = 1U << AP_PERIPH_NAVLIGHT_PWM_CHAN;
        // AP_Periph only starts the PWM output driver for NeoPixel or RC output boards
        // (AP_Periph.cpp); without this the timer never runs and the LEDs stay dark.
        // RCOutput::init() returns at once if it has already run.
        hal.rcout->init();
        hal.rcout->set_output_mode(mask, AP_HAL::RCOutput::MODE_PWM_BRUSHED);
        hal.rcout->set_freq(mask, AP_PERIPH_NAVLIGHT_PWM_HZ);
        hal.rcout->force_safety_off();
        navlight_output(0);
        hal.rcout->enable_ch(AP_PERIPH_NAVLIGHT_PWM_CHAN);
    }
#endif

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    if (!navlight.timer_registered) {
        navlight.timer_registered = true;
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&AP_Periph_FW::navlight_nav_timer, void));
    }
#endif

#if defined(AP_PERIPH_NAVLIGHT_MCU_TEMP) || defined(AP_PERIPH_NAVLIGHT_NTC_ADC_CHANNEL)
    if (now - navlight.last_thermal_ms >= 100) {
        navlight.last_thermal_ms = now;
        navlight_thermal_update();
    }
#endif
    if (now - navlight.last_report_ms >= AP_PERIPH_NAVLIGHT_REPORT_MS) {
        navlight.last_report_ms = now;
        navlight_report();
    }

    // the levels and strobe timing the highest-priority source asks for, before heat limits
    uint8_t strobe_pct = 100;
    uint16_t period = AP_PERIPH_NAVLIGHT_PERIOD_MS;
    uint16_t flash = AP_PERIPH_NAVLIGHT_ON_MS;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    uint8_t colour_pct = navlight.nav_hp == 1 ? 100 : 0;
#endif
    if (navlight.cmd_ms != 0 && now - navlight.cmd_ms <= AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
        navlight.source = NAVLIGHT_SRC_COMMAND;
        strobe_pct = navlight.cmd_strobe_pct;
        period = navlight.cmd_period_ms;
        flash = navlight.cmd_flash_ms;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
        colour_pct = navlight.cmd_colour_pct;
#endif
    } else if (navlight.notify_ms != 0 && now - navlight.notify_ms <= AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
        navlight.source = NAVLIGHT_SRC_VEHICLE;
        if (!navlight.armed) {
            strobe_pct = 0;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
            colour_pct = AP_PERIPH_NAVLIGHT_DISARM_COL_PCT;
#endif
        } else if (!navlight.flying) {
            strobe_pct = AP_PERIPH_NAVLIGHT_ARMED_STB_PCT;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
            colour_pct = AP_PERIPH_NAVLIGHT_ARMED_COL_PCT;
#endif
        } else {
            strobe_pct = 100;
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
            colour_pct = 100;
#endif
        }
    } else {
        navlight.source = NAVLIGHT_SRC_NONE;
    }
    if (!navlight.enabled) {
        strobe_pct = 0;     // hardpoint command 0
    }
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    if (navlight.nav_hp == 0) {
        colour_pct = 0;     // hardpoint command 0
    }
#endif

    // strobe timer: a sync reference sets the period while it lasts, otherwise the source does
    if (navlight.sync != NAVLIGHT_SYNC_FREE && now - navlight.sync_ms > AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
        navlight.sync = NAVLIGHT_SYNC_FREE;
        navlight.sync_node = 0;
    }
    if (navlight.sync == NAVLIGHT_SYNC_FREE) {
        navlight.period_ms = period;
    }
    uint32_t since = now - navlight.flash_start_ms;
    if (since >= navlight.period_ms) {
        // the next period; after a long gap (or a period cut short) start again from now
        navlight.flash_start_ms = (since >= 2U * navlight.period_ms) ? now : navlight.flash_start_ms + navlight.period_ms;
        navlight.beat++;
        since = now - navlight.flash_start_ms;
    }

    // heat steps on the strobe: a shorter flash, then every other beat
    uint16_t flash_len = MIN(flash, uint16_t(navlight.period_ms - 1U));
    bool skip = false;
#ifdef AP_PERIPH_NAVLIGHT_MCU_TEMP
    if (navlight.strobe_short) {
        flash_len = MAX(uint16_t(flash_len / 2U), MIN(flash_len, uint16_t(AP_PERIPH_NAVLIGHT_SHORT_MIN_MS)));
    }
    skip = navlight.strobe_slow && (navlight.beat & 1U) != 0;
#endif
    navlight.strobe_pct = strobe_pct;
    navlight.flash_ms = flash_len;
    uint8_t out = (!skip && since < flash_len) ? strobe_pct : 0;

#ifdef AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT
    // a long gap between calls counts as at most 100 ms, so the credit never jumps
    const int32_t dt = int32_t(MIN(now - navlight.last_ms, 100U));
    navlight.last_ms = now;
    if (navlight.follow && (now - navlight.follow_ms) > AP_PERIPH_NAVLIGHT_FOLLOW_TIMEOUT_MS) {
        // the flight controller stopped asking for follow mode: back to the strobe
        navlight.follow = false;
    }
    if (navlight.follow) {
        // the LEDs were at navlight.out % for the last dt
        const int32_t credit = navlight.credit + dt * (AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT - int32_t(navlight.out));
        navlight.credit = constrain_int32(credit, 0, NAVLIGHT_CREDIT_MAX);
        if (navlight.credit == 0 && !navlight.capped) {
            navlight.capped = true;
            if (navlight.cap_msg_ms == 0 || now - navlight.cap_msg_ms >= NAVLIGHT_CAP_MSG_MS) {
                navlight.cap_msg_ms = now;
                can_printf("NavLight: follow duty above %u%%, LEDs held off", unsigned(AP_PERIPH_NAVLIGHT_FOLLOW_DUTY_PCT));
            }
        } else if (navlight.capped && navlight.credit >= NAVLIGHT_CREDIT_MAX / 4) {
            navlight.capped = false;
        }
        bool held = navlight.capped;
#if defined(AP_PERIPH_NAVLIGHT_MCU_TEMP) && defined(AP_PERIPH_NAVLIGHT_FOLLOW_HOT_C)
        held = held || navlight.mcu_hot;
#endif
        navlight.follow_held = held;
        out = held ? 0 : navlight.level;
    } else {
        navlight.credit = NAVLIGHT_CREDIT_MAX;
        navlight.capped = false;
        navlight.follow_held = false;
    }
#endif

#ifndef AP_PERIPH_NAVLIGHT_PWM_CHAN
    out = out > 0 ? 100 : 0;
#endif
    if (out != navlight.out) {
        navlight.out = out;
        navlight_output(out);
    }

#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    // the colour light: the lower of its level and the heat limit, in 10 % steps
    navlight.nav_enabled = colour_pct > 0;
    navlight.nav_duty_tenths = navlight_tenths(MIN(float(colour_pct), navlight.colour_limit), navlight.nav_duty_tenths);
#endif
}

void AP_Periph_FW::navlight_hardpoint(uint8_t hardpoint_id, uint16_t command)
{
    if (hardpoint_id == AP_PERIPH_NAVLIGHT_HARDPOINT) {
        navlight.enabled = (command != 0);
    }
#ifdef AP_PERIPH_NAVLIGHT_NAV_GPIO
    if (hardpoint_id == AP_PERIPH_NAVLIGHT_NAV_HARDPOINT) {
        navlight.nav_hp = command != 0 ? 1 : 0;
    }
#endif
#ifdef AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT
    if (hardpoint_id == AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT) {
        navlight.follow = (command != 0);
        navlight.follow_ms = AP_HAL::millis();
    }
#endif
}

/*
  dronecan.protocol.FlexDebug: the flight controller's light command (AP_PERIPH_NAVLIGHT_CMD_ID), or
  another light's status (AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID), whose strobe phase leads when there is no
  light command and that light has the lowest node ID heard.
 */
void AP_Periph_FW::navlight_flexdebug(CanardInstance* canard_instance, CanardRxTransfer* transfer)
{
    // static: the message struct carries a 255-byte array, too big for the stack
    static dronecan_protocol_FlexDebug fd;
    if (dronecan_protocol_FlexDebug_decode(transfer, &fd)) {
        return;
    }
    const uint8_t *msg_data = fd.u8.data;
    const uint32_t rx_ms = uint32_t(transfer->timestamp_usec / 1000U);
    const uint32_t now = AP_HAL::millis();

    if (fd.id == AP_PERIPH_NAVLIGHT_CMD_ID) {
        if (fd.u8.len < 11 || msg_data[0] != 1) {
            return;
        }
        const uint16_t cmd_period = navlight_get_u16(&msg_data[4]);
        const uint16_t cmd_flash = navlight_get_u16(&msg_data[6]);
        if (cmd_period < NAVLIGHT_PERIOD_MIN_MS || cmd_period > NAVLIGHT_PERIOD_MAX_MS || cmd_flash >= cmd_period) {
            return;
        }
        navlight.cmd_strobe_pct = MIN(msg_data[1], uint8_t(100));
        navlight.cmd_colour_pct = MIN(msg_data[2], uint8_t(100));
        navlight.cmd_period_ms = cmd_period;
        navlight.cmd_flash_ms = cmd_flash;
        navlight.cmd_ms = now;
        navlight_sync(NAVLIGHT_SYNC_COMMAND, transfer->source_node_id, cmd_period, navlight_get_u16(&msg_data[8]),
                      msg_data[10], rx_ms);
        return;
    }

    if (fd.id == AP_PERIPH_NAVLIGHT_FLEXDEBUG_ID) {
        if (fd.u8.len < 19 || msg_data[0] < 2) {
            return;
        }
        const uint8_t other = transfer->source_node_id;
        const uint8_t own = canardGetLocalNodeID(&dronecan.canard);
        if (own == CANARD_BROADCAST_NODE_ID || other >= own) {
            return;     // only a light with a lower node ID leads
        }
        if (navlight.leader_node != 0 && other > navlight.leader_node && now - navlight.leader_ms <= AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
            return;     // a light with an even lower node ID leads
        }
        navlight.leader_node = other;
        navlight.leader_ms = now;
        if (navlight.cmd_ms != 0 && now - navlight.cmd_ms <= AP_PERIPH_NAVLIGHT_TIMEOUT_MS) {
            return;     // the light command leads
        }
        navlight_sync(NAVLIGHT_SYNC_LIGHT, other, navlight_get_u16(&msg_data[12]), navlight_get_u16(&msg_data[16]),
                      msg_data[18], rx_ms);
    }
}

#if !AP_PERIPH_NOTIFY_ENABLED
// ardupilot.indication.NotifyState from the flight controller: armed and flying
void AP_Periph_FW::navlight_notify_state(CanardInstance* canard_instance, CanardRxTransfer* transfer)
{
    // static: the message struct carries a 255-byte array, too big for the stack
    static ardupilot_indication_NotifyState msg;
    if (ardupilot_indication_NotifyState_decode(transfer, &msg)) {
        return;
    }
    navlight.armed = (msg.vehicle_state & (1ULL << ARDUPILOT_INDICATION_NOTIFYSTATE_VEHICLE_STATE_ARMED)) != 0;
    navlight.flying = (msg.vehicle_state & (1ULL << ARDUPILOT_INDICATION_NOTIFYSTATE_VEHICLE_STATE_FLYING)) != 0;
    navlight.notify_ms = AP_HAL::millis();
}
#endif

#ifdef AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT
/*
  uavcan.equipment.indication.LightsCommand: remember our light's level, the brightest of its
  red, green and blue in % (RGB565, so red and blue have 5 bits and green 6). ArduPilot's
  DroneCAN notify LED sends light 0 and only when its colour changes, so the last command is the
  current one; it drives the LEDs only in follow mode. Without PWM any level above 0 is full on.
 */
void AP_Periph_FW::navlight_lightscommand(CanardInstance* canard_instance, CanardRxTransfer* transfer)
{
    uavcan_equipment_indication_LightsCommand req;
    if (uavcan_equipment_indication_LightsCommand_decode(transfer, &req)) {
        return;
    }
    for (uint8_t i = 0; i < req.commands.len; i++) {
        const uavcan_equipment_indication_SingleLightCommand &cmd = req.commands.data[i];
        if (cmd.light_id != AP_PERIPH_NAVLIGHT_LIGHT_ID) {
            continue;
        }
        const uint16_t red_pct = cmd.color.red * 100U / 31U;
        const uint16_t green_pct = cmd.color.green * 100U / 63U;
        const uint16_t blue_pct = cmd.color.blue * 100U / 31U;
        uint16_t level = MAX(red_pct, MAX(green_pct, blue_pct));
#ifndef AP_PERIPH_NAVLIGHT_PWM_CHAN
        level = level > 0 ? 100 : 0;
#endif
        navlight.level = uint8_t(MIN(level, 100U));
    }
}
#endif  // AP_PERIPH_NAVLIGHT_FOLLOW_HARDPOINT

#endif  // AP_PERIPH_NAVLIGHT_GPIO
