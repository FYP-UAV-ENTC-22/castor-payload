#include "AP_CastorRelease.h"

#if AP_CASTOR_RELEASE_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <RC_Channel/RC_Channel.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

extern const AP_HAL::HAL& hal;

#define RLS_LOW_PWM      1300   // switch low below this
#define RLS_HIGH_PWM     1700   // switch high above this
#define RLS_LOW_SAMPLES  5      // 100 ms low at 50 Hz before a high may fire
#define RLS_HIGH_SAMPLES 3      // 60 ms high at 50 Hz to fire

static const char *const NAME[] = { "rig", "payload" };

const AP_Param::GroupInfo AP_CastorRelease::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Release enable
    // @Description: Enables the payload rig release outputs. 0: outputs held low, nothing fires.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_CastorRelease, _enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: RIG_CH
    // @DisplayName: Rig release RC channel
    // @Description: RC channel whose switch releases the rig (the three cable latches). 0: no RC trigger.
    // @Range: 0 16
    // @User: Standard
    AP_GROUPINFO("RIG_CH", 2, AP_CastorRelease, _chan[0], 8),

    // @Param: PLD_CH
    // @DisplayName: Payload release RC channel
    // @Description: RC channel whose switch releases the payload (the centre latch). 0: no RC trigger.
    // @Range: 0 16
    // @User: Standard
    AP_GROUPINFO("PLD_CH", 3, AP_CastorRelease, _chan[1], 9),

    // @Param: RIG_PIN
    // @DisplayName: Rig release GPIO
    // @Description: GPIO driving the rig latches' FETs. Its SERVOx_FUNCTION must be -1 (GPIO).
    // @User: Advanced
    AP_GROUPINFO("RIG_PIN", 4, AP_CastorRelease, _pin[0], 54),

    // @Param: PLD_PIN
    // @DisplayName: Payload release GPIO
    // @Description: GPIO driving the payload latch's FET. Its SERVOx_FUNCTION must be -1 (GPIO).
    // @User: Advanced
    AP_GROUPINFO("PLD_PIN", 5, AP_CastorRelease, _pin[1], 55),

    // @Param: PULSE
    // @DisplayName: Release pulse length
    // @Description: How long a solenoid is powered for one release.
    // @Units: ms
    // @Range: 50 2000
    // @User: Standard
    AP_GROUPINFO("PULSE", 6, AP_CastorRelease, _pulse_ms, 300),

    // @Param: SAFE_CH
    // @DisplayName: Rig release safety RC channel
    // @Description: RC channel for rig safety switch. When RC is valid and this channel is not high, rig release is blocked from both RC and MAVLink. When RC is lost, MAVLink may still release rig. 0: disabled.
    // @Range: 0 16
    // @User: Standard
    AP_GROUPINFO("SAFE_CH", 7, AP_CastorRelease, _safe_chan, 7),

    AP_GROUPEND
};

AP_CastorRelease::AP_CastorRelease()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool AP_CastorRelease::pin_ok(uint8_t pin) const
{
    uint8_t servo_ch;
    // the pin must exist and its servo output must be set to GPIO, or ArduPilot may drive PWM on it
    return hal.gpio->valid_pin(pin) &&
           (!hal.gpio->pin_to_servo_channel(pin, servo_ch) || SRV_Channels::is_GPIO(servo_ch));
}

bool AP_CastorRelease::rig_safety_allows() const
{
    const int8_t ch = _safe_chan;
    if (ch < 1 || ch > NUM_RC_CHANNELS) {
        return true;    // safety switch disabled
    }
    if (!rc().has_valid_input()) {
        return true;    // RC lost: dashboard may still release rig (RC triggers blocked in update())
    }
    const RC_Channel *c = rc().channel(ch - 1);
    if (c == nullptr) {
        return false;
    }
    const uint16_t pwm = c->get_radio_in();
    return pwm > RLS_HIGH_PWM && pwm <= 2200;
}

void AP_CastorRelease::update()
{
    const uint32_t now = AP_HAL::millis();

    if (!_init_done) {
        _init_done = true;
        _pins_valid = pin_ok(_pin[0]) && pin_ok(_pin[1]) && _pin[0] != _pin[1];
        if (_pins_valid) {
            for (uint8_t i = 0; i < 2; i++) {
                hal.gpio->pinMode(_pin[i], HAL_GPIO_OUTPUT);
                hal.gpio->write(_pin[i], 0);
            }
        }
    }

    if (_enable == 1 && !_pins_valid && now - _last_warn_ms > 30000) {
        _last_warn_ms = now;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RLS: pins %d/%d not GPIO, release off", (int)_pin[0], (int)_pin[1]);
    }

    const bool rc_ok = rc().has_valid_input();
    const uint16_t pulse = constrain_int16(_pulse_ms, 50, 2000);

    for (uint8_t i = 0; i < 2; i++) {
        auto &s = _st[i];

        // end of a pulse
        if (s.pulsing && now - s.start_ms >= pulse) {
            s.pulsing = false;
            if (_pins_valid) {
                hal.gpio->write(_pin[i], 0);
            }
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RLS: %s pulse done (%u ms)", NAME[i], (unsigned)pulse);
        }
        if (_enable != 1 && _pins_valid && !s.pulsing) {
            hal.gpio->write(_pin[i], 0);
        }

        // RC switch: only with valid input; losing it means the switch must be seen low again
        const int8_t ch = _chan[i];
        RC_Channel *c = (ch >= 1 && ch <= NUM_RC_CHANNELS) ? rc().channel(ch - 1) : nullptr;
        if (c == nullptr || !rc_ok) {
            s.ready = false;
            s.low_count = s.high_count = 0;
            continue;
        }
        const uint16_t pwm = c->get_radio_in();
        if (pwm < 800 || pwm > 2200) {
            s.ready = false;
            s.low_count = s.high_count = 0;
        } else if (pwm < RLS_LOW_PWM) {
            s.high_count = 0;
            if (s.low_count < RLS_LOW_SAMPLES) {
                s.low_count++;
            } else {
                s.ready = true;
            }
        } else if (pwm > RLS_HIGH_PWM) {
            s.low_count = 0;
            if (s.high_count < RLS_HIGH_SAMPLES) {
                s.high_count++;
            }
            if (s.high_count >= RLS_HIGH_SAMPLES && s.ready) {
                s.ready = false;   // one fire per low->high move
                fire((Target)i, Source::RC);
            }
        } else {
            s.low_count = s.high_count = 0;
        }
    }
}

bool AP_CastorRelease::fire(Target t, Source src)
{
    const uint8_t i = (uint8_t)t;
    const char *by = src == Source::RC ? "RC" : "MAVLink";
    if (_enable != 1) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RLS: %s by %s refused, RLS_ENABLE=0", NAME[i], by);
        return false;
    }
    if (!_pins_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RLS: %s by %s refused, pins not GPIO", NAME[i], by);
        return false;
    }
    if (_st[i].fired) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RLS: %s by %s refused, already fired", NAME[i], by);
        return false;
    }
    if (t == Target::RIG && !rig_safety_allows()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RLS: rig by %s refused, safety low", by);
        return false;
    }
    _st[i].fired = true;
    _st[i].pulsing = true;
    _st[i].start_ms = AP_HAL::millis();
    hal.gpio->write(_pin[i], 1);
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "RLS: %s RELEASED by %s", NAME[i], by);
    return true;
}

MAV_RESULT AP_CastorRelease::handle_command(const mavlink_command_int_t &packet)
{
    const int target = (int)packet.param1;
    if (target != 1 && target != 2) {
        return MAV_RESULT_DENIED;
    }
    return fire(target == 1 ? Target::RIG : Target::PAYLOAD, Source::MAVLINK) ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
}

#endif  // AP_CASTOR_RELEASE_ENABLED
