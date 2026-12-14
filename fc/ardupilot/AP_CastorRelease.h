/*
  CASTOR payload rig release: fires the rig's solenoid latches from an RC switch or a MAVLink
  command. Two targets: RIG (the three cable latches, one output) and PAYLOAD (the centre latch).

  Each trigger gives one fixed pulse on that target's GPIO. Rules:
   - RC fires only on a switch move from low to high, with valid RC input, after the switch was
     seen low with valid RC input. A switch high at boot or when RC returns does nothing.
   - nothing fires from RC while RC input is not valid (failsafe)
   - optional RIG safety switch (RLS_SAFE_CH): when RC input is valid and this channel is not high,
     RIG release is refused from both RC and MAVLink; when RC is lost, MAVLink may still release RIG.
     Does not gate PAYLOAD.
   - each target fires once per boot (the latch is reset by hand on the ground)
   - outputs are low at all other times
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_CASTOR_RELEASE_ENABLED
#define AP_CASTOR_RELEASE_ENABLED 0
#endif

#if AP_CASTOR_RELEASE_ENABLED

#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

class AP_CastorRelease {
public:
    AP_CastorRelease();

    CLASS_NO_COPY(AP_CastorRelease);

    enum class Target : uint8_t { RIG = 0, PAYLOAD = 1, COUNT = 2 };

    // call at 50 Hz
    void update();

    // MAV_CMD_USER_1, param1: 1 = RIG, 2 = PAYLOAD
    MAV_RESULT handle_command(const mavlink_command_int_t &packet);

    static const struct AP_Param::GroupInfo var_info[];

private:
    enum class Source : uint8_t { RC, MAVLINK };
    bool fire(Target t, Source s);
    bool pin_ok(uint8_t pin) const;
    bool rig_safety_allows() const;

    AP_Int8  _enable;
    AP_Int8  _chan[2];
    AP_Int8  _pin[2];
    AP_Int16 _pulse_ms;
    AP_Int8  _safe_chan;

    struct {
        bool fired;          // fired since boot
        bool pulsing;
        uint32_t start_ms;
        bool ready;          // seen low with valid RC since the last high or RC loss
        uint8_t low_count;
        uint8_t high_count;
    } _st[2];

    bool _init_done;
    bool _pins_valid;
    uint32_t _last_warn_ms;
};

#endif  // AP_CASTOR_RELEASE_ENABLED
