# Payload flight controller: BNO055 compass, Reach M+ RTK, SiK telemetry

Status 2026-12-03. Hardware: iFlight BLITZ F745 (STM32F745, ArduCopter 4.6.2),
Bosch BNO055 on I2C1, Emlid Reach M+ on SERIAL4, SiK 915 MHz radio pair,
XIAO ESP32-S3 (B8:1F:3F:D8:CD:C4) used as a port validator.

Note this is a DIFFERENT XIAO from the payload router in `main/` (B8:1F:3F:D7:D3:34).

## Port map — every port validated before anything was wired to it

| Port | Pads | Peripheral | Settings |
|---|---|---|---|
| SERIAL1 | R1/T1 | payload ESP32 (`main/mavfc.c`) | MAVLink2, **921600** |
| SERIAL2 | R2/T2 | RC receiver | RCIN |
| SERIAL3 | R3/T3 | **RX PIN IS DEAD - DO NOT USE** | - |
| SERIAL4 | R4/T4 | Emlid Reach M+ | GPS (ERB), 115200 |
| SERIAL5 | R5/T5 | SiK telemetry radio | MAVLink2, 57600 |
| SERIAL6 | - | not broken out (ESC telemetry) | - |

**USART3's receive pin is faulty on this airframe's board.** T3 transmits fine, so
the FC->peripheral direction works and the fault hides: a SiK radio on R3/T3 showed
a solid green link LED and answered remote-AT queries over the air while no MAVLink
ever reached the autopilot. Moving the same wires to R4/T4, changing nothing else,
worked immediately. Multimeter continuity and a 3.38 V idle-high reading on the line
were both normal - the fault is inside the MCU pin or its pad.

Method that found it, and that should be repeated on the other airframes: flash
`esp32-link/` to a XIAO ESP32-S3, wire D6/GPIO43 -> FC Rx and D7/GPIO44 <- FC Tx,
and run `tools/sik/telem_test.py`. It reads a parameter through the link, which only
succeeds if BOTH directions work. Five minutes per port.

## BNO055 compass driver

ArduPilot ships no BNO055 backend, so the sensor was invisible to the FC. The driver
in `ardupilot/` adds one.

| Thing | Value |
|---|---|
| I2C address | 0x28 (COM3/ADR low). 0x29 also probed |
| Bus | I2C1 = ArduPilot bus 0, the SDA/SCL pads |
| Mode | MAGONLY (`OPR_MODE` 0x3D = 0x02) - raw magnetometer, internal fusion off |
| MAG_CONFIG | 0x1F = 30 Hz, High Accuracy, Normal power |
| Scale | 1 uT = 16 LSB, so milligauss = raw * 0.625. Verified against raw registers to ~1% |
| Registered as | `DEVTYPE_BNO055` 0x19, `DRIVER_BNO055` 23 |

**MAG_CONFIG must be written in CONFIGMODE.** Writing it from MAGONLY is silently
ignored and the register stays at its 0x0B reset default (10 Hz, Regular). The
datasheet's "can only be changed in sensor mode" note refers to the FUSION modes.
The driver reads the register back and fails `init()` on mismatch, which is how this
was found - without that check it would have run at 10 Hz with nothing to show for it.

ArduPilot 4.5+ renamed `GPS_TYPE` -> `GPS1_TYPE`; a lot of vendor documentation still
uses the old names, which silently do not exist.

## Emlid Reach M+ over ERB

Wiring, Reach S1 (the lower JST-GH) -> FC:

    S1 pin 1 GND -> GND      S1 pin 4 TX -> R4      S1 pin 5 RX -> T4      S1 pin 6 VCC -> 5V

Pins 2 (CTS) and 3 (RTS) unused. Reach UART is 3.3 V and 5 V tolerant.

**ERB had to be compiled in.** ArduPilot trims GPS backends on 1 MB boards, so
`AP_GPS_ERB` was absent from a stock BlitzF745 build and `GPS1_TYPE = 13` would never
have detected - silently, with no error. The hwdef line in the patch enables it, at a
cost of 1.4 kB of flash (64.9 kB still free). Verify after any rebuild:

    arm-none-eabi-nm -C build/BlitzF745/bin/arducopter | grep AP_GPS_ERB

Parameters (Reach as the only GPS): `GPS1_TYPE` 13, `SERIAL4_PROTOCOL` 5,
`SERIAL4_BAUD` 115, `GPS_INJECT_TO` 127, `GPS_AUTO_SWITCH` 1.

ArduPilot's auto-baud detected ERB at 115200, not the 57600 Emlid documents as the
default, so `SERIAL4_BAUD` was set to match. Set Emlid Flow's Correction input and
Position streaming 1 to **115200** on S1 (UART), format ERB, rate 5 Hz or higher.

Power: 4.75-5.5 V, 250 mA typical but **2 A peak**. Emlid recommends an external
supply rather than the FC's BEC. Never power it from the FC and its own USB at the
same time.

## SiK telemetry and the RTCM path

Pair of RFD SiK 2.0 on HM-TRP, firmware 78, CP2102 bridges. Both radios must carry
identical settings:

    S1 SERIAL_SPEED 57    S2 AIR_SPEED 64    S3 NETID 25    S4 TXPOWER 20
    S5 ECC 0              S6 MAVLINK 0       S8/S9 FREQ 915000-921000, 25 channels

`ECC 0` and `MAVLINK 0` (RawData) are Emlid's requirements for carrying RTCM - the
defaults delay or drop correction data. TXPOWER was found at **1** (about a
milliwatt, desk range only) and raised to 20.

Consequence: with `MAVLINK 0` the radio no longer injects `RADIO_STATUS`, so there is
no RSSI or link-quality reporting in the GCS. Set S6 back to 1 temporarily for a
range test.

Correction path, Emlid's documented route - the corrections ride the existing
telemetry link, the Reach needs no radio of its own:

    base Reach (TCP server :9000) -> Mission Planner "Inject GPS" (Ctrl-F)
      -> SiK radio -> SERIAL5 -> FC -> GPS_INJECT_TO=127 -> SERIAL4 -> Reach

"Inject GPS" is Mission Planner only.

**Entering AT command mode (`+++`) stops a radio forwarding data over the air.** A
link that looks dead right after configuration is usually a radio still sitting in
command mode - send `ATZ`. `RTI`/`RTI5` query the REMOTE radio over the air and are
the fastest way to tell a radio fault from an FC-wiring fault.

## Applying the ArduPilot changes

    cd <ardupilot>                      # tag Copter-4.6.2
    cp .../fc/ardupilot/AP_Compass_BNO055.{cpp,h} libraries/AP_Compass/
    git apply .../fc/ardupilot/bno055-and-erb-registration.patch
    mkdir libraries/AP_CastorRelease
    cp .../fc/ardupilot/AP_CastorRelease.{cpp,h} libraries/AP_CastorRelease/
    git apply .../fc/ardupilot/castor-release-registration.patch
    ./waf configure --board BlitzF745 && ./waf copter
    python Tools/scripts/uploader.py --port /dev/ttyACM0,/dev/ttyACM1 \
        build/BlitzF745/bin/arducopter.apj

The patch touches `AP_Compass.cpp` (probe), `AP_Compass.h` (`DRIVER_BNO055`),
`AP_Compass_Backend.h` (`DEVTYPE_BNO055`), `AP_Compass_config.h` (enable flag) and
`AP_HAL_ChibiOS/hwdef/BlitzF745/hwdef.dat` (`AP_GPS_ERB_ENABLED`). The DEVTYPE and
DRIVER numbers are the next free slots in 4.6.2 - check them again on a newer tag,
since 4.6.2 added BMM350 and IIS2MDC which took 0x17/0x18 and 21/22.

## Payload rig release (`AP_CastorRelease`, 2026-12-14)

Fires the rig's solenoid latches: RIG (three cable latches) on M5 / GPIO 54, PAYLOAD (centre
latch) on M6 / GPIO 55. Design and wiring: castor-dev-docs
`knowledge/hardware/payload-release-electronics.md`.

- Triggers: RC switch low -> high on `RLS_RIG_CH` (8, SH) / `RLS_PLD_CH` (9, SB), only with valid RC and
  only after the switch was seen low; or `MAV_CMD_USER_1`, param1 1 = rig, 2 = payload.
- RIG safety switch: `RLS_SAFE_CH` (7, SF). When RC is valid and SF is low (`<= 1700 us`), RIG release is
  refused from both RC and MAVLink. When RC is lost (X8R failsafe **No pulses**), MAVLink may still release
  RIG. Does not gate PAYLOAD.
- One fixed pulse of `RLS_PULSE` ms (300; 50-2000), once per target per boot. `RLS_ENABLE`
  defaults to 0 (everything refused).
- `SERVO5..8_FUNCTION` must be -1 (GPIO), or the module refuses to fire.
- Bench 2026-12-14, meter on the pads, nothing connected: refused with `RLS_ENABLE` 0; M5 and M6
  pulse from MAVLink; a second command refused. X8R bound (Taranis Plus D16, failsafe No pulses,
  SBUS -> R2) and all 6 RC + safety rules verified (SF down blocks RIG from SH and MAVLink; SF down
  allows SB payload; SF up allows SH rig once; switch high at boot and across RC loss does nothing;
  RC lost allows MAVLink RIG release).

## tools/

Run with a python that has pymavlink and pyserial.

| Script | What |
|---|---|
| `i2c_scan.py PORT` | Scan both FC I2C buses over MAVLink DEVICE_OP. DPS310 at bus1 0x76 is the control; BNO055 answers CHIP_ID 0xA0 at bus0 0x28 |
| `verify_compass.py PORT` | Decode COMPASS_DEV_ID*, stream live field. Looks for devtype 0x19 |
| `param_backup.py PORT OUT` | Dump all parameters to a file (backups in `params/`) |
| `compass_cal.py PORT [s]` | Onboard compass calibration; saves only on success |
| `release.py PORT watch` / `fire rig\|payload` | Payload rig release: watch RC 8/9 and `RLS:` messages, or send the release command |
| `sik/sik_read.py PORT...` | Dump settings from one or more radios |
| `sik/sik_config.py PORT...` | Apply the ECC/MAVLINK settings |
| `sik/sik_txpower.py PORT...` | Set TXPOWER |
| `sik/sik_linktest.py A B` | Pass data between two radios on USB |
| `sik/sik_remote.py PORT` | Query the remote radio over the air (RTI/RTI5) |
| `sik/telem_test.py PORT` | MAVLink to the FC through a radio or the ESP32 bridge. The port-validation test |

`DEVICE_OP_BUSTYPE_I2C` is **0**, not 1 - 1 is SPI, and passing it makes every scan
return "no device".

## Gotchas that cost time

- The FC's **5 V rail is dead on USB alone**; the BEC needs the flight battery. A
  flat pack browns out the rail and takes the FC off USB with it, which looks exactly
  like a dead flight controller.
- ArduPilot probes I2C compasses **only at boot**, so the BNO055 must be powered
  before the FC starts or it is never registered.
- The FC re-enumerates between /dev/ttyACM0 and ttyACM1 across reboots, and the by-id
  name gains a `-BL` suffix in the bootloader. Pass
  `--port /dev/ttyACM0,/dev/ttyACM1` to uploader.py rather than a by-id path.
- SiK pin 1 is **+5V**; Reach S1 pin 1 is **GND**. Do not carry the numbering across.
