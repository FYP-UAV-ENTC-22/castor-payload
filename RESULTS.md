# Payload ESP32-S3: castor-wifi router + pose stream to the drones

Status 2026-12-03. Hardware: XIAO ESP32-S3 (B8:1F:3F:D7:D3:34) + Wio-SX1262, USB console on /dev/ttyACM0.

## What the firmware does

| Part | File | What |
|---|---|---|
| Wi-Fi access point `castor-wifi` | main/main.c | WPA2, channel 6, fixed 20 MHz, up to 8 clients. Name/password kept in NVS (never printed). |
| Pose stream | main/zpub.c | zenoh-pico 1.10.1, one UDP client session per drone, key `payload/vehicle/odom` = ROS `/payload/vehicle/odom` (nav_msgs/Odometry, CDR). 70 Hz test pose for now (`pose.covariance[0]` = sequence number). |
| Finding the drones | main/zpub.c | mDNS: `drone1.local`, `drone2.local`, `drone3.local` (looked up again on a Wi-Fi join, every 30 s and after failed sends; a new address re-opens that session). The ESP is `castor-payload.local`. |
| Newest wins | main/zpub.c | Best effort, express, real-time priority. One pose slot per drone + one sender task each: an unsent older pose is replaced (`repl` counter), never queued. |
| Link reports | main/zpub.c | Subscribes `droneN/localization/payload_link` (castor_interfaces/PayloadLink, from castor-main `payload_link` node) and shows it as `[droneN link ...]`; later sent over LoRa to the app. |
| Time server | main/timesync.c | SNTP on UDP 123, always answers. Real time from the laptop (`time now`, stratum 2), later FC GPS (stratum 1). After a power cut: own clock from the last saved time (NVS, every 5 min) or the firmware build time (stratum 10), so the drones still agree. |

Stream mode `pub on` (default, saved): starts at power-up and runs with the laptop connected too. `pub off` stops it (later: LoRa command from the app before a deploy). `pub auto` + `deployers MAC...` exists (pause while a listed laptop is connected) but is unused.

| Flight controller | main/mavfc.c | UART1 921600, GPIO43 TX -> FC RX1, GPIO44 RX <- FC TX1 (ArduCopter SERIAL1, MAVLink2). Asks for ATTITUDE_QUATERNION + LOCAL_POSITION_NED at 70 Hz (SET_MESSAGE_INTERVAL, repeated while slower), GLOBAL_POSITION_INT 5 Hz, SYSTEM_TIME 1 Hz; each local position with a fresh attitude -> one Odometry (frame odom/base_link, ENU/FLU, twist in body frame, like the drones' vehicle_interface). No local position without a GPS origin, so nothing is published indoors. GPS time sets the ESP clock; heartbeat gives armed. Console `fc`, `fc raw`, `fc param NAME`, `fc set NAME VALUE`, `fc reboot` (disarmed only), `fc baud N`, `src fc|test`. |
| LoRa link | main/lora_link.cpp | RadioLib 7.8 (IDF component), Wio-SX1262 found on either kit pinout, 866.0 MHz SF7 BW125 CR4/5 sync 0x12, 14 dBm. Once a second a status frame v2 (9 + 16 bytes per drone: on Wi-Fi, session, report, Wi-Fi RSSI, poses/s, delay median/p99/max, time since last pose, RAPTOR state/reason/laps; header: the RAPTOR switches being passed on and the last switch frame's number). Listens the rest of the time for the app's 4-byte switch frame (`CB 01 seq mask`), which the app sends right after each status frame. Decoded by castor-dashboard `gcs/swarmgcs/lora.py` (Control page), received by `firmware/lora_ground`. Console `lora on|off|dbm N`. |
| RAPTOR switch | main/zpub.c | The app's switch mask (bit 0 = drone 1) goes to every drone as `/team/raptor` (castor_interfaces/TeamCommand, command `figure8`, robot_ids = drones switched on) twice a second, only while switch frames keep arriving (3 s); the drones' castor-main `raptor8` node flies the 8. Each drone's `droneN/system/raptor` (RaptorState) is read back and sent in the status frame. Console `raptor MASK` = as if the app sent it (bench test, lasts 3 s). Needs `pub on` (the sessions are the pose stream's). |

## Console (tools/esp.py SECS COMMAND; only one process may open the port)

    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 1.5 status     # S line: stations, heap, per-drone sessions + link reports, time
    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 2 time now     # set the ESP clock from the laptop (do this after a power cut)
    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 2 pub on|off
    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 2 hz 70
    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 2 names drone1 drone2 drone3   # pub off first
    ~/lora_esp32_rx/.venv/bin/python tools/esp.py 2 raptor 0x1                   # bench: drone 1's RAPTOR switch on for 3 s

Build / flash: `. ~/esp/esp-idf/export.sh && idf.py build && idf.py -p /dev/ttyACM0 flash` (ESP-IDF v5.5.6). Drones rejoin about 25 s after a flash; their addresses may change (mDNS handles it).

zenoh-pico is not in this repo: `git clone -b 1.10.1 https://github.com/eclipse-zenoh/zenoh-pico components/zenohpico/zenoh-pico`, then in it
`mkdir gen && cd gen && cmake .. -DZP_PLATFORM=espidf -DFRAG_MAX_SIZE=4096 -DBATCH_UNICAST_SIZE=2048 -DBATCH_MULTICAST_SIZE=2048`
(only for the generated `gen/include` headers). `Z_FEATURE_UNSTABLE_API` is defined in components/zenohpico/CMakeLists.txt (needed for the best-effort publisher option).

## Drone side (done)

- castor-main PR #14 (merged, redeployed 2026-12-03): drone bridge listens on `udp/0.0.0.0:7447`; zenoh ACL denies egress put of `payload/**` on wlan0 (no Pi-to-Pi copies); `payload_link` node (localization 1.1.0) reports `/droneN/localization/payload_link` at 1 Hz.
- Pi time from the ESP: `/etc/systemd/timesyncd.conf.d/castor-esp.conf` = `NTP=192.168.4.1`, `FallbackNTP=` (empty), `PollIntervalMaxSec=64`. Set by hand on drone1-3; to add to the app's Set up.
  Without it the drones' clocks drift apart (48-61 min after restarts on a network with no internet) and zenoh drops messages between drones ("Error treating timestamp ... exceeding delta 500ms").

## Delay results (ESP -> each drone's ROS, 3 drones at once, 70 Hz, channel 6 in a busy lab)

Delay = arrival time on the Pi - `header.stamp` set by the ESP, with the Pi-ESP clock offset measured by SNTP in the probe (tools/odom_rx.py, run inside castor-system-1). Accuracy about 1 ms.

2-minute run, about 8,550 poses per drone, after the release + Pi time sync:

| Delay | drone1 | drone2 | drone3 |
|---|---|---|---|
| 1-2 ms | 74.9 % | 42.3 % | 37.4 % |
| 2-3 ms | 8.3 % | 30.3 % | 28.8 % |
| 3-5 ms | 11.4 % | 18.0 % | 22.1 % |
| 5-10 ms | 4.8 % | 8.4 % | 10.7 % |
| 10-20 ms | 0.68 % | 0.95 % | 0.92 % |
| 20-50 ms | 0.02 % (2) | 0.02 % (2) | 0.06 % (5) |
| 50-100 ms | 0 | 0.01 % (1) | 0.02 % (2) |
| over 100 ms | 0 | 0.01 % (1) | 0 |
| median / p99 / max | 1.5 / 8.6 / 20 ms | 2.1 / 10.0 / 115 ms | 2.3 / 10.0 / 92 ms |
| lost (skipped) | 0.15 % | 0.25 % | 0.28 % |

Under 5 ms: 88-95 %; under 10 ms: about 99 %. 0 duplicates and 0 out of order in every run. ESP: 0 failed sends, 0 replaced poses, CPU 2-3 %.

Earlier runs:
- 60 s (same setup): median 1.6-2.8 ms, p99 9.5-12.7 ms, max 24-51 ms, lost 0.2-0.4 %.
- 10 min (before the release, clocks corrected in the probe): median 1.8-3.4 ms, p99 10.7-12.8 ms, max ~50 ms; 3 poses over 100 ms on drone2 (233 ms worst); lost 0.5-0.75 % (partly the probe's keep-last-1 in Python).
- First zenoh-pico test over TCP: 366 ms stalls behind lost frames, so UDP was chosen.

Where the time goes (median): ESP send < 0.1 ms, Wi-Fi air time + channel access ~0.5-1 ms, Pi bridge -> ROS -> reader ~0.5-1 ms. The tail (> 10 ms) is Wi-Fi channel access / radio retries. Power save is off on drone1 (drone2/3 lack `iw`; their 2 ms median shows it is not on). The 50 Hz policy step adds 0-20 ms (10 ms average) of waiting, which is more than the network.

Ideas not done yet: Wi-Fi voice priority (WMM AC_VO / DSCP) for the pose packets, a quieter channel (lab: ch 1 has 3 other networks, ch 6 and 11 have 5), FC odometry at 100 Hz+, run the policy step on pose arrival.

## Router throughput (earlier, same ESP)

One hop laptop-ESP at 20 MHz: 37 Mbit/s in / 30 out. Laptop -> ESP -> Pi relay: ~15 Mbit/s; to 3 Pis together 13.4-15.4 Mbit/s (10.3-13.9 with UART load). Switching bandwidth by de-authenticating all stations lost all three Pis once: keep 20 MHz fixed.

2026-12-03: the FC's SERIAL1_BAUD was 57 (57600), not 921 as set on 2 Dec; set to 921 over the ESP link (`fc set SERIAL1_BAUD 921`, read back) and rebooted it: attitude 72 Hz, 0 CRC errors at 921600. Indoors: no GPS fix, so no local position and no poses yet.

## Next

1. Real FC pose (done except the outdoor check): payload ArduCopter (BLITZ F745) MAVLink over UART at 921600 instead of the test pose; GPS time from the FC -> ESP clock; `zpub_set_fc_armed()` from HEARTBEAT.
2. LoRa link to the app (when the second ESP arrives): per-drone link status up, stream on/off down (off during a deploy).
3. App Set up: the Pi time setting above.
