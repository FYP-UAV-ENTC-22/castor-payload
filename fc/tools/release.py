"""Payload rig release, bench tool (needs the AP_CastorRelease firmware).

  release.py PORT watch            print RC channels 8/9, RC validity and every "RLS:" message
  release.py PORT fire rig|payload send MAV_CMD_USER_1 (1 = rig, 2 = payload) and print the answer

Each target fires once per boot; reboot the FC to fire it again on the bench.
"""
import sys, time, os
os.environ.setdefault('MAVLINK_DIALECT', 'ardupilotmega')
from pymavlink import mavutil

port, what = sys.argv[1], sys.argv[2]
m = mavutil.mavlink_connection(port, baud=115200)
if m.wait_heartbeat(timeout=30) is None:
    print("ERROR: no heartbeat"); sys.exit(1)
m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 5, 1)
m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 2, 1)

if what == "fire":
    target = {"rig": 1, "payload": 2}[sys.argv[3]]
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_USER_1, 0,
                            target, 0, 0, 0, 0, 0, 0)
    t = time.time()
    while time.time() - t < 3:
        msg = m.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == 'COMMAND_ACK' and msg.command == mavutil.mavlink.MAV_CMD_USER_1:
            print(f"ack: {mavutil.mavlink.enums['MAV_RESULT'][msg.result].name}")
        elif msg.get_type() == 'STATUSTEXT' and msg.text.startswith("RLS"):
            print(f"FC: {msg.text}")
    sys.exit(0)

last = 0
while True:
    msg = m.recv_match(type=['RC_CHANNELS', 'STATUSTEXT', 'SYS_STATUS'], blocking=True, timeout=1)
    if msg is None:
        continue
    if msg.get_type() == 'STATUSTEXT' and (msg.text.startswith("RLS") or "RC" in msg.text):
        print(time.strftime("%H:%M:%S"), "FC:", msg.text, flush=True)
    elif msg.get_type() == 'RC_CHANNELS' and time.time() - last > 0.5:
        last = time.time()
        print(time.strftime("%H:%M:%S"), f"RC ch7(safe)={msg.chan7_raw} ch8(rig)={msg.chan8_raw} ch9(pld)={msg.chan9_raw} rssi={msg.rssi} n={msg.chancount}", flush=True)
