"""Onboard compass calibration: compass_cal.py PORT [timeout_s]

Starts ArduPilot's onboard calibration (MAV_CMD_DO_START_MAG_CAL, no autosave), prints progress
while the airframe is turned through every orientation, then accepts the result only on success
and prints the new offsets. Nothing is saved on failure, cancel or timeout. Reboot the FC afterwards.
"""
import sys, time, os
os.environ.setdefault('MAVLINK_DIALECT', 'ardupilotmega')
from pymavlink import mavutil

port = sys.argv[1]
limit = float(sys.argv[2]) if len(sys.argv) > 2 else 300
STATUS = {0: "NOT_STARTED", 1: "WAITING_TO_START", 2: "RUNNING_STEP_ONE", 3: "RUNNING_STEP_TWO",
          4: "SUCCESS", 5: "FAILED", 6: "BAD_ORIENTATION", 7: "BAD_RADIUS"}

m = mavutil.mavlink_connection(port, baud=115200)
if m.wait_heartbeat(timeout=30) is None:
    print("ERROR: no heartbeat"); sys.exit(1)
print(f"connected: sysid={m.target_system}", flush=True)
m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

def cmd(c, *p):
    p = list(p) + [0] * (7 - len(p))
    m.mav.command_long_send(m.target_system, m.target_component, c, 0, *p)
    t = time.time()
    while time.time() - t < 5:
        a = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
        if a and a.command == c:
            return a.result
    return None

def getparam(name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    t = time.time()
    while time.time() - t < 5:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id == name:
            return msg.param_value
    return None

# mask 0 = every compass, retry off, autosave off, no delay, no autoreboot
r = cmd(mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL, 0, 0, 0, 0, 0)
print(f"start: ack {r}", flush=True)
if r != 0:
    print("ERROR: calibration did not start"); sys.exit(1)
print("TURN THE AIRFRAME NOW: slowly through every orientation (each face down, then spin)", flush=True)

t0, last, reports = time.time(), -1, {}
while time.time() - t0 < limit:
    msg = m.recv_match(type=['MAG_CAL_PROGRESS', 'MAG_CAL_REPORT', 'STATUSTEXT'], blocking=True, timeout=1)
    if msg is None:
        continue
    k = msg.get_type()
    if k == 'STATUSTEXT':
        print(f"  FC: {msg.text}", flush=True)
    elif k == 'MAG_CAL_PROGRESS':
        if msg.completion_pct != last:
            last = msg.completion_pct
            print(f"  compass {msg.compass_id}: {msg.completion_pct}% {STATUS.get(msg.cal_status, msg.cal_status)}", flush=True)
    elif k == 'MAG_CAL_REPORT':
        reports[msg.compass_id] = msg
        print(f"REPORT compass {msg.compass_id}: {STATUS.get(msg.cal_status, msg.cal_status)} fitness={msg.fitness:.2f} "
              f"ofs=({msg.ofs_x:.0f},{msg.ofs_y:.0f},{msg.ofs_z:.0f}) diag=({msg.diag_x:.3f},{msg.diag_y:.3f},{msg.diag_z:.3f}) "
              f"offdiag=({msg.offdiag_x:.3f},{msg.offdiag_y:.3f},{msg.offdiag_z:.3f}) scale={msg.scale_factor:.3f}", flush=True)
        break

if not reports:
    cmd(mavutil.mavlink.MAV_CMD_DO_CANCEL_MAG_CAL, 0)
    print("TIMEOUT: cancelled, nothing saved"); sys.exit(2)
if any(r.cal_status != 4 for r in reports.values()):
    cmd(mavutil.mavlink.MAV_CMD_DO_CANCEL_MAG_CAL, 0)
    print("FAILED: cancelled, nothing saved"); sys.exit(3)

r = cmd(mavutil.mavlink.MAV_CMD_DO_ACCEPT_MAG_CAL, 0)
print(f"accept: ack {r}", flush=True)
time.sleep(2)
for n in ("COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z", "COMPASS_DIA2_X", "COMPASS_DIA2_Y", "COMPASS_DIA2_Z",
          "COMPASS_ODI2_X", "COMPASS_ODI2_Y", "COMPASS_ODI2_Z", "COMPASS_SCALE2", "COMPASS_ORIENT2", "COMPASS_USE2"):
    print(f"  {n} = {getparam(n)}", flush=True)
print("DONE: reboot the FC so the new calibration is used")
