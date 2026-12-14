import sys, time
from pymavlink import mavutil

port, out = sys.argv[1], sys.argv[2]
m = mavutil.mavlink_connection(port, baud=115200)
print("waiting for heartbeat...")
hb = m.wait_heartbeat(timeout=30)
if hb is None:
    print("ERROR: no heartbeat"); sys.exit(1)
print(f"heartbeat: sysid={m.target_system} comp={m.target_component} type={hb.type} autopilot={hb.autopilot}")

# firmware version banner
m.mav.command_long_send(m.target_system, m.target_component,
    mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, 0, 1,0,0,0,0,0,0)
t0=time.time()
while time.time()-t0 < 5:
    msg = m.recv_match(type=['AUTOPILOT_VERSION','STATUSTEXT'], blocking=False)
    if msg and msg.get_type()=='AUTOPILOT_VERSION':
        fv = msg.flight_sw_version
        print(f"firmware: {(fv>>24)&0xff}.{(fv>>16)&0xff}.{(fv>>8)&0xff}")
        break
    time.sleep(0.05)

print("requesting parameter list...")
m.mav.param_request_list_send(m.target_system, m.target_component)
params, total, last = {}, None, time.time()
while time.time()-last < 12:
    msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
    if msg is None: continue
    total = msg.param_count
    pid = msg.param_id
    if pid not in params:
        params[pid] = msg.param_value
        last = time.time()
    if total and len(params) >= total:
        break

print(f"received {len(params)} of {total} parameters")
with open(out,"w") as f:
    for k in sorted(params):
        f.write(f"{k},{params[k]:.9g}\n")
print(f"saved -> {out}")

for k in ("COMPASS_DEV_ID","COMPASS_DEV_ID2","COMPASS_ENABLE","COMPASS_USE","ARMING_CHECK"):
    if k in params: print(f"  {k} = {params[k]:.9g}")
