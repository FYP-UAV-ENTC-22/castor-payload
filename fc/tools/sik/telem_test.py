import sys, time, os
os.environ.setdefault('MAVLINK_DIALECT','ardupilotmega')
from pymavlink import mavutil

port = sys.argv[1]
print(f"connecting to FC over the SiK link via {port} @57600 ...\n")
m = mavutil.mavlink_connection(port, baud=57600, dialect='ardupilotmega')
hb = m.wait_heartbeat(timeout=30)
if hb is None:
    print("FAIL: no heartbeat over the radio link")
    sys.exit(1)
print(f"[LINK OK] heartbeat over air: sysid={m.target_system} comp={m.target_component} type={hb.type}")

def getp(n,t=12):
    m.mav.param_request_read_send(m.target_system,m.target_component,n.encode(),-1)
    s=time.time()
    while time.time()-s<t:
        msg=m.recv_match(type='PARAM_VALUE',blocking=True,timeout=1)
        if msg and msg.param_id==n: return msg.param_value
    return None

print("\nreading params over the air (proves the uplink works):")
ok=0
for n in ("SYSID_THISMAV","GPS1_TYPE","COMPASS_DEV_ID2"):
    v=getp(n)
    print(f"  {n:18s} = {v}" if v is not None else f"  {n:18s} -> NO REPLY")
    if v is not None: ok+=1

print("\nwatching RADIO_STATUS (link quality, reported by the radios):")
m.mav.request_data_stream_send(m.target_system,m.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS,2,1)
seen=0; t0=time.time(); last=None
while time.time()-t0<12:
    msg=m.recv_match(type=['RADIO_STATUS','RADIO'],blocking=True,timeout=2)
    if msg is None: continue
    seen+=1; last=msg
    if seen<=4:
        print(f"  rssi={msg.rssi} remrssi={msg.remrssi} noise={msg.noise} "
              f"remnoise={msg.remnoise} txbuf={msg.txbuf}% fixed={msg.fixed} lost={msg.rxerrors}")
print(f"  RADIO_STATUS messages: {seen}")

print()
if ok and seen:
    print("RESULT: TELEMETRY LINK FULLY WORKING (bidirectional + radio reporting)")
elif ok:
    print("RESULT: bidirectional MAVLink OK (no RADIO_STATUS seen)")
else:
    print("RESULT: downlink only - FC heard, but it did not answer")
