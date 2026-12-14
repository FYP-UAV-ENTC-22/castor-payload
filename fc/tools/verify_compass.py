import sys, time, os
os.environ.setdefault('MAVLINK_DIALECT','ardupilotmega')
from pymavlink import mavutil

port = sys.argv[1]

# the port re-enumerates after reboot; wait for it
for _ in range(60):
    if os.path.exists(port): break
    time.sleep(1)
time.sleep(3)

m = None
for attempt in range(10):
    try:
        m = mavutil.mavlink_connection(port, baud=115200)
        if m.wait_heartbeat(timeout=10) is not None:
            break
        m = None
    except Exception as e:
        print(f"  connect attempt {attempt+1}: {e}")
        time.sleep(2)
if m is None:
    print("ERROR: no heartbeat after reboot"); sys.exit(1)
print(f"connected: sysid={m.target_system}")

m.mav.command_long_send(m.target_system, m.target_component,
    mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, 0, 1,0,0,0,0,0,0)
t0=time.time()
while time.time()-t0 < 6:
    msg = m.recv_match(type='AUTOPILOT_VERSION', blocking=False)
    if msg:
        fv = msg.flight_sw_version
        print(f"firmware: {(fv>>24)&0xff}.{(fv>>16)&0xff}.{(fv>>8)&0xff}")
        break
    time.sleep(0.05)

def getparam(name, timeout=8):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    t=time.time()
    while time.time()-t < timeout:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id == name:
            return msg.param_value
    return None

BUS_TYPES = {0:"UNKNOWN",1:"I2C",2:"SPI",3:"DRONECAN",4:"SITL",5:"MSP",6:"EAHRS"}
print("\n--- compass device IDs ---")
found = False
for p in ("COMPASS_DEV_ID","COMPASS_DEV_ID2","COMPASS_DEV_ID3"):
    v = getparam(p)
    if v is None:
        print(f"{p}: <no response>"); continue
    devid = int(v)
    if devid == 0:
        print(f"{p}: 0  (none)"); continue
    bus_type = devid & 0x07
    bus      = (devid >> 3) & 0x1F
    address  = (devid >> 8) & 0xFF
    devtype  = (devid >> 16) & 0xFF
    tag = "  <-- BNO055 (0x19)" if devtype == 0x19 else ""
    print(f"{p}: {devid}  bus_type={BUS_TYPES.get(bus_type,bus_type)} bus={bus} "
          f"addr=0x{address:02X} devtype=0x{devtype:02X}{tag}")
    if devtype == 0x19: found = True

print("\n--- live magnetometer (10 samples) ---")
m.mav.request_data_stream_send(m.target_system, m.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS, 10, 1)
n=0; t0=time.time()
while n < 10 and time.time()-t0 < 20:
    msg = m.recv_match(type=['RAW_IMU','SCALED_IMU2','SCALED_IMU3'], blocking=True, timeout=2)
    if msg is None: continue
    if hasattr(msg,'xmag'):
        mag = (msg.xmag, msg.ymag, msg.zmag)
        norm = (mag[0]**2+mag[1]**2+mag[2]**2)**0.5
        print(f"  {msg.get_type():12s} mag={mag}  |B|={norm:.0f} mGauss")
        n+=1

print("\nRESULT: BNO055 DETECTED" if found else "\nRESULT: BNO055 NOT DETECTED")
