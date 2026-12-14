import sys, time, os
os.environ.setdefault('MAVLINK_DIALECT', 'ardupilotmega')
from pymavlink import mavutil

RET = {0:"OK", 1:"bad bustype", 2:"no device", 3:"semaphore busy",
       4:"I2C READ FAILED (no ack)", 5:"count too big"}

port = sys.argv[1]
m = mavutil.mavlink_connection(port, baud=115200, dialect='ardupilotmega')
if m.wait_heartbeat(timeout=20) is None:
    print("no heartbeat"); sys.exit(1)
print(f"connected sysid={m.target_system}\n")

seq=[0]
def devop(bus, address, reg, count=1, timeout=3.0):
    seq[0]+=1; req=seq[0]
    m.mav.device_op_read_send(m.target_system, m.target_component,
        req, 0, bus, address, b"", reg, count, 0)   # bustype 0 = I2C
    t0=time.time()
    while time.time()-t0 < timeout:
        msg = m.recv_match(type='DEVICE_OP_READ_REPLY', blocking=True, timeout=1)
        if msg is None: continue
        if msg.request_id != req: continue
        return msg.result, bytes(msg.data[:count])
    return None, None

print("=== control: DPS310 baro (hwdef says bus1 0x76) ===")
for bus in (0,1):
    r,d = devop(bus, 0x76, 0x0D)
    print(f"  bus {bus} 0x76: result={r} ({RET.get(r,r)})" + (f" PROD_ID=0x{d[0]:02X}" if r==0 else ""))

print("\n=== BNO055 CHIP_ID (expect 0xA0) ===")
for bus in (0,1):
    for addr in (0x28,0x29):
        r,d = devop(bus, addr, 0x00)
        extra = f" CHIP_ID=0x{d[0]:02X}" + ("  <== BNO055!" if r==0 and d[0]==0xA0 else "") if r==0 else ""
        print(f"  bus {bus} 0x{addr:02X}: result={r} ({RET.get(r,r)}){extra}")

print("\n=== full bus scan ===")
for bus in (0,1):
    hits=[]
    for addr in range(0x08,0x78):
        r,d = devop(bus, addr, 0x00, timeout=0.8)
        if r==0: hits.append((addr,d[0]))
    print(f"  bus {bus}: " + (", ".join(f"0x{a:02X}(reg0=0x{v:02X})" for a,v in hits) if hits else "nothing"))
