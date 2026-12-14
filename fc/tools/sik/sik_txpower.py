import sys, time
sys.path.insert(0,"/tmp/claude-1000/-home-pankaja-Projects-FYP/01bdc20c-8086-496a-b2ac-2b59a15f6e03/scratchpad")
from sik import Sik

POWER = 20
for port in sys.argv[1:]:
    print(f"\n########## {port} ##########")
    r = Sik(port)
    if not r.connect():
        print("  could not enter AT mode"); continue
    before = r.cmd("ATS4?", wait=0.5).strip().replace("\r\n"," ")
    print(f"  TXPOWER before : {before}")
    print(f"  ATS4={POWER}      -> {'OK' if 'OK' in r.cmd(f'ATS4={POWER}', wait=0.5) else 'FAIL'}")
    # re-assert the RTCM settings so nothing is lost
    r.cmd("ATS5=0", wait=0.4)
    r.cmd("ATS6=0", wait=0.4)
    print(f"  AT&W (save)   -> {'OK' if 'OK' in r.cmd('AT&W', wait=1.0) else 'FAIL'}")
    out = r.cmd("ATI5", wait=1.0)
    for line in out.splitlines():
        line=line.strip()
        if any(k in line for k in ("TXPOWER","ECC","MAVLINK","NETID","AIR_SPEED","SERIAL_SPEED")):
            print(f"    {line}")
    r.s.write(b"ATZ\r\n"); r.s.flush(); time.sleep(0.4); r.s.close()
    print("  ATZ -> back to data mode")

print("\nwaiting for reboot...")
time.sleep(5)
