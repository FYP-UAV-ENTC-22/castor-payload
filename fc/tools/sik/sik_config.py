import sys, time
sys.path.insert(0,"/tmp/claude-1000/-home-pankaja-Projects-FYP/01bdc20c-8086-496a-b2ac-2b59a15f6e03/scratchpad")
from sik import Sik

# Emlid's requirements for carrying RTCM corrections:
#   ECC off      -> S5=0
#   MAVLINK=Raw  -> S6=0
# Everything else already matches between the two units.
SETTINGS = [(5,0,"ECC off"), (6,0,"MAVLINK=RawData")]

for port in sys.argv[1:]:
    print(f"\n########## {port} ##########")
    r = Sik(port)
    if not r.connect():
        print("  could not enter AT mode"); continue
    print(f"  AT mode at {r.baud}")
    for reg, val, why in SETTINGS:
        out = r.cmd(f"ATS{reg}={val}", wait=0.5)
        ok = "OK" in out
        print(f"    ATS{reg}={val:<3} {'OK ' if ok else 'FAIL'}  ({why})")
    print(f"    AT&W (save)   -> {'OK' if 'OK' in r.cmd('AT&W', wait=1.0) else 'FAIL'}")
    # ATZ reboots the radio straight back into data mode
    r.s.write(b"ATZ\r\n"); r.s.flush()
    print("    ATZ (reboot) sent")
    time.sleep(0.5)
    r.s.close()

print("\nwaiting for radios to reboot...")
time.sleep(5)
print("done")
