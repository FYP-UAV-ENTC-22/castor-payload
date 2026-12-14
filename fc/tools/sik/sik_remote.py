import sys, time
sys.path.insert(0,"/tmp/claude-1000/-home-pankaja-Projects-FYP/01bdc20c-8086-496a-b2ac-2b59a15f6e03/scratchpad")
from sik import Sik

port = sys.argv[1]
r = Sik(port)
if not r.connect():
    print("could not enter AT mode on the local (ground) radio"); sys.exit(1)
print(f"local radio: AT mode at {r.baud}\n")

print("=== LOCAL radio (ground, on USB) ===")
for c in ("ATI","ATI5"):
    out=r.cmd(c,wait=0.8)
    for line in out.splitlines():
        line=line.strip()
        if line and line!="OK" and not line.startswith("AT"):
            print(f"  {line}")

print("\n=== REMOTE radio (on the FC), queried over the air ===")
print("  (RTI works only if the air link is up AND the remote radio is powered)")
got=False
for c in ("RTI","RTI5"):
    out=r.cmd(c,wait=2.5)
    lines=[l.strip() for l in out.splitlines() if l.strip() and l.strip()!="OK" and not l.strip().startswith("RT")]
    if lines:
        got=True
        for line in lines: print(f"  {line}")
    else:
        print(f"  {c}: no response")

print()
if got:
    print("RESULT: remote radio ANSWERED -> air link up, FC-side radio is POWERED")
    print("        -> problem is the FC wiring (R5/T5) or the FC itself")
else:
    print("RESULT: remote radio SILENT -> FC-side radio is unpowered or out of range")
    print("        -> check battery connected, and radio 5V/GND wiring")

# leave the radio back in data mode
r.s.write(b"ATZ\r\n"); r.s.flush(); time.sleep(0.5); r.s.close()
print("\nlocal radio rebooted back into data mode")
