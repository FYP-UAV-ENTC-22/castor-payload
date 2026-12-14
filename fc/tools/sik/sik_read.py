import sys, time
sys.path.insert(0,"/tmp/claude-1000/-home-pankaja-Projects-FYP/01bdc20c-8086-496a-b2ac-2b59a15f6e03/scratchpad")
from sik import Sik

for port in sys.argv[1:]:
    print(f"\n########## {port} ##########")
    r = Sik(port)
    if not r.connect():
        print("  could not enter AT command mode at any baud")
        continue
    print(f"  AT mode OK at {r.baud} baud")
    for c in ("ATI", "ATI2", "ATI5"):
        out = r.cmd(c, wait=0.8)
        print(f"  --- {c} ---")
        for line in out.splitlines():
            line=line.strip()
            if line and line not in ("OK",) and not line.startswith("AT"):
                print(f"    {line}")
    r.close()
