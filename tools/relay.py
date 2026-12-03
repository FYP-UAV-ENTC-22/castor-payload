#!/usr/bin/env python3
"""T2/T3/T4: laptop -> ESP -> Pi(s). Each Pi runs a byte-counting receiver (over SSH);
the laptop sends to all chosen Pis at once and pings them meanwhile.
  relay.py SECS name:ip [name:ip ...]"""
import socket, subprocess, sys, threading, time, re, statistics as st
SECS = int(sys.argv[1]); PIS = [a.split(":") for a in sys.argv[2:]]
KEY = "/home/mugesram/.castor/fleet/ssh/id_ed25519"
KN = "/home/mugesram/Documents/Repos/castor-main/castor-dashboard/fleet/known_hosts"
PORT = 5601
RX = r'''
import socket,time,sys
s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); s.bind(("0.0.0.0",%d)); s.listen(1); s.settimeout(30)
print("ready",flush=True); c,_=s.accept(); c.settimeout(5)
per=[]; tot=0; t0=time.time(); sec=t0+1; n=0
while True:
    try: d=c.recv(262144)
    except socket.timeout: break
    if not d: break
    tot+=len(d); n+=len(d)
    while time.time()>=sec: per.append(n*8/1e6); n=0; sec+=1
dt=time.time()-t0
print("RESULT %%.2f %%.1f %%s"%%(tot*8/dt/1e6,dt," ".join("%%.0f"%%x for x in per)),flush=True)
''' % PORT

def ssh(name, ip):
    return ["ssh", "-i", KEY, "-o", "BatchMode=yes", "-o", f"HostKeyAlias={name}", "-o", f"UserKnownHostsFile={KN}",
            "-o", "StrictHostKeyChecking=yes", f"{name}@{ip}", "python3", "-c", f"'{RX}'"]

procs, out = {}, {}
for name, ip in PIS:
    p = subprocess.Popen(ssh(name, ip), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if "ready" not in p.stdout.readline(): print(name, "receiver failed"); sys.exit(1)
    procs[name] = p

pings = {}
def ping(name, ip):
    r = subprocess.run(["ping", "-i", "0.2", "-w", str(SECS), "-q", ip], capture_output=True, text=True).stdout
    m = re.search(r"(\d+)% packet loss.*?= ([\d.]+)/([\d.]+)/([\d.]+)", r, re.S)
    pings[name] = f"loss {m.group(1)}% rtt avg {float(m.group(3)):.0f} max {float(m.group(4)):.0f} ms" if m else r.strip()[-80:]

def send(name, ip):
    s = socket.create_connection((ip, PORT), timeout=10, source_address=("192.168.4.2", 0))
    buf, t0 = bytes(65536), time.time()
    try:
        while time.time() - t0 < SECS: s.sendall(buf)
    except OSError as e: print(name, "send error", e)
    s.close()

th = [threading.Thread(target=send, args=(n, i)) for n, i in PIS] + [threading.Thread(target=ping, args=(n, i)) for n, i in PIS]
[t.start() for t in th]; [t.join() for t in th]
total = 0
for name, p in procs.items():
    l = [x for x in p.communicate(timeout=30)[0].splitlines() if x.startswith("RESULT")]
    if not l: print(name, "no result"); continue
    _, rate, dt, per = l[0].split(" ", 3); total += float(rate)
    pv = [float(x) for x in per.split()]
    print(f"  {name}: {float(rate):5.1f} Mbit/s  (per-second min {min(pv):.0f}, max {max(pv):.0f}, seconds <1 Mbit/s: {sum(x<1 for x in pv)})  ping {pings.get(name)}")
print(f"  TOTAL {total:.1f} Mbit/s")
