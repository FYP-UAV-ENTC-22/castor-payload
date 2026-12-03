#!/usr/bin/env python3
"""T1: laptop <-> ESP one hop. TCP in (5007) and out (5008), N x secs each."""
import socket, sys, time
ESP, N, SECS = "192.168.4.1", int(sys.argv[1]) if len(sys.argv) > 1 else 3, 10
def tcp(port):
    s = socket.create_connection((ESP, port), timeout=5); s.settimeout(3)
    total, t0, buf = 0, time.perf_counter(), bytes(65536)
    try:
        while time.perf_counter() - t0 < SECS:
            if port == 5007: total += s.send(buf)
            else:
                d = s.recv(65536)
                if not d: break
                total += len(d)
    finally: s.close()
    return total * 8 / (time.perf_counter() - t0) / 1e6
res = {5007: [], 5008: []}
for i in range(N):
    for p in (5007, 5008):
        res[p].append(tcp(p)); time.sleep(2)
for p, name in ((5007, "laptop->ESP"), (5008, "ESP->laptop")):
    print(f"T1 {name}: " + " ".join(f"{x:.1f}" for x in res[p]) + f"  Mbit/s (median {sorted(res[p])[len(res[p])//2]:.1f})")
