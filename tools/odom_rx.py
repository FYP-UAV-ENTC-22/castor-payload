# Runs INSIDE castor-system-1 on a Pi (ROS sourced): subscribe /payload/vehicle/odom for SECS.
# Clock offset to the ESP from its SNTP server (Pi clocks are not synced), so the delay is
# the real one-way delay: Pi arrival time (on the ESP's clock) - header.stamp (ESP clock).
import sys, time, socket, struct, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 30
ESP = "192.168.4.1"; NTP = 2208988800

def ntp_offset(n=8):
    best = None
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(1)
    for _ in range(n):
        t1 = time.time()
        q = bytearray(48); q[0] = 0x23
        sec, frac = int(t1) + NTP, int((t1 % 1) * 2**32); q[40:48] = struct.pack("!II", sec, frac)
        try: s.sendto(q, (ESP, 123)); r, _ = s.recvfrom(64)
        except OSError: continue
        t4 = time.time()
        if r[1] == 16: return None, "ESP time not set"
        ts = lambda o: struct.unpack("!I", r[o:o+4])[0] - NTP + struct.unpack("!I", r[o+4:o+8])[0] / 2**32
        t2, t3 = ts(32), ts(40); d = (t4 - t1) - (t3 - t2); off = ((t2 - t1) + (t3 - t4)) / 2
        if best is None or d < best[1]: best = (off, d)
        time.sleep(0.05)
    return (best[0], f"offset {best[0]*1000:+.1f} ms (rtt {best[1]*1000:.1f} ms)") if best else (None, "no SNTP answer")

off, info = ntp_offset()
rclpy.init(); n = rclpy.create_node("esp_odom_probe")
rows = []
def cb(m):
    rows.append((time.time(), int(m.pose.covariance[0]), m.header.stamp.sec + m.header.stamp.nanosec / 1e9))
n.create_subscription(Odometry, "/payload/vehicle/odom", cb,
                      QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST))
end = time.monotonic() + SECS
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.05)
off2, _ = ntp_offset(4)
def pct(x, p): x = sorted(x); return x[min(len(x) - 1, int(p / 100 * len(x)))] if x else float("nan")
if len(rows) < 2: print("RESULT none received", len(rows), info); sys.exit()
seqs = [r[1] for r in rows]; uniq = set(seqs)
dup = len(seqs) - len(uniq); lost = (max(uniq) - min(uniq) + 1) - len(uniq)
ooo = sum(1 for a, b in zip(seqs, seqs[1:]) if b < a)
ts = [r[0] for r in rows]; gaps = [(b - a) * 1000 for a, b in zip(ts, ts[1:])]
res = (f"RESULT msgs {len(uniq)} rate {len(uniq)/(ts[-1]-ts[0]):.1f} Hz lost {lost} dup {dup} out-of-order {ooo} | "
       f"gap ms p50 {pct(gaps,50):.1f} p99 {pct(gaps,99):.1f} max {max(gaps):.1f} >100ms {sum(g>100 for g in gaps)}")
if off is not None:
    o = (off + off2) / 2 if off2 is not None else off
    age = [((t + o) - st) * 1000 for t, s, st in rows]
    res += (f" | one-way delay ms p50 {pct(age,50):.1f} p99 {pct(age,99):.1f} max {max(age):.1f}, "
            f"older than 100 ms: {sum(a>100 for a in age)} | clock {info}, drift {((off2 or off)-off)*1000:+.1f} ms")
    edges = [0, 1, 2, 3, 5, 10, 20, 50, 100, 1e9]
    res += "\nHIST " + " ".join(f"{'%g-%g' % (a, b) if b < 1e9 else '>%g' % a}ms:{100*sum(a <= x < b for x in age)/len(age):.2f}%"
                         for a, b in zip(edges, edges[1:]))
else:
    res += f" | no absolute delay: {info}"
print(res)
