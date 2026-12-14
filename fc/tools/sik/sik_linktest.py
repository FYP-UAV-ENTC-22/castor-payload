import sys, time, serial
a_port, b_port = sys.argv[1], sys.argv[2]
a = serial.Serial(a_port, 57600, timeout=1)
b = serial.Serial(b_port, 57600, timeout=1)
time.sleep(2.0)          # let radios settle out of any AT mode
a.reset_input_buffer(); b.reset_input_buffer()

def test(src, dst, src_name, dst_name):
    msg = b"LINKTEST-" + src_name.encode() + b"-0123456789\r\n"
    src.reset_input_buffer(); dst.reset_input_buffer()
    src.write(msg); src.flush()
    got = bytearray(); t0 = time.time()
    while time.time() - t0 < 4:
        d = dst.read(256)
        if d: got += d
        if b"LINKTEST" in got: break
    ok = b"LINKTEST" in got
    print(f"  {src_name} -> {dst_name}: {'OK' if ok else 'NO DATA'}   received {len(got)} bytes")
    if got: print(f"      {bytes(got[:60])!r}")
    return ok

print("=== over-the-air link test ===")
r1 = test(a, b, "USB0", "USB1")
time.sleep(0.5)
r2 = test(b, a, "USB1", "USB0")
a.close(); b.close()
print()
if r1 and r2:
    print("RESULT: RADIOS ARE PAIRED AND LINKED (bidirectional)")
elif r1 or r2:
    print("RESULT: one direction only - marginal link")
else:
    print("RESULT: NOT LINKED - no data crossed the air")
