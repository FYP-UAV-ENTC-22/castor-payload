#!/usr/bin/env python3
"""Talk to the router-test ESP over USB: esp.py [secs] [command ...]. Prints lines for secs.
"time now" sets the ESP clock from this laptop."""
import sys, time, serial
port = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_B8:1F:3F:D7:D3:34-if00"
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 3
cmd = " ".join(sys.argv[2:])
s = serial.Serial(port, 115200, timeout=0.2)
time.sleep(0.3)
if cmd == "time now":   # the laptop's time, taken at the moment it is sent
    cmd = f"time {time.time():.6f}"
if cmd:
    s.write((cmd + "\n").encode())
end = time.time() + secs
while time.time() < end:
    l = s.readline().decode(errors="replace").rstrip()
    if l and not (cmd.startswith("ssid") and "psk" in l.lower()):
        print(time.strftime("%H:%M:%S"), l, flush=True)
