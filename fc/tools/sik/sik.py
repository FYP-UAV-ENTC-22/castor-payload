"""Minimal SiK radio AT-command helper."""
import time, serial

BAUDS = [57600, 115200, 38400, 19200, 9600, 230400]

class Sik:
    def __init__(self, port):
        self.port = port
        self.s = None
        self.baud = None

    def _try(self, baud):
        try:
            s = serial.Serial(self.port, baud, timeout=0.6)
        except Exception:
            return None
        time.sleep(0.2); s.reset_input_buffer()
        # SiK needs ~1s silence, then +++ with no newline, then ~1s silence
        time.sleep(1.2)
        s.write(b"+++"); s.flush()
        time.sleep(1.2)
        resp = s.read(64)
        if b"OK" in resp:
            self.s = s; self.baud = baud
            return s
        s.close()
        return None

    def connect(self):
        for b in BAUDS:
            if self._try(b):
                return True
        return False

    def cmd(self, c, wait=0.6, size=4096):
        self.s.reset_input_buffer()
        self.s.write((c + "\r\n").encode()); self.s.flush()
        time.sleep(wait)
        return self.s.read(size).decode("utf-8", "replace")

    def close(self):
        if self.s:
            try:
                self.s.write(b"ATO\r\n"); self.s.flush(); time.sleep(0.2)
            except Exception: pass
            self.s.close()

REG_NAMES = {
 0:"FORMAT",1:"SERIAL_SPEED",2:"AIR_SPEED",3:"NETID",4:"TXPOWER",5:"ECC",
 6:"MAVLINK",7:"OPPRESEND",8:"MIN_FREQ",9:"MAX_FREQ",10:"NUM_CHANNELS",
 11:"DUTY_CYCLE",12:"LBT_RSSI",13:"MANCHESTER",14:"RTSCTS",15:"MAX_WINDOW"}
