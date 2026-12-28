"""The real parts, spoken to in their own bytes: bus servos (Feetech STS3215), a laser scanner (RPLIDAR C1) and a camera.

Nothing here knows about the task. Everything takes an already opened `port` with write(bytes), read(n) and reset_input_buffer(),
so that bench.py can stand in for the hardware byte by byte.
"""
import threading
import time

import numpy as np


class Fault(Exception):
    """Something is wrong with the machine. Whoever catches it has to stop the wheels."""


def open_port(name, baud, timeout):
    import serial                                                       # pyserial; only the real robot needs it
    return serial.Serial(name, baud, timeout=timeout)


# -- servos -------------------------------------------------------------------------------------------------------------
# Addresses in the servo's memory. Two-byte values have the low byte first; signs are a bit of their own, not two's complement.
MODEL, DELAY, TOP_TORQUE, P, D, I, MODE, TORQUE, ACCEL, GOAL, SPEED, LIMIT, LOCK, STATE = 3, 7, 16, 21, 22, 23, 33, 40, 41, 42, 46, 48, 55, 56
STS3215 = 777                                   # what the servo gives as its model number
CENTRE = 128                                    # written to TORQUE: "where you are now is the middle, 2048"
WORDS = {0: "voltage", 1: "angle sensor", 2: "too hot", 3: "too much current", 5: "overloaded"}


def signed(low, high, bit):
    v = low | high << 8
    return -(v & (1 << bit) - 1) if v >> bit & 1 else v & (1 << bit) - 1


def unsigned(v, bit):
    v = int(round(v))
    v = max(-(1 << bit) + 1, min((1 << bit) - 1, v))
    v = abs(v) | (v < 0) << bit
    return bytes((v & 255, v >> 8))


class Bus:
    """One chain of servos. Every reply is checked, and asked for again when it was garbled."""
    PING, READ, WRITE, SYNC_READ, SYNC_WRITE = 1, 2, 3, 0x82, 0x83

    def __init__(self, port, name="bus"):
        self.port, self.name, self.lock = port, name, threading.RLock()
        self.lost = 0                                                   # replies that had to be asked for again

    @staticmethod
    def packet(who, what, data=b""):
        body = bytes((who, len(data) + 2, what)) + bytes(data)
        return b"\xff\xff" + body + bytes((~sum(body) & 255,))

    def send(self, who, what, data=b""):
        self.port.reset_input_buffer()
        self.port.write(self.packet(who, what, data))

    def reply(self, n):
        """(id, error, data) of the next reply, which should carry n bytes. None when it does not come or is garbled."""
        got = self.port.read(n + 6)
        if len(got) < n + 6 or got[:2] != b"\xff\xff" or got[3] != n + 2 or ~sum(got[2:-1]) & 255 != got[-1]:
            return None
        return got[2], got[4], got[5:-1]

    def ask(self, who, what, data=b"", n=0, tries=3):
        with self.lock:
            for _ in range(tries):
                self.send(who, what, data)
                r = self.reply(n)
                if r and r[0] == who:
                    self.grumble(who, r[1])
                    return r[2]
                self.lost += 1
        raise Fault(f"{self.name}: servo {who} does not answer")

    def grumble(self, who, error):
        if error:
            raise Fault(f"{self.name}: servo {who} reports: " + (", ".join(w for b, w in WORDS.items() if error >> b & 1) or f"error {error}"))

    def there(self, who):
        try:
            self.ask(who, self.PING, tries=2)
            return True
        except Fault as e:
            return "reports" in str(e)

    def read(self, who, at, n=1):
        return self.ask(who, self.READ, (at, n), n)

    def write(self, who, at, data):
        self.ask(who, self.WRITE, bytes((at, *data)))

    def set_for_good(self, who, at, data):
        """Write to memory that outlives switching off, but only if it holds something else: it wears out."""
        if self.read(who, at, len(data)) != bytes(data):
            self.write(who, LOCK, (0,))
            self.write(who, at, data)
            self.write(who, LOCK, (1,))
            if self.read(who, at, len(data)) != bytes(data):
                raise Fault(f"{self.name}: servo {who} did not take the setting at address {at}")

    def read_all(self, ids, at, n):
        """The same stretch of memory from several servos with one question."""
        out, left = {}, list(ids)
        with self.lock:
            for _ in range(4):
                self.send(254, self.SYNC_READ, (at, n, *left))
                for _ in left:
                    r = self.reply(n)
                    if r is None:
                        break
                    if r[0] in left:
                        self.grumble(r[0], r[1])
                        out[r[0]] = r[2]
                left = [k for k in ids if k not in out]
                if not left:
                    return out
                self.lost += 1
        raise Fault(f"{self.name}: no answer from servo {', '.join(map(str, left))}")

    def write_all(self, at, values):
        """{id: bytes} to the same address of several servos at once. They do not confirm this."""
        n = len(next(iter(values.values())))
        with self.lock:
            self.send(254, self.SYNC_WRITE, bytes((at, n)) + b"".join(bytes((k, *v)) for k, v in values.items()))


def state(raw):
    """What STATE, 15 bytes, says."""
    return dict(at=signed(raw[0], raw[1], 15), speed=signed(raw[2], raw[3], 15), load=signed(raw[4], raw[5], 10) / 1000, volts=raw[6] / 10, heat=raw[7], error=raw[9], amps=abs(signed(raw[13], raw[14], 15)) * 0.0065)


# -- laser scanner --------------------------------------------------------------------------------------------------------
class Lidar:
    """RPLIDAR in its plain mode: five bytes per reading. Call `poll` often; it only picks up what has arrived."""
    STOP, SCAN, HEAD = b"\xa5\x25", b"\xa5\x20", b"\xa5\x5a\x05\x00\x00\x40\x81"

    def __init__(self, port):
        self.port, self.rest, self.seen, self.last = port, b"", [], None
        port.write(self.STOP)
        self.started = False

    def start(self):
        self.port.reset_input_buffer()
        self.port.write(self.SCAN)
        self.rest, self.started = b"", False

    def stop(self):
        self.port.write(self.STOP)

    def poll(self, now, keep=0.5):
        """Take in what has come since the last call; readings of the last `keep` seconds stay in `seen` as (time, angle, metres),
        the angle in radians clockwise from the scanner's own front."""
        late = self.last is not None and now - self.last > 0.1          # the buffer has filled up meanwhile: no telling when each reading was taken
        since, self.last = self.last, now
        self.rest += self.port.read(self.port.in_waiting)
        if not self.started:
            k = self.rest.find(self.HEAD)
            if k < 0:
                self.rest = self.rest[-6:]
                return
            self.rest, self.started = self.rest[k + 7:], True
        b, i, got = self.rest, 0, []
        while i + 5 <= len(b):
            if (b[i] & 1) == (b[i] >> 1 & 1) or not b[i + 1] & 1:         # not the beginning of a reading: a byte got lost, look for the next one
                i += 1
                continue
            far = (b[i + 3] | b[i + 4] << 8) / 4000
            if far > 0:
                got.append((np.deg2rad((b[i + 1] >> 1 | b[i + 2] << 7) / 64), far))
            i += 5
        self.rest = b[i:]
        if since is None or late:
            self.seen = []
            return
        n = len(got)
        self.seen = [k for k in self.seen if k[0] > now - keep] + [(since + (now - since) * (j + 1) / n, *g) for j, g in enumerate(got)]


# -- camera -----------------------------------------------------------------------------------------------------------------
class Camera:
    """An ordinary USB camera. A thread keeps taking pictures, so that the newest one is at hand and not one from the queue.
    zoom: how much longer the lens is than the one the networks learned with; the picture is scaled to look as if it were that one."""

    def __init__(self, device, zoom=1.0, delay=0.08, focus=0, size=(640, 360)):
        import cv2                                                      # opencv-python; only the real robot needs it
        self.cv, self.zoom, self.delay, self.size = cv2, zoom, delay, size
        self.film = cv2.VideoCapture(device)
        for k, v in ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")), (cv2.CAP_PROP_FRAME_WIDTH, 1280), (cv2.CAP_PROP_FRAME_HEIGHT, 720), (cv2.CAP_PROP_FPS, 30), (cv2.CAP_PROP_AUTOFOCUS, 0), (cv2.CAP_PROP_FOCUS, focus)):
            self.film.set(k, v)
        ok, raw = self.film.read()
        if not ok:
            raise Fault("the camera gives no picture")
        if raw.shape[1] * 9 != raw.shape[0] * 16:
            raise Fault(f"the camera gives {raw.shape[1]} x {raw.shape[0]}, but 1280 x 720 is needed")
        self.new, self.on = None, True
        self.thread = threading.Thread(target=self.roll, daemon=True)
        self.thread.start()

    def roll(self):
        while self.on:
            ok, raw = self.film.read()
            if ok:
                self.new = (time.monotonic() - self.delay, raw)

    def latest(self, after):
        """(when it was taken, picture as 360 x 640 x 3, red first), or None when there is none newer than `after`."""
        new = self.new
        if new is None or new[0] <= after:
            return None
        w, h = self.size
        k = w / new[1].shape[1] / self.zoom
        move = np.array([[k, 0, w / 2 - k * new[1].shape[1] / 2], [0, k, h / 2 - k * new[1].shape[0] / 2]])
        small = self.cv.warpAffine(self.cv.GaussianBlur(new[1], (3, 3), 0), move, (w, h), flags=self.cv.INTER_LINEAR)
        return new[0], small[:, :, ::-1].astype(np.float32)

    def close(self):
        self.on = False
        self.thread.join(2)
        self.film.release()
