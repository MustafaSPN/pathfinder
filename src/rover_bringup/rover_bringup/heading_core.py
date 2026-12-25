import math
from collections import deque

EARTH = 6378137.0


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class HeadingFusion:
    # Yalniz jiroskop yokken kullanilir. MK-mini: odom_esp donusu direksiyon acisindan (bisiklet modeli);
    # sert donuste ~%30 fazla (RTK, 2026-12-17), oran aciya bagli olabilir -> sabit carpan konmadi.
    # (Paletli/kaymali surus icin 1/1.32 idi.)
    WHEEL_YAW_SCALE = 1.0
    IMU_TIMEOUT = 0.5
    MAX_STEP = 0.5
    MIN_TRAVEL = 1.5
    MAX_WINDOW = 6.0
    TRAVEL_SIGMA = math.radians(8.0)
    POSITION_NOISE = 0.3
    ANTENNA_MAX_VAR = 0.02
    ANTENNA_SIGMA = math.radians(6.0)
    ANTENNA_SPREAD = math.radians(8.0)
    ANTENNA_WINDOW = 4.0
    ANTENNA_PERIOD = 1.0
    GATE = math.radians(20.0)
    RESET_SPREAD = math.radians(25.0)
    RESET_COUNT = 4
    OUTPUT_FLOOR = math.radians(3.0) ** 2

    def __init__(self):
        self.base = 0.0
        self.offset = None
        self.var = None
        self.gyro = None
        self.gyro_t = None
        self.wheel = None
        self.x = 0.0
        self.y = 0.0
        self.lever = (0.0, 0.0)          # konum anteni, base_link'te (ileri, sol) m
        self.origin = None
        self.track = deque()
        self.antenna = deque()
        self.antenna_used = -1e9
        self.outliers = []
        self.source = 'none'
        self.counts = {'travel': 0, 'antenna': 0, 'travel_rejected': 0, 'antenna_rejected': 0, 'reset': 0}

    def _turn(self, rate, dt):
        if 0.0 < dt < self.MAX_STEP:
            self.base += rate * dt
            if self.var is not None:
                self.var += (math.radians(0.3) ** 2 + (0.05 * rate) ** 2 * dt) * dt

    def on_gyro(self, t, rate):
        if self.gyro_t is not None:
            self._turn(0.5 * (rate + self.gyro), t - self.gyro_t)
        self.gyro, self.gyro_t = rate, t

    def on_wheel(self, t, speed, rate):
        if self.wheel is not None:
            dt = t - self.wheel[0]
            if self.gyro_t is None or t - self.gyro_t > self.IMU_TIMEOUT:
                self._turn(rate * self.WHEEL_YAW_SCALE, dt)
            if 0.0 < dt < self.MAX_STEP:
                step = 0.5 * (speed + self.wheel[1]) * dt
                self.x += step * math.cos(self.base)
                self.y += step * math.sin(self.base)
        self.wheel = (t, speed)

    def on_fix(self, t, lat, lon):
        if self.origin is None:
            self.origin = (lat, lon)
        e = math.radians(lon - self.origin[1]) * EARTH * math.cos(math.radians(self.origin[0]))
        n = math.radians(lat - self.origin[0]) * EARTH
        # GPS antenin yolunu olcer: anten arka akstan uzaktaysa donuste farkli yone gider, ayni nokta karsilastirilir
        c, s_ = math.cos(self.base), math.sin(self.base)
        ax = self.x + self.lever[0] * c - self.lever[1] * s_
        ay = self.y + self.lever[0] * s_ + self.lever[1] * c
        self.track.append((t, e, n, ax, ay))
        while self.track and t - self.track[0][0] > self.MAX_WINDOW:
            self.track.popleft()
        for s in reversed(self.track):
            dx, dy = ax - s[3], ay - s[4]
            travel = math.hypot(dx, dy)
            if travel < self.MIN_TRAVEL:
                continue
            de, dn = e - s[1], n - s[2]
            chord = math.hypot(de, dn)
            if not 0.6 < chord / travel < 1.6:
                return
            sigma = max(self.TRAVEL_SIGMA, math.atan2(self.POSITION_NOISE, chord))
            self._travel(wrap(math.atan2(dn, de) - math.atan2(dy, dx)), sigma * sigma)
            self.track.clear()
            self.track.append((t, e, n, ax, ay))
            return

    def _start(self, offset, var, source):
        self.offset, self.var, self.source = offset, var, source
        self.outliers = []

    def _blend(self, innovation, var):
        k = self.var / (self.var + var)
        self.offset = wrap(self.offset + k * innovation)
        self.var *= 1.0 - k

    def _travel(self, offset, var):
        if self.offset is None:
            self._start(offset, 2.0 * var, 'travel')
            self.counts['travel'] += 1
            return
        d = wrap(offset - self.offset)
        if abs(d) < max(self.GATE, 3.0 * math.sqrt(self.var + var)) or self.source == 'antenna':
            if abs(d) > self.GATE and self.source == 'antenna':
                self._start(offset, 2.0 * var, 'travel')
            else:
                self._blend(d, var)
            self.outliers = []
            self.source = 'travel'
            self.counts['travel'] += 1
            return
        self.counts['travel_rejected'] += 1
        self.outliers = [o for o in self.outliers if abs(wrap(o - offset)) < self.RESET_SPREAD] + [offset]
        if len(self.outliers) >= self.RESET_COUNT:
            mean = math.atan2(sum(map(math.sin, self.outliers)), sum(map(math.cos, self.outliers)))
            self._start(mean, var, 'travel')
            self.counts['reset'] += 1

    def on_antenna(self, t, yaw, var):
        offset = wrap(yaw - self.base)
        if var > self.ANTENNA_MAX_VAR:
            self.antenna.clear()
            self.counts['antenna_rejected'] += 1
            return
        self.antenna.append((t, offset))
        while t - self.antenna[0][0] > self.ANTENNA_WINDOW:
            self.antenna.popleft()
        if t - self.antenna[0][0] < 0.8 * self.ANTENNA_WINDOW or t - self.antenna_used < self.ANTENNA_PERIOD:
            return
        self.antenna_used = t
        if max(abs(wrap(o - offset)) for _, o in self.antenna) > self.ANTENNA_SPREAD:
            self.counts['antenna_rejected'] += 1
            return
        r = max(self.ANTENNA_SIGMA ** 2, 4.0 * var)
        if self.offset is None:
            self._start(offset, math.radians(20.0) ** 2, 'antenna')
        else:
            d = wrap(offset - self.offset)
            if abs(d) > max(self.GATE, 2.0 * math.sqrt(self.var)):
                self.counts['antenna_rejected'] += 1
                return
            self._blend(d, r)
        self.counts['antenna'] += 1

    def output(self):
        if self.offset is None:
            return None
        return wrap(self.base + self.offset), self.var + self.OUTPUT_FLOOR
