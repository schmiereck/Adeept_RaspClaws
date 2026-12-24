"""Reads the gyro of the MPU6050 often enough and keeps the turned angle.

The status line leaves the robot about five times a second. While walking the
body wobbles much faster than that, so a single value per line says little
about how far the robot really turned. GyroTracker therefore takes 50 values a
second, sums the rotation about the upright axis (z, left is positive) and
keeps the spread of the last moments for the gait calibration.

The zero point is learned by itself whenever the robot stands still.
All rates are in degrees per second, all angles in degrees.
"""
import math
import threading
import time
from collections import deque

RATE_HZ = 50
KEEP_S = 1.0            # how long single values are kept
STATS_S = 0.2           # spread over this time, about one status line
STALE_S = 1.0           # older values are reported as an error
BLOCK_S = 0.5           # standing still is judged on blocks of this length
STILL_STD = 0.5         # a block with less spread on all three axes is a standstill
BIAS_MAX = 10.0         # a larger steady rate is a real rotation
BIAS_JUMP = 1.0         # so is a larger step away from the known zero point ...
BIAS_PATIENCE = 20      # ... unless it stays like that for so many blocks


def _mean_var(values):
    mean = sum(values) / len(values)
    return mean, sum((value - mean) ** 2 for value in values) / len(values)


class GyroTracker:
    """Takes single values (add) and answers what happened (read). Safe to use from several threads."""

    def __init__(self):
        self._lock = threading.Lock()
        self._rows = deque()
        self._block = []
        self._jumps = 0
        self.yaw = 0.0          # turned since the start, not wrapped
        self.bias = None        # zero point of the z axis, None until the first standstill

    def add(self, stamp, x, y, z):
        with self._lock:
            if self._rows:
                last = self._rows[-1]
                if stamp <= last[0]:
                    return
                self.yaw += ((z + last[3]) / 2.0 - (self.bias or 0.0)) * (stamp - last[0])
            self._rows.append((stamp, x, y, z))
            while stamp - self._rows[0][0] > KEEP_S:
                self._rows.popleft()
            self._block.append((x, y, z))
            if len(self._block) >= BLOCK_S * RATE_HZ:
                self._learn_bias()
                self._block = []

    def _learn_bias(self):
        spread = [_mean_var(axis) for axis in zip(*self._block)]
        mean = spread[2][0]
        if any(math.sqrt(var) > STILL_STD for _, var in spread) or abs(mean) > BIAS_MAX:
            self._jumps = 0
            return
        if self.bias is None:
            self.bias = mean
        elif abs(mean - self.bias) <= BIAS_JUMP:
            self.bias += 0.2 * (mean - self.bias)
            self._jumps = 0
        else:
            self._jumps += 1
            if self._jumps >= BIAS_PATIENCE:
                self.bias, self._jumps = mean, 0

    def read(self, now):
        """None without a recent value, else a dict: rate (x, y, z), yaw, stamp, zeroed, stats (n, mean x, mean y, var x, var y)."""
        with self._lock:
            if not self._rows or now - self._rows[-1][0] > STALE_S:
                return None
            stamp, x, y, z = self._rows[-1]
            recent = [row for row in self._rows if stamp - row[0] < STATS_S]
            mean_x, var_x = _mean_var([row[1] for row in recent])
            mean_y, var_y = _mean_var([row[2] for row in recent])
            return {
                'rate': (x, y, z), 'yaw': self.yaw, 'stamp': stamp, 'zeroed': self.bias is not None,
                'stats': (len(recent), mean_x, mean_y, var_x, var_y),
            }


class GyroReader:
    """Background thread: read_rate() -> (x, y, z) in rad/s, as the sensor library gives it."""

    def __init__(self, read_rate, clock=time.monotonic, rate_hz=RATE_HZ):
        self.tracker = GyroTracker()
        self._read_rate = read_rate
        self._clock = clock
        self._period = 1.0 / rate_hz
        self._start_lock = threading.Lock()
        self._thread = None

    def start(self):
        with self._start_lock:
            if self._thread is None:
                self._thread = threading.Thread(target=self._loop, name='gyro', daemon=True)
                self._thread.start()

    def step(self):
        x, y, z = self._read_rate()
        self.tracker.add(self._clock(), math.degrees(x), math.degrees(y), math.degrees(z))

    def _loop(self):
        failing = False
        due = self._clock()
        while True:
            try:
                self.step()
                failing = False
            except Exception as error:
                if not failing:
                    print(f"Error reading gyro: {error}")
                failing = True
                time.sleep(0.2)
            due = max(due + self._period, self._clock())
            time.sleep(max(0.0, due - self._clock()) or 0.001)

    def read(self):
        return self.tracker.read(self._clock())


def format_line(gyro, accel):
    """The MPU part of the status line.

    G: rates now, A: acceleration, Y: turned angle, time of the value on the robot's clock, 1 = zero point known,
    V: number of values, means and variances of the x and y rate since about the last line.
    Older clients read G and A only.
    """
    x, y, z = gyro['rate']
    count, mean_x, mean_y, var_x, var_y = gyro['stats']
    return (f"G:{x:.2f},{y:.2f},{z:.2f} A:{accel[0]:.2f},{accel[1]:.2f},{accel[2]:.2f} "
            f"Y:{gyro['yaw']:.2f},{gyro['stamp']:.3f},{int(gyro['zeroed'])}; "
            f"V:{count},{mean_x:.3f},{mean_y:.3f},{var_x:.3f},{var_y:.3f};")
