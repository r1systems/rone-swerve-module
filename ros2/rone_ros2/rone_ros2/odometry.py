"""Measured wheel odometry with conservative timestamp alignment.

Positions are wheel radians, steering is a bounded physical angle. Each encoder
sample has its own timestamp. All channels are interpolated to a shared time;
commands never enter this estimator. No sensor fusion is performed.
"""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Sample:
    stamp: float
    position: float
    velocity: float = 0.0


@dataclass(frozen=True)
class Estimate:
    stamp: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


def solve3(matrix, vector):
    """Pivoted 3x3 solve; reject degenerate chassis geometry."""
    a = [list(row) + [value] for row, value in zip(matrix, vector)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda row: abs(a[row][col]))
        if abs(a[pivot][col]) < 1e-12:
            raise ValueError("Odometry needs at least two distinct module positions")
        a[col], a[pivot] = a[pivot], a[col]
        divisor = a[col][col]
        a[col] = [value / divisor for value in a[col]]
        for row in range(3):
            if row != col:
                divisor = a[row][col]
                a[row] = [x - divisor * y for x, y in zip(a[row], a[col])]
    return tuple(a[row][3] for row in range(3))


class WheelOdometry:
    def __init__(self, modules, feedback_timeout=0.25, max_speed=2.0,
                 max_steering_rate=8.0, max_step=0.25):
        self.modules = list(modules)
        if len(self.modules) < 2:
            raise ValueError("Vehicle odometry needs at least two modules")
        self.timeout, self.max_speed = feedback_timeout, max_speed
        self.max_steering_rate, self.max_step = max_steering_rate, max_step
        self.history = {f"{m['name']}_{kind}_joint": deque(maxlen=128)
                        for m in self.modules for kind in ("steering", "drive")}
        self.normal = [[0.0] * 3 for _ in range(3)]
        for m in self.modules:
            for row in ((1.0, 0.0, -m["y_m"]), (0.0, 1.0, m["x_m"])):
                for i in range(3):
                    for j in range(3):
                        self.normal[i][j] += row[i] * row[j]
        solve3(self.normal, [0.0] * 3)
        self.x = self.y = self.yaw = 0.0
        self.previous = None
        self.status = "waiting_for_feedback"

    def invalidate(self, reason="feedback_reset"):
        self.previous = None
        for queue in self.history.values():
            queue.clear()
        self.status = reason

    def push(self, name, stamp, position, velocity=0.0):
        if name not in self.history:
            return False
        if not all(math.isfinite(x) for x in (stamp, position, velocity)):
            self.invalidate("invalid_feedback")
            return False
        queue = self.history[name]
        if queue and stamp < queue[-1].stamp:
            self.invalidate("time_reset")
            queue = self.history[name]
        if queue and stamp == queue[-1].stamp:
            return False  # Republished old telemetry must not become a new sample.
        queue.append(Sample(stamp, position, velocity))
        return True

    @staticmethod
    def interpolate(queue, stamp):
        if not queue or stamp < queue[0].stamp or stamp > queue[-1].stamp:
            return None
        for first, second in zip(queue, list(queue)[1:]):
            if first.stamp <= stamp <= second.stamp:
                t = (stamp - first.stamp) / (second.stamp - first.stamp)
                return Sample(stamp, first.position + t * (second.position - first.position),
                              first.velocity + t * (second.velocity - first.velocity))
        return queue[-1]

    def update(self, now):
        if not math.isfinite(now):
            self.invalidate("invalid_clock")
            return None
        if any(not q for q in self.history.values()):
            return None
        newest = [q[-1].stamp for q in self.history.values()]
        if any(stamp > now + 0.001 for stamp in newest):
            self.invalidate("time_reset")
            return None
        if now - min(newest) > self.timeout:
            self.previous = None  # Never bridge an unobserved interval on recovery.
            self.status = "stale_feedback"
            return None
        stamp = min(newest)
        aligned = {name: self.interpolate(queue, stamp) for name, queue in self.history.items()}
        if any(value is None for value in aligned.values()):
            self.status = "aligning_feedback"
            return None
        if self.previous is None:
            self.previous = (stamp, aligned)
            self.status = "reference_initialized"
            return None
        last_stamp, last = self.previous
        dt = stamp - last_stamp
        if dt <= 0:
            return None
        self.previous = (stamp, aligned)
        if dt > self.max_step:
            self.status = "feedback_gap"
            return None
        rhs = [0.0] * 3
        for m in self.modules:
            steering = f"{m['name']}_steering_joint"
            drive = f"{m['name']}_drive_joint"
            ds = (aligned[drive].position - last[drive].position) * m["wheel_radius_m"]
            da = aligned[steering].position - last[steering].position
            # Position jumps are not motion: hold pose and acquire a new baseline.
            if abs(ds) > self.max_speed * dt * 1.5 + 1e-5 or abs(da) > self.max_steering_rate * dt * 1.5 + 1e-5:
                self.status = "encoder_discontinuity"
                return None
            expected = 0.5 * (aligned[drive].velocity + last[drive].velocity) * m["wheel_radius_m"] * dt
            if abs(ds - expected) > max(0.02, self.max_speed * dt * 0.5):
                self.status = "encoder_velocity_disagreement"
                return None
            angle = 0.5 * (aligned[steering].position + last[steering].position)
            wx, wy = ds * math.cos(angle), ds * math.sin(angle)
            rhs[0] += wx
            rhs[1] += wy
            rhs[2] += -m["y_m"] * wx + m["x_m"] * wy
        dx, dy, dyaw = solve3(self.normal, rhs)
        # SE(2) exponential integrates simultaneous translation and rotation.
        if abs(dyaw) < 1e-9:
            body_x, body_y = dx, dy
        else:
            a, b = math.sin(dyaw) / dyaw, (1.0 - math.cos(dyaw)) / dyaw
            body_x, body_y = a * dx - b * dy, b * dx + a * dy
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * body_x - s * body_y
        self.y += s * body_x + c * body_y
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.status = "ok"
        return Estimate(stamp, self.x, self.y, self.yaw, dx / dt, dy / dt, dyaw / dt)
