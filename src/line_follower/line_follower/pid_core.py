"""Logika PID line follower (murni Python, bisa diuji tanpa ROS)."""
import math


def _clamp(value, low, high):
    return max(low, min(high, value))


class PidCore:
    """Ubah error garis (-1 kiri .. +1 kanan, NaN = hilang) menjadi (linear, angular)."""

    TRACKING = 'TRACKING'
    GAP = 'GAP'
    SEARCH = 'SEARCH'
    CORNER = 'CORNER'

    def __init__(self, linear_speed=0.15, min_speed=0.05, slow_gain=0.5,
                 kp=1.5, ki=0.0, kd=0.3, max_angular=2.0, search_speed=0.5,
                 gap_tolerance=0.8, integral_limit=1.0, gap_distance=0.30,
                 corner_error=0.3, corner_memory=0.6, corner_time=4.0):
        self.linear_speed = linear_speed
        self.min_speed = min_speed
        self.slow_gain = slow_gain
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_angular = max_angular
        self.search_speed = search_speed
        self.gap_tolerance = gap_tolerance
        self.integral_limit = integral_limit
        self.gap_distance = gap_distance
        self.corner_error = corner_error      # |error| minimal agar dianggap 'garis condong ke satu sisi'
        self.corner_memory = corner_memory    # detik: sisi terakhir masih dipercaya
        self.corner_time = corner_time        # detik maksimal membelok pelan sebelum SEARCH
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None
        self.last_error = 0.0
        self.last_linear = 0.0
        self.gap_speed = 0.0
        self.side_error = 0.0
        self.side_time = None
        self.corner_dir = 0.0
        self.lost_since = None
        self.state = self.TRACKING

    def update(self, error, now):
        """error: float atau NaN, now: detik. Kembalikan (linear_x, angular_z)."""
        if math.isnan(error):
            return self._lost(now)

        self.lost_since = None
        self.state = self.TRACKING

        dt = 0.0 if self.prev_time is None else now - self.prev_time
        if dt > 0.5:          # data lama/terputus: jangan pakai untuk turunan
            dt = 0.0
        deriv = (error - self.prev_error) / dt if dt > 1e-3 else 0.0
        self.integral = _clamp(self.integral + error * dt,
                               -self.integral_limit, self.integral_limit)

        angular = -(self.kp * error + self.ki * self.integral + self.kd * deriv)
        angular = _clamp(angular, -self.max_angular, self.max_angular)
        low = min(self.min_speed, self.linear_speed)
        linear = max(low, self.linear_speed * (1.0 - self.slow_gain * abs(error)))

        self.prev_error = error
        self.prev_time = now
        self.last_error = error
        self.last_linear = linear
        if abs(error) >= self.corner_error:
            self.side_error = error
            self.side_time = now
        return linear, angular

    def _lost(self, now):
        if self.lost_since is None:
            self.lost_since = now
            self.gap_speed = max(self.last_linear, min(self.min_speed, self.linear_speed))
            # garis hilang tepat setelah condong ke satu sisi -> tikungan tajam, bukan celah
            recent = self.side_time is not None and now - self.side_time < self.corner_memory
            self.corner_dir = -math.copysign(1.0, self.side_error) if recent else 0.0
        self.integral = 0.0
        self.prev_time = None
        lost_for = now - self.lost_since

        if self.corner_dir != 0.0:
            if lost_for < self.corner_time:
                # tikungan: maju pelan sambil membelok ke sisi garis terakhir (tidak putar balik)
                self.state = self.CORNER
                return min(self.min_speed, self.linear_speed), self.corner_dir * self.search_speed * 1.5
            self.state = self.SEARCH
            return 0.0, self.corner_dir * self.search_speed

        # celah = lurus pada kecepatan yang sama sepanjang gap_distance
        limit = max(self.gap_tolerance, self.gap_distance / max(self.gap_speed, 1e-3))
        if lost_for < limit:
            self.state = self.GAP
            return self.gap_speed, 0.0
        self.state = self.SEARCH
        return 0.0, -math.copysign(self.search_speed, self.last_error)
