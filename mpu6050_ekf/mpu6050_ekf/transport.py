"""Decode 9-field serial packets and map microsecond ticks to ROS time."""
import math


MASK = (1 << 32) - 1


def parse(line):
    fields = line.split(b',')
    if len(fields) != 9:
        raise ValueError('expected 9 CSV fields from MPU6050_100Hz')
    seq, tick, flags = map(int, fields[:3])
    values = tuple(map(float, fields[3:]))
    if not (0 <= seq <= MASK and 0 <= tick <= MASK and 0 <= flags <= 63):
        raise ValueError('invalid sample metadata')
    if not all(math.isfinite(x) and abs(x) <= 50 for x in values):
        raise ValueError('invalid IMU reading')
    return seq, tick, flags, values


class SampleClock:
    """Track microsecond intervals across wrap. Approximate ROS epoch at receipt."""
    def __init__(self):
        self.last = None

    def update(self, seq, tick, now):
        stamp = now
        gap = False
        if self.last is not None:
            prev, us, ns = self.last
            steps = (seq - prev) & MASK
            elapsed = (tick - us) & MASK
            if steps == 0 or elapsed == 0:
                return None, True
            gap = steps != 1 or elapsed > 15000
            if steps < 0x80000000 and elapsed < 500000:
                stamp = ns + elapsed * 1000
                # Track slow clock skew without transferring USB burst jitter.
                # Re-anchor after a major wall-clock discontinuity.
                error = now - stamp
                if abs(error) > 500000000:
                    stamp = now
                    gap = True
                else:
                    stamp += max(-50000, min(50000, error // 100))
            else:
                gap = True
        self.last = seq, tick, stamp
        return stamp, gap
