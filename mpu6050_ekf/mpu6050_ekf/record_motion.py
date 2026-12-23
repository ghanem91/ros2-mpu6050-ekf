#!/usr/bin/env python3
"""Guided 100 Hz test. Run from a terminal with the ROS workspace sourced."""
import csv
import io
import json
import math
from pathlib import Path
from datetime import datetime
from statistics import median
import time
from zipfile import ZipFile, ZIP_DEFLATED

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt64MultiArray, String
from geometry_msgs.msg import Vector3Stamped

REST = 'Leave flat and completely still.'
PLAN = [
    ('baseline', 10, REST),
    ('slide_x', 8, 'Slide forward/back three times along sensor X. Keep flat, no turning.'),
    ('rest_x', 6, REST),
    ('slide_y', 8, 'Slide left/right three times along sensor Y. Same distance and speed.'),
    ('rest_y', 6, REST),
    ('slow_roll', 8, 'Slowly roll about X to about 30 degrees and return flat.'),
    ('rest_roll', 6, REST),
    ('quick_roll', 8, 'Roll about X and back three times briskly. Finish flat.'),
    ('rest_quick_roll', 7, REST),
    ('quick_pitch', 8, 'Pitch about Y and back three times briskly. Finish flat.'),
    ('rest_quick_pitch', 7, REST),
    ('reproduce', 8, 'Repeat the motion that caused drift. Avoid impacts. Finish flat.'),
    ('final_rest', 10, REST),
]
DURATION = sum(p[1] for p in PLAN)
HEADERS = {
    'raw': 'stamp_ns,rx_s,step,ax,ay,az,gx,gy,gz,ax_var,ay_var,az_var,gx_var,gy_var,gz_var',
    'filtered': 'stamp_ns,rx_s,step,qx,qy,qz,qw',
    'info': 'stamp_ns,rx_s,step,seq,tick_us,near_rail_mask',
    'bias': 'stamp_ns,rx_s,step,bx,by,bz',
    'tilt': 'stamp_ns,rx_s,step,roll_deg,pitch_deg',
    'status': 'rx_s,step,status',
}


def ns(m):
    return m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec


def xyz(v):
    return [v.x, v.y, v.z]


def variances(m):
    return [m.linear_acceleration_covariance[i] for i in (0, 4, 8)] + [
        m.angular_velocity_covariance[i] for i in (0, 4, 8)]


def stage(t):
    for name, duration, _ in PLAN:
        if t < duration:
            return name
        t -= duration
    return 'end'


def summary(rows, complete):
    raw = rows['raw']
    stamps = [r[0] for r in raw]
    filtered = {r[0] for r in rows['filtered']}
    info = {r[0]: r[3:] for r in rows['info']}
    ticks = [info[s] for s in stamps if s in info]
    intervals = [((b[1]-a[1]) & 0xffffffff)/1000 for a, b in zip(ticks, ticks[1:])]
    result = dict(complete=complete, counts={k: len(v) for k, v in rows.items()},
                  unique_raw=len(set(stamps)), matched_ekf=len(set(stamps) & filtered),
                  matched_info=len(ticks), plan=PLAN,
                  serial_sequence_discontinuities=sum(((b[0]-a[0]) & 0xffffffff) != 1
                                                      for a, b in zip(ticks, ticks[1:])),
                  tick_gaps_over_15ms=sum(x > 15 for x in intervals),
                  near_rail_counts_ax_ay_az_gx_gy_gz=[
                      sum(bool(item[2] & (1 << i)) for item in ticks) for i in range(6)])
    if intervals:
        result.update(median_tick_ms=median(intervals), max_tick_ms=max(intervals))
    if len(stamps) >= 2 and stamps[-1] > stamps[0]:
        result['rate_hz'] = (len(stamps)-1)*1e9/(stamps[-1]-stamps[0])
    result['phases'] = {}
    for name, _, _ in PLAN:
        part = [r for r in raw if r[2] == name]
        if part:
            result['phases'][name] = dict(
                samples=len(part),
                peak_abs_accel_m_s2=[max(abs(r[i]) for r in part) for i in (3, 4, 5)],
                peak_abs_rate_deg_s=[math.degrees(max(abs(r[i]) for r in part))
                                     for i in (6, 7, 8)])
    return result


def save(rows, complete, folder):
    out = folder / (datetime.now().strftime('imu_motion_%Y%m%d_%H%M%S_%f') + '.zip')
    stats = summary(rows, complete)
    with ZipFile(out, 'x', compression=ZIP_DEFLATED) as z:
        for name, lines in rows.items():
            data = io.StringIO()
            data.write(HEADERS[name] + '\n')
            csv.writer(data).writerows(lines)
            z.writestr(name+'.csv', data.getvalue())
        z.writestr('summary.json', json.dumps(stats, indent=2))
    print(f"\nRaw {len(rows['raw'])}, EKF matches {stats['matched_ekf']}, "
          f"rate {stats.get('rate_hz', 0):.2f} Hz, "
          f"median Arduino interval {stats.get('median_tick_ms', 0):.3f} ms")
    print('Intervals above 15 ms:', stats['tick_gaps_over_15ms'])
    print('Near-limit counts [ax ay az gx gy gz]:', stats['near_rail_counts_ax_ay_az_gx_gy_gz'])
    print('Saved' if complete else 'Saved partial test', out)
    return out


def run(node, rows):
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    start = None
    last = {}
    warmup = []

    def add(name, values):
        now = time.monotonic()
        last[name] = now
        if start is None:
            if name == 'raw':
                warmup.append(values[0])
            return
        t = now - start
        if name == 'status':
            rows[name].append([t, stage(t), *values])
        elif name != 'raw' or t < DURATION:
            rows[name].append([values[0], t, stage(t), *values[1:]])

    node.create_subscription(Imu, '/imu/data_raw', lambda m: add('raw', [
        ns(m), *xyz(m.linear_acceleration), *xyz(m.angular_velocity), *variances(m)]), qos)
    node.create_subscription(Imu, '/imu/ekf/data', lambda m: add('filtered', [
        ns(m), *xyz(m.orientation), m.orientation.w]), qos)
    node.create_subscription(UInt64MultiArray, '/imu/sample_info',
                             lambda m: add('info', list(m.data)) if len(m.data) == 4 else None, qos)
    node.create_subscription(Vector3Stamped, '/imu/ekf/bias',
                             lambda m: add('bias', [ns(m), *xyz(m.vector)]), qos)
    node.create_subscription(Vector3Stamped, '/imu/ekf/tilt_deg',
                             lambda m: add('tilt', [ns(m), m.vector.x, m.vector.y]), qos)
    node.create_subscription(String, '/imu/ekf/status', lambda m: add('status', [m.data]), qos)
    required = ('raw', 'info', 'filtered')
    print('Keep still. Checking the 100 Hz station and EKF for up to 45 seconds.')
    deadline = time.monotonic() + 45
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        missing = [k for k in required if k not in last or now - last[k] > 0.5]
        if not missing and len(warmup) >= 101:
            break
        if now >= deadline:
            print('Check launch and firmware. Missing or stale streams:', missing or 'too few samples')
            return False
    if not rclpy.ok():
        return False
    span = warmup[-1] - warmup[-101]
    hz = 1e11 / span if span > 0 else 0
    print(f'Observed {hz:.2f} Hz')
    if not 90 <= hz <= 110:
        print('Expected about 100 Hz. Check firmware, driver and duplicate publishers.')
        return False
    print(f'Follow the prompts for {DURATION} seconds.')
    start = time.monotonic()
    end = start
    for name, duration, instruction in PLAN:
        print(f'\n{instruction}', flush=True)
        end += duration
        remaining = None
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = time.monotonic()
            if any(now - last[key] > 1 for key in required):
                print('Stream interrupted. Check USB and launch.')
                return False
            left = math.ceil(end - now)
            if left != remaining:
                print(f'  {left:2d} s remaining', end='\r', flush=True)
                remaining = left
    while time.monotonic() < end + .15:
        rclpy.spin_once(node, timeout_sec=0.01)
    return True


def main():
    rclpy.init()
    node = rclpy.create_node('imu_motion_recorder')
    rows = {key: [] for key in HEADERS}
    complete = False
    try:
        complete = run(node, rows)
    except (KeyboardInterrupt, ExternalShutdownException):
        print('Recording interrupted.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if rows['raw']:
            save(rows, complete, Path.cwd())


if __name__ == '__main__':
    main()
