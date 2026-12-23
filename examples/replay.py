"""Replay the 100-second bench recording without ROS or a connected IMU."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'mpu6050_ekf'))
from mpu6050_ekf.attitude import AttitudeEKF, rot, tilt


def main():
    rows = np.loadtxt(ROOT / 'examples' / 'motion.csv', delimiter=',', skiprows=1)
    ekf = AttitudeEKF()
    samples = []
    for row in rows:
        ns = int(row[0])
        if ekf.step(ns, row[1:4], row[4:7]):
            if not np.isclose(np.linalg.norm(ekf.q), 1.0):
                raise RuntimeError('Invalid quaternion')
            samples.append([ns / 1e9, *np.degrees(tilt(rot(ekf.q)[2]))])
    print(f'{len(rows):,} inputs, {len(samples):,} estimates, final status {ekf.status}')
    if not samples:
        raise RuntimeError('No attitude estimates')
    if '--plot' not in sys.argv:
        return
    import matplotlib.pyplot as plt
    t, roll, pitch = np.array(samples).T
    fig, ax = plt.subplots(figsize=(11, 3.8), layout='constrained')
    for line, color, label in [(roll, '#0765A4', 'Roll'), (pitch, '#C64B18', 'Pitch')]:
        ax.plot(t, line, color=color, lw=1.8, label=label)
    ax.set_title('Estimated tilt during a handheld motion test', loc='left',
                 color='#142F40', pad=15, size=16, weight='bold')
    ax.set(xlim=(0, 100), xlabel='Elapsed time (s)', ylabel='Angle (degrees)')
    ax.spines[['right', 'top']].set_visible(False)
    ax.legend(ncol=2, loc='upper left', frameon=False)
    ax.grid(color='#D8E0E6', linewidth=0.6)
    fig.savefig(ROOT / 'docs' / 'motion.png', dpi=150)


if __name__ == '__main__':
    main()
