"""Multiplicative EKF with right attitude errors and gyro bias.

The quaternion maps body to local world in xyzw order. The 6x6 covariance
covers small rotation errors in the body frame and gyro bias errors.
"""
from collections import deque
import math

import numpy as np


RECOVERY_SPEED = 1.0
G = 9.80442
# Per-sample variances measured with this board at 100 Hz.
ACC_VAR = [2.061425395e-04, 1.888349646e-04, 4.351426824e-04]
GYRO_VAR = [2.120710495e-07, 2.783593517e-07, 2.838625845e-07]
I3 = np.eye(3)
I6 = np.eye(6)


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def multiply(a, b):
    v, w = a[:3], a[3]
    u, s = b[:3], b[3]
    q = np.r_[w*u + s*v + np.cross(v, u), w*s - v @ u]
    return q / np.linalg.norm(q)


def exp_q(v):
    """Rotation vector in radians to a unit quaternion."""
    theta = np.linalg.norm(v)
    scale = 0.5 if theta < 1e-10 else math.sin(theta/2) / theta
    return np.r_[scale*v, math.cos(theta/2)]


def rot(q):
    S = skew(q[:3])
    return I3 + 2*q[3]*S + 2*S@S


def right_jacobian(v):
    angle = np.linalg.norm(v)
    A = skew(v)
    if angle < 1e-4:
        return I3 - 0.5*A + A@A/6
    return I3 - (1-math.cos(angle))/angle**2*A + (angle-math.sin(angle))/angle**3*(A@A)


def tilt_q(roll, pitch):
    """Initial attitude with ZYX Euler yaw set to zero."""
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    return np.array([sr*cp, cr*sp, -sr*sp, cr*cp])


def tilt(up):
    x, y, z = up
    return math.atan2(y, z), math.atan2(-x, math.hypot(y, z))


def swing_to_up(up, previous=None):
    """Shortest rotation mapping a body up vector onto world Z.

    Uses no heading and stays continuous across vertical X and Y.
    For a perfectly upside-down sensor every horizontal rotation axis works.
    Prefer the preceding axis at that one pose. Near inversion the axis
    is sensitive to noise. Euler yaw need not be zero for compound tilts.
    """
    x, y, z = up
    radius = math.hypot(x, y)
    if radius < 1e-10:
        if z >= 0:
            return np.array([0., 0., 0., 1.])
        if previous is not None:
            length = math.hypot(*previous[:2])
            if length > 1e-9:
                return np.r_[previous[:2]/length, 0., 0.]
        return np.array([1., 0., 0., 0.])
    half = 0.5*math.atan2(radius, z)
    scale = math.sin(half)/radius
    return np.array([y*scale, -x*scale, 0., math.cos(half)])


def covariance(values, fallback):
    """Use valid, symmetric, positive definite ROS covariance or the bag baseline."""
    if values is not None:
        C = np.asarray(values, dtype=float).reshape(3, 3)
        if (np.isfinite(C).all() and np.allclose(C, C.T, atol=1e-12)
                and np.linalg.eigvalsh(C)[0] > 0):
            return (C + C.T)/2
    return np.diag(fallback)


class AttitudeEKF:
    def __init__(self, gravity=G, init_samples=20, bias_rw=2e-5,
                 accel_gate=0.12, tilt_noise=0.012, max_gap=0.5,
                 recovery_speed=RECOVERY_SPEED):
        # bias_rw in (rad/s)/sqrt(s), tilt_noise in rad. Both are tuning choices.
        if (not all(map(math.isfinite, (gravity, bias_rw, accel_gate, tilt_noise, max_gap)))
                or min(gravity, max_gap, tilt_noise) <= 0 or bias_rw < 0
                or not 0 < accel_gate < 1 or init_samples < 1):
            raise ValueError("Invalid EKF parameters")
        if not 0.2 <= recovery_speed <= 2.0:
            raise ValueError("recovery_speed must be between 0.2 and 2.0")
        self.recovery_speed = float(recovery_speed)
        self.g = gravity
        self.n = int(init_samples)
        self.bias_rw = bias_rw
        self.gate = accel_gate
        self.tilt_noise = tilt_noise
        self.max_gap = max_gap
        self.reset()

    def reset(self):
        self.recovery_elapsed = 0.0
        self.remaining_tilt = 0.0
        self.quiet = deque(maxlen=512)
        self.bootstrap = deque(maxlen=self.n)
        self.last_ns = None
        self.last_gyro = None
        self.q = None
        self.bias = np.zeros(3)
        self.P = np.zeros((6, 6))
        self.status = "hold still for startup"

    def _initialize(self, a, w, Ca, Cw):
        if abs(np.linalg.norm(a)/self.g-1) > 0.05 or np.linalg.norm(w) > 0.08:
            self.bootstrap.clear()
            self.status = "waiting for stationary IMU"
            return False
        self.bootstrap.append(np.r_[a, w])
        if len(self.bootstrap) < self.n:
            self.status = f"initializing {len(self.bootstrap)}/{self.n}"
            return False
        samples = np.asarray(self.bootstrap)
        if (np.max(samples[:, :3].std(axis=0)) > 0.15
                or np.max(samples[:, 3:].std(axis=0)) > 0.012):
            self.status = "waiting for stable readings"
            return False
        self.q = tilt_q(*tilt(samples[:, :3].mean(axis=0)))
        self.bias = samples[:, 3:].mean(axis=0)
        h = rot(self.q)[2, :]
        # Initial heading defines our local reference. No north information.
        A = skew(h)/self.g
        self.P[:3, :3] = A@Ca@A.T/self.n + I3*1e-6
        self.P[3:, 3:] = Cw/self.n + I3*(0.0004**2)
        self.status = "initialized"
        return True

    def _predict(self, w, dt, Cw):
        # Integrate all three body rates, including Z during coupled motion.
        d = (w - self.bias)*dt
        dq = exp_q(d)
        self.q = multiply(self.q, dq)
        J = right_jacobian(d)
        F = I6.copy()
        F[:3, :3] = rot(dq).T
        F[:3, 3:] = -J*dt
        # Sampled gyro noise and small-step approximation to continuous bias walk.
        Q = np.zeros((6, 6))
        b2 = self.bias_rw**2
        Q[:3, :3] = dt**2*(J@Cw@J.T) + b2*dt**3/3*I3
        Q[:3, 3:] = Q[3:, :3] = -b2*dt**2/2*I3
        Q[3:, 3:] = b2*dt*I3
        self.P = F@self.P@F.T + Q
        self.P = (self.P + self.P.T)*0.5

    def _rest_direction(self, a, w, dt):
        """Heuristic for a handheld IMU. Sustained acceleration can mimic rest."""
        # Require both a time span and enough distinct samples.
        if dt > 0.15:
            self.quiet.clear()
        if (abs(np.linalg.norm(a)-self.g) > 0.30 or
                np.linalg.norm(w-self.bias) > 0.045):
            self.quiet.clear()
            return None
        self.quiet.append((self.last_ns, a.copy(), w.copy()))
        cutoff = self.last_ns-800_000_000
        while len(self.quiet) > 1 and self.quiet[1][0] <= cutoff:
            self.quiet.popleft()
        if len(self.quiet) < 12 or self.quiet[0][0] > cutoff:
            return None
        acc = np.array([item[1] for item in self.quiet])
        gyro = np.array([item[2] for item in self.quiet])
        mean = acc.mean(axis=0)
        magnitude = np.linalg.norm(mean)
        if (abs(magnitude-self.g) > 0.12 or
                acc.std(axis=0).max() > 0.09 or
                gyro.std(axis=0).max() > 0.009 or
                np.linalg.norm(gyro.mean(axis=0)-self.bias) > 0.012):
            return None
        return mean/magnitude

    def _recover(self, direction, dt):
        """Apply a bounded extra tilt correction only while the IMU is still.

        This is a recovery heuristic outside the normal EKF update. Each
        step uses the current measured gravity. Nothing targets level by
        default, so the board can settle at any tilt. Resume regular fusion
        immediately if the rest detector loses confidence.
        """
        if direction is None:
            self.recovery_elapsed = 0.0
            return False

        # Gravity disagreement as a world-frame shortest rotation.
        delta = swing_to_up(rot(self.q) @ direction)
        length = np.linalg.norm(delta[:3])
        angle = 2.0*math.atan2(length, delta[3])
        active = self.recovery_elapsed > 0.0
        if angle <= math.radians(0.18 if active else 0.8):
            self.recovery_elapsed = 0.0
            self.remaining_tilt = 0.0
            if active:
                self.status = 'tilt recovery complete'
                return True  # No final snap. Resume the regular update next sample.
            return False

        # At default speed, ease in over 0.35 s. Limit the correction to
        # 15 deg/s and ease out with a time constant of about 0.8 s.
        # Cap the effective interval to prevent a catch-up step after jitter.
        period = min(dt, 0.065) * self.recovery_speed
        t = min(1.0, (self.recovery_elapsed + 0.5*period)/0.35)
        ramp = t*t*(3.0 - 2.0*t)
        self.recovery_elapsed += period
        limit = math.radians(15.0)
        rate = limit*math.tanh(angle/(limit*0.8))
        increment = min(angle, rate*period*ramp)
        self.q = multiply(exp_q(delta[:3]*(increment/length)), self.q)
        self.remaining_tilt = angle-increment

        # The moving average reuses samples. Avoid treating it as a new
        # independent EKF measurement every cycle. Keep prediction covariance
        # and gyro bias, and report the unresolved tilt separately below.
        self.status = 'recovering tilt at rest'
        return True

    def orientation_covariance(self):
        """Add an uncertainty allowance while a known tilt error is unresolved."""
        C = self.P[:3, :3].copy()
        if self.remaining_tilt > 0.0:
            up = rot(self.q)[2]
            C += self.remaining_tilt**2 * (I3 - np.outer(up, up))
        return C

    def _correct(self, a, Ca, at_rest=False):
        norm = np.linalg.norm(a)
        err = abs(norm/self.g - 1)
        if err >= self.gate:
            self.status = "gyro only: acceleration gate"
            return
        z = a/norm
        M = rot(self.q)
        h = M[2, :]       # world up expressed in the body
        T = M[:2, :]      # orthonormal basis perpendicular to h
        if h @ z < 0.0:
            self.status = "gyro only: inconsistent gravity"
            return
        residual = T @ (z-h)
        H = np.zeros((2, 6))
        H[:, :3] = T @ skew(h)
        D = T @ (I3 - np.outer(z, z))/norm
        # Downweight likely dynamic acceleration. A norm gate alone is imperfect.
        if at_rest:
            # At rest trust the sensor more, keeping a small modeling floor.
            R = D@Ca@D.T + np.eye(2)*min(self.tilt_noise, 0.003)**2
        else:
            R = D@Ca@D.T + np.eye(2)*(self.tilt_noise**2 + (0.75*err)**2)
        S = H@self.P@H.T + R
        # Robustly reduce the influence of a large directional innovation.
        nis = float(residual @ np.linalg.solve(S, residual))
        if nis > 13.82:
            R *= min(nis/13.82, 100.)
            S = H@self.P@H.T + R
        K = np.linalg.solve(S, H@self.P).T
        dx = K@residual
        self.q = multiply(self.q, exp_q(dx[:3]))
        self.bias += dx[3:]
        # Joseph update, then reset the local error coordinates after injection.
        A = I6 - K@H
        P = A@self.P@A.T + K@R@K.T
        reset = I6.copy()
        reset[:3, :3] = right_jacobian(dx[:3])
        P = reset@P@reset.T
        self.P = (P + P.T)/2
        self.status = "downweighted" if nis > 13.82 else "fused"

    def step(self, stamp_ns, accel, gyro, accel_cov=None, gyro_cov=None):
        """One raw sample. True when a new estimate can be published."""
        a, w = np.asarray(accel, dtype=float), np.asarray(gyro, dtype=float)
        if not np.isfinite(a).all() or not np.isfinite(w).all():
            self.quiet.clear()
            self.status = "invalid IMU sample"
            return False
        if self.last_ns is not None:
            dt = (int(stamp_ns) - self.last_ns)*1e-9
            if dt == 0:
                self.status = "duplicate stamp"
                return False
            if dt < 0 or dt > self.max_gap:
                self.reset()
        self.last_ns = int(stamp_ns)
        Ca = covariance(accel_cov, ACC_VAR)
        Cw = covariance(gyro_cov, GYRO_VAR)
        if self.q is None:
            self.last_gyro = w.copy()
            return self._initialize(a, w, Ca, Cw)
        # Trapezoidal rate integration between consecutive sensor stamps.
        # Q uses the per-sample noise model as a small-step approximation.
        self._predict(0.5*(self.last_gyro + w), dt, Cw)
        self.last_gyro = w.copy()
        direction = self._rest_direction(a, w, dt)
        if self._recover(direction, dt):
            return True
        self._correct(a, Ca, at_rest=direction is not None)
        return True
