# Copyright 2025 Marc Duclusaud & Grégoire Passault

# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:

#     http://www.apache.org/licenses/LICENSE-2.0

import numpy as np

#: Maximum commanded joint excursion for every trajectory [rad].
#: 85 degrees leaves margin for the bench clearance checklist.
MAX_ANGLE_DEG = 85.0
MAX_ANGLE = np.deg2rad(MAX_ANGLE_DEG)

#: Peak of the raw sin_sin expression before scaling to MAX_ANGLE.
_SIN_SIN_RAW_PEAK = 1.760


def cubic_interpolate(keyframes: list, t: float) -> float:
    """Interpolate a scalar signal through a list of keyframes with cubic splines.

    Each keyframe is a triplet ``(t, x, x')`` where ``t`` is the time, ``x``
    the value, and ``x'`` the desired first derivative at that point.

    :param keyframes: List of ``[t, x, dx/dt]`` triplets, sorted by time.
    :param t: Query time.
    :returns: Interpolated value at time ``t``.
    """
    if t < keyframes[0][0]:
        return keyframes[0][1]
    if t > keyframes[-1][0]:
        return keyframes[-1][1]

    for i in range(len(keyframes) - 1):
        if keyframes[i][0] <= t <= keyframes[i + 1][0]:
            t0, x0, x0p = keyframes[i]
            t1, x1, x1p = keyframes[i + 1]

            A = [
                [1, t0, t0**2, t0**3],
                [0, 1, 2 * t0, 3 * t0**2],
                [1, t1, t1**2, t1**3],
                [0, 1, 2 * t1, 3 * t1**2],
            ]
            b = [x0, x0p, x1, x1p]
            w = np.linalg.solve(A, b)

            return w[0] + w[1] * t + w[2] * t**2 + w[3] * t**3


class Trajectory:
    """Abstract base class for identification trajectories.

    A trajectory is a callable that maps a time ``t`` to a target angle and a
    torque-enable flag.  All built-in trajectories run for 6 seconds.
    """

    duration: float = None

    def __call__(self, t: float) -> tuple[float, bool]:
        """Return ``(angle [rad], torque_enable)`` at time ``t``.

        :param t: Time since the start of the trajectory [s].
        """
        raise NotImplementedError


class LiftAndDrop(Trajectory):
    """Cubic move to -85 deg over 2 s, then torque disabled (gravity drop).

    Useful for identifying backdrivability and Stribeck effects at very low
    speed, as the arm falls freely under gravity after the motor is released.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        keyframes = [[0.0, 0.0, 0.0], [2.0, -MAX_ANGLE, 0.0]]
        angle = cubic_interpolate(keyframes, t)
        enable = t < 2.0
        return angle, enable


class SinusTimeSquare(Trajectory):
    """Progressively faster sinusoidal trajectory: :math:`\\sin(t^2)`.

    General-purpose trajectory that sweeps a wide velocity range in a single
    run.  Recommended as the primary identification trajectory.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        return np.sin(t**2), True


class UpAndDown(Trajectory):
    """Slow cubic path 0 -> +85 deg -> 0.8 * 85 deg.

    Emphasises static friction and load-dependent effects at low to medium
    speed.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        keyframes = [
            [0.0, 0.0, 0.0],
            [3.0, MAX_ANGLE, 0.0],
            [6.0, 0.8 * MAX_ANGLE, 0.0],
        ]
        return cubic_interpolate(keyframes, t), True

class HalfSine(Trajectory):
    """Slow half-sine path 0 -> +85 deg.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        return np.sin(t/2) * MAX_ANGLE, True
    
class Steps(Trajectory):
    """Steps
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        stages = [
            [0, 0],
            [1, 0.75],
            [2.5, MAX_ANGLE],
            [4, 0.75],
            [5, 0],
            [6, 0]
        ]
        for i in range(len(stages) - 1):
            if stages[i][0] <= t <= stages[i + 1][0]:
                return stages[i][1], True

class SinSin(Trajectory):
    """Multi-frequency trajectory, scaled to stay within +/-85 deg.

    The raw expression is
    :math:`\\sin(t)\\cdot\\pi/2 + \\sin(5t)\\cdot 0.5\\cdot\\sin(2t)`,
    whose peak is about 1.759 rad; it is scaled by ``MAX_ANGLE / 1.760`` so the
    shape is preserved while the excursion stays within the 85 deg limit.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        raw = np.sin(t) * np.pi / 2 + np.sin(5.0 * t) * 0.5 * np.sin(t * 2.0)
        return raw * (MAX_ANGLE / _SIN_SIN_RAW_PEAK), True


class Nothing(Trajectory):
    """Zero torque for the full duration (pure gravity response).

    Useful to isolate backdrivability and measure passive dynamics.
    """

    duration = 6.0

    def __call__(self, t: float) -> tuple[float, bool]:
        return 0.0, False


#: Registry of all built-in trajectories, keyed by name.
#: Pass one of these names to the ``--trajectory`` argument of the recording scripts.
trajectories: dict[str, Trajectory] = {
    "lift_and_drop": LiftAndDrop(),
    "sin_time_square": SinusTimeSquare(),
    "up_and_down": UpAndDown(),
    "sin_sin": SinSin(),
    "half_sine": HalfSine(),
    "steps": Steps(),
    "nothing": Nothing(),
}

if __name__ == "__main__":
    import matplotlib.pyplot as plt

    trajectory = LiftAndDrop()

    ts = np.linspace(0.0, 5.0, 1000)
    xs = [trajectory(t)[0] for t in ts]
    en = [trajectory(t)[1] for t in ts]

    plt.plot(ts, xs, label="Angle")
    plt.fill_between(
        ts, min(xs), max(xs), en, alpha=0.2, color="green", label="Torque enable"
    )
    plt.xlabel("Time (s)")
    plt.ylabel("Angle (rad)")
    plt.legend()
    plt.grid()
    plt.show()
