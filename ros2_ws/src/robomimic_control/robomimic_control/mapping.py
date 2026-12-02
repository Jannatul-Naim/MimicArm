"""Human-to-robot angle mapping. Owner: M4.

Pure Python, no ROS imports, so it can be unit-tested anywhere.

Per joint:  human angle --linear map + clamp--> EMA smoothing --> dead band
Gripper:    grip 0..1 --hysteresis--> fully open or fully closed
NaN input keeps the last output for that joint.
"""

import math

GRIPPER = 5


def lerp_clamped(x, in_lo, in_hi, out_lo, out_hi):
    """Map x from [in_lo, in_hi] to [out_lo, out_hi], clamped to the ends.

    out_lo > out_hi is allowed: it reverses the direction of the joint.
    """
    if in_hi == in_lo:
        return out_lo
    t = (x - in_lo) / (in_hi - in_lo)
    t = min(1.0, max(0.0, t))
    return out_lo + t * (out_hi - out_lo)


class Ema:
    """Exponential moving average: s = alpha * x + (1 - alpha) * s."""

    def __init__(self, alpha):
        if not 0.0 < alpha <= 1.0:
            raise ValueError('alpha must be in (0, 1]')
        self.alpha = alpha
        self.value = None

    def update(self, x):
        self.value = x if self.value is None else self.alpha * x + (1 - self.alpha) * self.value
        return self.value


class GripperSwitch:
    """Open/closed with hysteresis so a half-closed hand doesn't chatter."""

    def __init__(self, close_above=0.6, open_below=0.4):
        if open_below >= close_above:
            raise ValueError('open_below must be lower than close_above')
        self.close_above = close_above
        self.open_below = open_below
        self.closed = False

    def update(self, grip):
        if grip >= self.close_above:
            self.closed = True
        elif grip <= self.open_below:
            self.closed = False
        return self.closed


class ArmMapper:
    """Turns one /human/arm_angles sample into six robot joint angles."""

    # Without these three the arm pose is unknown: treat as tracking lost.
    REQUIRED = (0, 1, 2)

    def __init__(self, human_min, human_max, robot_min, robot_max, home,
                 alpha=0.25, deadband_deg=1.0, grip_close_above=0.6, grip_open_below=0.4):
        lists = (human_min, human_max, robot_min, robot_max, home)
        if any(len(v) != 6 for v in lists):
            raise ValueError('every calibration list needs 6 values')
        self.human_min = list(human_min)
        self.human_max = list(human_max)
        self.robot_min = list(robot_min)
        self.robot_max = list(robot_max)
        self.deadband = deadband_deg
        self.filters = [Ema(alpha) for _ in range(6)]
        self.gripper = GripperSwitch(grip_close_above, grip_open_below)
        self.output = list(home)

    def update(self, human):
        """Return the new 6 robot angles, or None if the arm is not tracked."""
        if len(human) != 6 or any(math.isnan(human[i]) for i in self.REQUIRED):
            return None

        for i, x in enumerate(human):
            if math.isnan(x):
                continue  # hold this joint
            if i == GRIPPER:
                closed = self.gripper.update(x)
                self.output[i] = self.robot_max[i] if closed else self.robot_min[i]
                continue
            target = lerp_clamped(x, self.human_min[i], self.human_max[i],
                                  self.robot_min[i], self.robot_max[i])
            smooth = self.filters[i].update(target)
            if abs(smooth - self.output[i]) >= self.deadband:
                self.output[i] = smooth
        return list(self.output)
