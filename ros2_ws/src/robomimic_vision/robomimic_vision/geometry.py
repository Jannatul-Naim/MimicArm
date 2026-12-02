"""Arm and hand geometry from 2D landmarks. Owner: M3.

Pure NumPy, no ROS or MediaPipe imports, so it can be unit-tested anywhere.
All points are (x, y) in image pixels, y pointing down.

Output of ``arm_angles`` (the /human/arm_angles layout):
    [base, shoulder, elbow, wrist_pitch, wrist_roll, grip]
    base        deg  wrist left/right of the shoulder, about -63..+63
    shoulder    deg  0 = arm hanging down, 90 = out to the side, 180 = straight up
    elbow       deg  0 = straight arm, grows as the elbow bends
    wrist_pitch deg  hand bent relative to the forearm, signed
    wrist_roll  deg  NaN for now (planned for Update 2)
    grip        0..1 0 = open hand, 1 = fist
NaN means "not measured this frame"; the motion mapper keeps the last value.
"""

import math

import numpy as np

NAN = float('nan')

# MediaPipe Hands landmark indices
HAND_WRIST = 0
HAND_MIDDLE_MCP = 9
HAND_FINGERTIPS = (8, 12, 16, 20)

# Fingertip-to-wrist distance / palm length for an open hand and a fist.
GRIP_OPEN_RATIO = 1.8
GRIP_CLOSED_RATIO = 1.0


def _vec(a, b):
    """Vector from point a to point b."""
    return np.asarray(b, dtype=float) - np.asarray(a, dtype=float)


def angle_between(v1, v2):
    """Unsigned angle between two vectors in degrees (0..180)."""
    v1 = np.asarray(v1, dtype=float)
    v2 = np.asarray(v2, dtype=float)
    n1 = np.linalg.norm(v1)
    n2 = np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return NAN
    cos_t = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
    return math.degrees(math.acos(cos_t))


def signed_angle(v_from, v_to):
    """Signed angle from v_from to v_to in degrees (-180..180]."""
    v_from = np.asarray(v_from, dtype=float)
    v_to = np.asarray(v_to, dtype=float)
    if np.linalg.norm(v_from) < 1e-9 or np.linalg.norm(v_to) < 1e-9:
        return NAN
    cross = v_from[0] * v_to[1] - v_from[1] * v_to[0]
    dot = float(np.dot(v_from, v_to))
    return math.degrees(math.atan2(cross, dot))


def shoulder_elevation(shoulder, elbow, hip):
    """Angle between the torso (shoulder->hip) and the upper arm (shoulder->elbow)."""
    return angle_between(_vec(shoulder, hip), _vec(shoulder, elbow))


def elbow_flex(shoulder, elbow, wrist):
    """0 for a straight arm, larger as the elbow bends."""
    inner = angle_between(_vec(elbow, shoulder), _vec(elbow, wrist))
    return 180.0 - inner


def base_yaw(shoulder, wrist, other_shoulder):
    """How far the wrist is left/right of the shoulder, as an angle.

    The sideways offset is scaled by twice the shoulder width so the result
    does not change with distance from the camera.
    """
    width = np.linalg.norm(_vec(shoulder, other_shoulder))
    if width < 1e-9:
        return NAN
    dx = float(wrist[0]) - float(shoulder[0])
    return math.degrees(math.atan2(dx, 2.0 * width))


def wrist_pitch(elbow, wrist, hand):
    """Signed bend of the hand (wrist->middle knuckle) against the forearm."""
    if hand is None:
        return NAN
    return signed_angle(_vec(elbow, wrist), _vec(hand[HAND_WRIST], hand[HAND_MIDDLE_MCP]))


def grip_closure(hand):
    """0 = open hand, 1 = closed fist, from fingertip distances to the wrist."""
    if hand is None:
        return NAN
    hand = np.asarray(hand, dtype=float)
    palm = np.linalg.norm(hand[HAND_MIDDLE_MCP] - hand[HAND_WRIST])
    if palm < 1e-9:
        return NAN
    tips = np.linalg.norm(hand[list(HAND_FINGERTIPS)] - hand[HAND_WRIST], axis=1)
    ratio = float(np.mean(tips)) / palm
    closed = (GRIP_OPEN_RATIO - ratio) / (GRIP_OPEN_RATIO - GRIP_CLOSED_RATIO)
    return float(np.clip(closed, 0.0, 1.0))


def pick_hand(hands, wrist, max_dist):
    """Choose the detected hand whose wrist is closest to the pose's wrist.

    MediaPipe's left/right hand labels assume a mirrored (selfie) image, so
    matching by position is more reliable than trusting the label.
    """
    best = None
    best_d = max_dist
    for hand in hands:
        d = float(np.linalg.norm(_vec(wrist, hand[HAND_WRIST])))
        if d < best_d:
            best, best_d = hand, d
    return best


def arm_angles(shoulder, elbow, wrist, hip, other_shoulder, hand=None):
    """All six /human/arm_angles values for one frame."""
    return [
        base_yaw(shoulder, wrist, other_shoulder),
        shoulder_elevation(shoulder, elbow, hip),
        elbow_flex(shoulder, elbow, wrist),
        wrist_pitch(elbow, wrist, hand),
        NAN,  # wrist roll: Update 2
        grip_closure(hand),
    ]
