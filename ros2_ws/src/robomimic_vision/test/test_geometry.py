import math

import numpy as np
import pytest

from robomimic_vision import geometry as g

# A person facing the camera; image y points down. Their right shoulder is
# on the image's left side.
SHOULDER = np.array([200.0, 200.0])
OTHER_SHOULDER = np.array([300.0, 200.0])
HIP = np.array([200.0, 400.0])


def test_shoulder_arm_down_is_zero():
    assert g.shoulder_elevation(SHOULDER, [200, 300], HIP) == pytest.approx(0.0)


def test_shoulder_arm_out_to_side_is_90():
    assert g.shoulder_elevation(SHOULDER, [100, 200], HIP) == pytest.approx(90.0)


def test_shoulder_arm_straight_up_is_180():
    assert g.shoulder_elevation(SHOULDER, [200, 100], HIP) == pytest.approx(180.0)


def test_elbow_straight_is_zero_and_right_angle_is_90():
    assert g.elbow_flex(SHOULDER, [100, 200], [0, 200]) == pytest.approx(0.0)
    assert g.elbow_flex(SHOULDER, [100, 200], [100, 100]) == pytest.approx(90.0)


def test_base_yaw_sign_and_scale_invariance():
    left = g.base_yaw(SHOULDER, [100, 300], OTHER_SHOULDER)
    right = g.base_yaw(SHOULDER, [300, 300], OTHER_SHOULDER)
    assert left < 0 < right
    assert g.base_yaw(SHOULDER, [200, 300], OTHER_SHOULDER) == pytest.approx(0.0)
    # Same pose twice as far from the camera -> same angle.
    far = g.base_yaw(SHOULDER / 2, np.array([100, 300]) / 2, OTHER_SHOULDER / 2)
    assert far == pytest.approx(left)


def _hand(finger_len):
    """Hand pointing up the image: wrist at origin, palm length 10."""
    hand = np.zeros((21, 2))
    hand[g.HAND_MIDDLE_MCP] = [0, -10]
    for tip in g.HAND_FINGERTIPS:
        hand[tip] = [0, -finger_len]
    return hand


def test_grip_open_and_closed():
    assert g.grip_closure(_hand(20)) == pytest.approx(0.0)  # ratio 2.0 > open
    assert g.grip_closure(_hand(9)) == pytest.approx(1.0)   # ratio 0.9 < closed
    assert 0.0 < g.grip_closure(_hand(14)) < 1.0


def test_wrist_pitch_straight_hand_is_zero():
    elbow, wrist = [0, 100], [0, 0]  # forearm pointing up the image
    assert g.wrist_pitch(elbow, wrist, _hand(20)) == pytest.approx(0.0)


def test_missing_hand_gives_nan():
    angles = g.arm_angles(SHOULDER, [100, 200], [0, 200], HIP, OTHER_SHOULDER, None)
    assert len(angles) == 6
    assert not math.isnan(angles[1])
    assert math.isnan(angles[3]) and math.isnan(angles[4]) and math.isnan(angles[5])


def test_pick_hand_chooses_nearest_within_limit():
    near = _hand(20) + [105, 5]
    far = _hand(20) + [500, 500]
    assert g.pick_hand([far, near], [100, 0], max_dist=50) is near
    assert g.pick_hand([far], [100, 0], max_dist=50) is None
