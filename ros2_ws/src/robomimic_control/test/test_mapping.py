import math

import pytest

from robomimic_control.mapping import ArmMapper, Ema, GripperSwitch, lerp_clamped

NAN = float('nan')


def test_lerp_clamped_maps_and_clamps():
    assert lerp_clamped(5, 0, 10, 100, 200) == 150
    assert lerp_clamped(-5, 0, 10, 100, 200) == 100
    assert lerp_clamped(50, 0, 10, 100, 200) == 200


def test_lerp_clamped_reversed_output_flips_direction():
    assert lerp_clamped(0, 0, 10, 135, 45) == 135
    assert lerp_clamped(10, 0, 10, 135, 45) == 45


def test_ema_converges_without_jumping():
    f = Ema(0.25)
    assert f.update(0.0) == 0.0
    assert f.update(100.0) == pytest.approx(25.0)
    for _ in range(50):
        v = f.update(100.0)
    assert v == pytest.approx(100.0, abs=0.01)


def test_ema_rejects_bad_alpha():
    with pytest.raises(ValueError):
        Ema(0.0)


def test_gripper_hysteresis():
    g = GripperSwitch(close_above=0.6, open_below=0.4)
    assert g.update(0.5) is False   # in the band: stays open
    assert g.update(0.7) is True
    assert g.update(0.5) is True    # in the band: stays closed
    assert g.update(0.3) is False


def _mapper(**kw):
    return ArmMapper(
        human_min=[-45, 0, 0, -60, -90, 0], human_max=[45, 180, 140, 60, 90, 1],
        robot_min=[45, 45, 45, 45, 45, 60], robot_max=[135, 135, 135, 135, 135, 120],
        home=[90, 90, 90, 90, 90, 60], **kw)


def test_mapper_returns_none_when_arm_not_tracked():
    m = _mapper()
    assert m.update([NAN] * 6) is None
    assert m.update([0, NAN, 30, 0, NAN, 0]) is None


def test_mapper_first_sample_maps_directly_and_respects_limits():
    m = _mapper(alpha=1.0, deadband_deg=0.0)
    out = m.update([45, 180, 0, NAN, NAN, 0.0])
    assert out[0] == 135 and out[1] == 135 and out[2] == 45
    assert out[3] == 90 and out[4] == 90  # NaN -> held at home
    assert out[5] == 60                   # open hand -> gripper open


def test_mapper_smooths_and_holds_nan_joints():
    m = _mapper(alpha=0.5, deadband_deg=0.0)
    m.update([0, 90, 70, 0, NAN, 0.0])
    out = m.update([45, 90, 70, NAN, NAN, 1.0])
    assert 90 < out[0] < 135              # moving toward 135, not jumping
    assert out[3] == pytest.approx(90)    # wrist pitch held at last value
    assert out[5] == 120                  # fist -> gripper closed


def test_mapper_deadband_ignores_jitter():
    m = _mapper(alpha=1.0, deadband_deg=2.0)
    first = m.update([0, 90, 70, 0, NAN, 0])
    jitter = m.update([0.5, 90, 70, 0, NAN, 0])  # base moves < 1 deg robot-side
    assert jitter[0] == first[0]


def test_mapper_rejects_wrong_lengths():
    with pytest.raises(ValueError):
        ArmMapper([0] * 5, [1] * 6, [0] * 6, [1] * 6, [0] * 6)
    assert _mapper().update([0, 90, 70]) is None


def test_outputs_are_finite():
    out = _mapper().update([10, 100, 50, 10, NAN, 0.8])
    assert all(math.isfinite(v) for v in out)
