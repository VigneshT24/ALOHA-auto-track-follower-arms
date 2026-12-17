import math

import pytest

from aloha.rest_motion import (
    FOLLOWER_REST_POSE,
    counts_to_rad,
    limit_violations,
    min_jerk,
    rest_waypoints,
)


def test_min_jerk_endpoints_and_monotonic():
    assert min_jerk(0) == 0 and min_jerk(1) == pytest.approx(1)
    values = [min_jerk(k / 100) for k in range(101)]
    assert all(b >= a for a, b in zip(values, values[1:]))
    assert min_jerk(-1) == 0 and min_jerk(2) == pytest.approx(1)


def test_min_jerk_zero_velocity_at_ends():
    eps = 1e-3
    assert min_jerk(eps) < 1e-6
    assert 1 - min_jerk(1 - eps) < 1e-6


def test_rest_waypoints_end_at_target_and_peak_speed_is_gentle():
    start = [0.0, -0.96, 1.2, 0.0, -0.3, 0.0]
    steps = 800  # 16 s at 50 Hz
    pts = list(rest_waypoints(start, FOLLOWER_REST_POSE, steps))
    assert len(pts) == steps
    assert pts[-1] == pytest.approx(FOLLOWER_REST_POSE)
    prev, peak = start, 0.0
    for p in pts:
        peak = max(peak, max(abs(a - b) for a, b in zip(p, prev)) / 0.02)
        prev = p
    assert math.degrees(peak) < 12  # deg/s; largest travel is the 1.45 rad wrist move


def test_rest_waypoints_rejects_zero_steps():
    with pytest.raises(ValueError):
        list(rest_waypoints([0] * 6, [1] * 6, 0))


def test_counts_to_rad():
    assert counts_to_rad(2048) == 0
    assert counts_to_rad(841) == pytest.approx(-1.8506, abs=1e-3)


def test_rest_pose_is_inside_follower_limits():
    mins = [0, 841, 898 - 0, 0, 830, 0]
    maxs = [4095, 2867, 3094, 4095, 3504, 4095]
    assert limit_violations(FOLLOWER_REST_POSE, mins, maxs, margin=0.0) == []


def test_limit_violations_detects_original_left_shoulder_fault():
    mins = [0, 841, 898, 0, 830, 0]
    maxs = [4095, 2867, 3094, 4095, 3504, 4095]
    bad = [0.0, counts_to_rad(292), 1.0, 0.0, 0.0, 0.0]  # shoulder read 292 counts, below 841
    found = limit_violations(bad, mins, maxs)
    assert [v[0] for v in found] == [1]
