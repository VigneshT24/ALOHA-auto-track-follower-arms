"""Pure-Python helpers for teleop start/stop safety. No ROS imports, so they are unit-testable."""
import math

# Folded rest pose for the followers, just inside the shoulder/elbow joint limits
# (shoulder min -1.85 rad, elbow max 1.60 rad), gripper pointing down.
FOLLOWER_REST_POSE = [0.0, -1.78, 1.55, 0.0, -1.75, 0.0]
REST_MOVING_TIME = 16.0  # seconds
LIMIT_MARGIN_RAD = 0.10


def min_jerk(tau: float) -> float:
    """Minimum-jerk blend: 0 at tau=0, 1 at tau=1, zero velocity and acceleration at both ends."""
    tau = min(1.0, max(0.0, tau))
    return tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)


def rest_waypoints(start, target, steps: int):
    """Yield `steps` setpoints from `start` to `target` along a minimum-jerk curve (last one is `target`)."""
    if steps < 1:
        raise ValueError('steps must be >= 1')
    for k in range(1, steps + 1):
        s = min_jerk(k / steps)
        yield [a + s * (b - a) for a, b in zip(start, target)]


def counts_to_rad(count: int) -> float:
    """Dynamixel XM position counts (reported frame, after drive mode and homing) to joint radians."""
    return (count - 2048) * 2 * math.pi / 4096


def limit_violations(positions, min_counts, max_counts, margin: float = LIMIT_MARGIN_RAD):
    """Return [(joint_index, position_rad, low_rad, high_rad)] for joints outside their motor limits.

    `margin` is allowed overshoot in radians (arms rest slightly against their stops).
    """
    out = []
    for i, (p, lo, hi) in enumerate(zip(positions, min_counts, max_counts)):
        low, high = counts_to_rad(lo), counts_to_rad(hi)
        if not (low - margin <= p <= high + margin):
            out.append((i, p, low, high))
    return out
