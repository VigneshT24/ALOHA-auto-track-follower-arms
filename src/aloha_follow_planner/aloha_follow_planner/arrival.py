"""Encoder-aware arrival checks and bounded position-bias correction (no I/O)."""
import math

ENCODER_STEP = math.pi / 2048


def joint_errors(measured, goal):
    if len(measured) != 6 or len(goal) != 6 or not all(
            math.isfinite(v) for v in [*measured, *goal]):
        raise ValueError('Require six finite measured and goal positions')
    return [b-a for a, b in zip(measured, goal)]


def within_joint_tolerance(measured, goal, tolerance):
    # Nearest representable tolerance; 0.035 rad becomes 23 counts. Never
    # accumulate an extra count on each comparison or relax Cartesian accuracy.
    allowed = math.floor(tolerance / ENCODER_STEP + .5)
    return all(abs(e) <= allowed * ENCODER_STEP + 1e-7
               for e in joint_errors(measured, goal))


def correction_goal(nominal, previous, measured, maximum=.03):
    errors = joint_errors(measured, nominal)
    return [q + max(-maximum, min(maximum, old-q + .5*error))
            for q, old, error in zip(nominal, previous, errors)]


def slew(previous, goal, step=.002):
    return [a + max(-step, min(step, b-a)) for a, b in zip(previous, goal)]
