"""Model-based Cartesian checks; these do not measure camera or mechanical error."""
import numpy as np


def tool_position(model, positions, tip, base):
    transforms, _ = model.transforms(positions)
    point = np.linalg.solve(transforms[base], transforms[tip])[:3, 3]
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('Nonfinite tool position from forward kinematics')
    return point


def position_error(model, positions, tip, base, requested):
    measured = tool_position(model, positions, tip, base)
    error = measured - np.asarray(requested, dtype=float)
    return dict(tool_xyz_m=measured.tolist(), target_xyz_m=list(requested),
                error_xyz_m=error.tolist(), error_m=float(np.linalg.norm(error)))
