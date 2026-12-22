"""Replace the wrist-mounted D405 with the D435i enclosure approximation."""
from pathlib import Path

import mujoco
import numpy as np


def apply_d435_camera(spec):
    mesh_file = Path(__file__).parent / 'assets/d435_simplified.stl'
    spec.add_mesh(name='d435_solid', file=str(mesh_file))

    # Align the D435 mesh axes with the original D405 mounting frame.
    alignment = np.array([np.sqrt(0.5), np.sqrt(0.5), 0.0, 0.0])

    for side in ('left', 'right'):
        wrist = spec.body(f'{side}/gripper_base')

        # The old bracket has a square cradle shaped specifically for the D405.
        # Remove it so the larger D435i does not intersect its cradle.
        for geom in list(wrist.geoms):
            if geom.meshname == 'vx300s_7_gripper_wrist_mount':
                spec.delete(geom)

        for geom in list(wrist.geoms):
            if geom.meshname != 'd405_solid':
                continue

            mount_quat = geom.quat.copy()
            mount_quat /= np.linalg.norm(mount_quat)

            if geom.contype == 0 and geom.conaffinity == 0:
                corrected = np.empty(4)
                mujoco.mju_mulQuat(corrected, mount_quat, alignment)

                geom.quat = corrected
                geom.meshname = 'd435_solid'
                geom.name = f'{side}/d435_visual'
                geom.material = ''
                geom.rgba = [0.65, 0.67, 0.70, 1.0]
            else:
                # Center a 90 x 25 x 25 mm collision box behind the front face.
                rotation = np.empty(9)
                mujoco.mju_quat2Mat(rotation, mount_quat)
                rotation = rotation.reshape(3, 3)

                # Approximate a support connecting the wrist to the rear face.
                # Its tip sits behind the enclosure rather than wrapping it.
                rear_support = geom.pos + rotation @ np.array([0.0, 0.0, -0.031])
                wrist.add_geom(
                    name=f'{side}/d435_mount',
                    type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                    fromto=[0.0, -0.03525, -0.0227, *rear_support],
                    size=[0.006],
                    rgba=[0.12, 0.12, 0.12, 1.0],
                    contype=1,
                    conaffinity=1,
                    group=2,
                )
                geom.pos = geom.pos + rotation @ np.array([
                    0.0, 0.0, -0.0125
                ])
                geom.quat = mount_quat
                geom.type = mujoco.mjtGeom.mjGEOM_BOX
                geom.meshname = ''
                geom.size = [0.045, 0.0125, 0.0125]
                geom.name = f'{side}/d435_collision'
