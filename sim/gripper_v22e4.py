from pathlib import Path

import mujoco
import numpy as np


def apply_v22e4_gripper(spec):
    original = spec.compile()
    folder = Path(__file__).resolve().parent / 'assets' / 'v22e4'
    for mesh in sorted(folder.glob('*.stl')):
        spec.add_mesh(name=f'v22e4_{mesh.stem}', file=str(mesh),
                      scale=[0.001, 0.001, 0.001])

    for side in ('left', 'right'):
        parent = original.body(f'{side}/gripper_base')
        base = spec.body(f'{side}/gripper_base')
        rotation = np.empty(9)
        inverse = np.empty(4)
        mujoco.mju_quat2Mat(rotation, parent.quat)
        mujoco.mju_negQuat(inverse, parent.quat)

        def local_position(x):
            return rotation.reshape(3, 3).T @ (np.array([x, 0.0, 0.0]) - parent.pos)

        # Replace only the fixed servo and rails. Keep the wrist camera and mount.
        for geom in list(base.geoms):
            if geom.meshname in ('vx300s_7_gripper_prop', 'vx300s_7_gripper_bar'):
                spec.delete(geom)

        for part, x in (('base_servo', 0.0), ('base_rails', 0.042825)):
            base.add_geom(
                name=f'{side}/{part}', type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname=f'v22e4_{part}', pos=local_position(x), quat=inverse,
                rgba=[0.16, 0.17, 0.19, 1.0], density=0.0,
                contype=1, conaffinity=1,
            )

        for finger, sign in (('left', 1.0), ('right', -1.0)):
            jaw = spec.body(f'{side}/{finger}_finger_link')
            jaw.pos = local_position(0.0711)
            jaw.quat = inverse
            joint = spec.joint(f'{side}/{finger}_finger')
            joint.axis = [0.0, sign, 0.0]
            joint.range = [0.002, 0.037]

            # Convert Josh's URDF inertia tensor to MuJoCo principal axes.
            if finger == 'left':
                xy, xz, yz, zz = 1.6297e-5, 2.9622e-7, -2.2512e-8, 1.4451e-4
            else:
                xy, xz, yz, zz = -1.6297e-5, 2.9628e-7, 2.2496e-8, 1.4450e-4
            tensor = np.array([
                [2.1222e-5, xy, xz],
                [xy, 1.4104e-4, yz],
                [xz, yz, zz],
            ])
            inertia, axes, orientation = np.empty(3), np.empty(9), np.empty(4)
            mujoco.mju_eig3(inertia, axes, orientation, tensor.ravel())
            jaw.mass = 0.09503
            jaw.ipos = [0.046891, sign * 0.016168, 0.000071]
            jaw.iquat = orientation
            jaw.inertia = inertia

            for geom in list(jaw.geoms):
                spec.delete(geom)

            # All five STL parts share the finger link's local coordinate frame.
            for part in ('rail', 'jaw', 'finger_A', 'finger_B', 'tip_N1'):
                color = [0.84, 0.78, 0.67, 1.0]
                if part == 'rail':
                    color = [0.24, 0.26, 0.29, 1.0]
                jaw.add_geom(
                    name=f'{side}/{finger}_{part}_cad',
                    type=mujoco.mjtGeom.mjGEOM_MESH,
                    meshname=f'v22e4_{finger}_{part}',
                    rgba=color, density=0.0, contype=1, conaffinity=1,
                )

            # The URDF also includes a hidden collision box at the mounting block.
            jaw.add_geom(
                name=f'{side}/{finger}_mount', type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[-0.006, sign * 0.009525, 0.0], size=[0.006, 0.009525, 0.01905],
                rgba=[0.24, 0.26, 0.29, 1.0], density=0.0, contype=1, conaffinity=1,
            )

        spec.actuator(f'{side}/gripper').ctrlrange = [0.003, 0.037]
    