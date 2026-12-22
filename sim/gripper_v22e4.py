import mujoco
import numpy as np


def apply_v22e4_gripper(spec):
    """Replace the Menagerie fingers with the V2.2E4 URDF approximation."""

    original = spec.compile()

    # Distance from gripper_link to the jaw mounting position
    seat_position = np.array([0.0711, 0.0, 0.0])

    for side in ('left', 'right'):
        parent = original.body(f'{side}/gripper_base')

        rotation = np.empty(9)
        inverse = np.empty(4)

        mujoco.mju_quat2Mat(rotation, parent.quat)
        mujoco.mju_negQuat(inverse, parent.quat)

        for finger, sign in (('left', 1.0), ('right', -1.0)):
            jaw = spec.body(f'{side}/{finger}_finger_link')

            # Convert the URDF mounting position to the MuJoCo parent frame
            jaw.pos = rotation.reshape(3, 3).T @ (seat_position - parent.pos)
            jaw.quat = inverse

            # Mass and inertia supplied in the custom gripper URDF
            jaw.mass = 0.0943
            jaw.ipos = [0.06625, sign * 0.01915, 0.0]
            jaw.iquat = [1.0, 0.0, 0.0, 0.0]
            jaw.inertia = [2.6064e-5, 1.4860e-4, 1.5338e-4]

            # Remove the original Menagerie finger geometry
            for geom in list(jaw.geoms):
                spec.delete(geom)

            joint = spec.joint(f'{side}/{finger}_finger')
            joint.axis = [0.0, sign, 0.0]
            joint.range = [0.002, 0.037]

            # Approximate geometry from the supplied URDF.
            # MuJoCo box sizes are half-dimensions.
            boxes = (
                ('jaw',
                 [0.06125, sign * 0.01915, 0.0],
                 [0.06125, 0.02215, 0.0184]),

                ('tip',
                 [0.1275, 0.0, 0.0],
                 [0.005, 0.003, 0.006]),

                ('mount',
                 [-0.006, sign * 0.009525, 0.0],
                 [0.006, 0.009525, 0.01905])
            )

            for name, position, size in boxes:
                jaw.add_geom(
                    name=f'{side}/{finger}_{name}',
                    type=mujoco.mjtGeom.mjGEOM_BOX,
                    pos=position,
                    size=size,
                    rgba=[0.84, 0.78, 0.67, 1.0],
                    contype=1,
                    conaffinity=1
                )

        # The estimated fingertips touch at 3 mm of finger travel.
        spec.actuator(f'{side}/gripper').ctrlrange = [0.003, 0.037]
