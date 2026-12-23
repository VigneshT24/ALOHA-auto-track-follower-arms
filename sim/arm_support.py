from pathlib import Path
import mujoco

def add_arm_supports(spec, base_seperation):
    # mesh_file = Path(__file__).parent / 'assets/arm_extender_support_2.stl/'
    mesh_file = Path(__file__).parent / 'assets/arm_extended_support_2.stl/'
    spec.add_mesh(name='arm_support_solid', file=str(mesh_file), scale=[0.001, 0.001, 0.001])

    # left
    support = spec.worldbody.add_body(name='left_support', pos=[-0.1325, 0.0, 0.052], quat=[0.5, 0.5, 0.5, 0.5])
    support.add_geom(name='left_support_visual', type=mujoco.mjtGeom.mjGEOM_MESH,
                     meshname='arm_support_solid', rgba=[0.45, 0.58, 0.68, 1.0],
                     contype=0, conaffinity=0)

    # right
    support = spec.worldbody.add_body(name='right_support', pos=[base_seperation + 0.1325, 0.0, 0.052], quat=[0.5, 0.5, 0.5, 0.5])
    support.add_geom(name='right_support_visual', type=mujoco.mjtGeom.mjGEOM_MESH,
                     meshname='arm_support_solid', rgba=[0.45, 0.58, 0.68, 1.0],
                     contype=0, conaffinity=0)