# assets/ur5e - official Universal Robots UR5e model

Solid 3D model used by `sand_view3d.py` (the pybullet sim view).

## provenance

- source: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
  commit `d2d53bb3dd80ff343852c01464474fd2aee18453`
- license: BSD-3-Clause, copyright Universal Robots A/S - see `LICENSE` in
  this folder. redistribution with the notice intact is permitted.
- `ur5e.urdf` was generated from the repo's `urdf/ur.urdf.xacro` with
  `name:=ur ur_type:=ur5e`, then mesh paths were rewritten from
  `package://ur_description/meshes/ur5e/...` to the relative `meshes/...`
  layout used here, and `.dae` visual references changed to `.obj`.
- `meshes/collision/*.stl` are the upstream collision meshes, unchanged.
- `meshes/visual/*.obj` were converted from the upstream `.dae` visuals and
  decimated to ~2-10k vertices each (quadric decimation) so the repo stays
  small and the view stays fast.

## frame note

the URDF `base_link` frame is rotated 180 degrees about Z relative to the
robot controller's base frame. `sand_view3d.py` loads the model with that
rotation undone, verified numerically against the DH forward kinematics in
`ur5e_kinematics.py`.
