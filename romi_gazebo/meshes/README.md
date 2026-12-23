# Romi Robot Mesh Files

Visual meshes used by the Gazebo worlds in `romi_gazebo`. The SDF files load these models with `file://` URIs under `meshes/visual/`.

## Directory structure

```text
meshes/
  README.md
  visual/
    chasis.stl              Chassis mesh. The filename uses this spelling.
    wheel.stl               Wheel mesh
    control_board.stl       Romi 32U4 control board
    camera_module_v2.stl    Raspberry Pi Camera Module v2
    floor.obj               Floor mesh used by `aruco_field.sdf`
```

There is no `collision/` folder. Collision shapes in the world files are primitive boxes and cylinders.

## Current files

| File | Used by |
|---|---|
| `visual/chasis.stl` | Romi chassis visual in the Gazebo worlds |
| `visual/wheel.stl` | Left and right wheel visuals |
| `visual/control_board.stl` | Control-board visual |
| `visual/camera_module_v2.stl` | Camera visual. The STL is in millimeters, so the SDF scales it by `0.001` |
| `visual/floor.obj` | ArUco field floor |

`camera_module_v2.stl` is the same mesh used by `pybullet_simulation/romi_meshes.urdf`.

## Notes

- Keep the `chasis.stl` filename. The world files refer to that name.
- Gazebo resolves the mesh URIs from the container path `/ros2_ws/robotics_with_romi/romi_gazebo/meshes/visual/`.
