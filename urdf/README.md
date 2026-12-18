# URDF Extras

`husky_extras.urdf.xacro` adds the sensor frames to the Husky TF tree. It is
loaded by `husky_description` through `HUSKY_URDF_EXTRAS`, exported by
`husky_setup.sh` (`_husky_setup_urdf()`), so `robot_state_publisher` of
`husky_base.service` publishes it and every capture session stores it in
`tf_static.yaml`.

| Frame | Parent | Notes |
|-------|--------|-------|
| `os_sensor` (Ouster) | `top_plate_link` | measured: -0.075, 0, 0.525 m and 0.30, -0.63, -0.38 deg of roll, pitch, yaw (`HUSKY_LIDAR_XYZ`, `HUSKY_LIDAR_RPY`; see below); the driver adds `os_lidar` and `os_imu` |
| `multispectral_top` → `multispectral_base` | `os_sensor` | camera mount, hanging below the Ouster (top and base of the 48.3 mm high mount) |
| `multispectral_focal_base` | `multispectral_base` | midpoint of the two focal points |
| `visible_camera_frame` → `visible_camera_optical_frame` | `multispectral_focal_base` | Basler focal point (body X forward; optical Z forward, X right, Y down) |
| `lwir_camera_frame` → `lwir_camera_optical_frame` | `multispectral_focal_base` | FLIR focal point |
| `ouster_visual` | `os_sensor` | Ouster mesh for rviz only |
| `gps_link` (GPS antenna) | `top_plate_front_link` | -0.08, 0, 0.045 m (`HUSKY_GPS_XYZ` overrides it; see below) |

How the Ouster and the antenna were measured (2026-12-16):

- **Ouster height**: 0.89 m from the floor to its base with a tape, so 0.905 m
  to `os_sensor`; the floor seen by the LiDAR gives 0.90 m.
- **Ouster pitch and yaw**: direction in which the robot drives straight, seen
  from the LiDAR odometry. Five outings give the same within 0.03 deg. The
  floor of the laboratory gives the same pitch, and the roll (+-0.1 deg).
- **Antenna**: 36 cm ahead of the Ouster with RTK, 37 with a tape. It rests on
  the top plate; the 5 cm up to its phase centre are an estimate.

Recordings before this date carry other values: the Ouster 5.5 cm higher and
level, the antenna 16 cm further ahead and 20 cm higher.

The camera mount is the same 3D-printed part as on HITOS; its figures come from
its CAD (`camera_pair_paralel_v2.scad` in the multispectral_hw_mount
repository): mount height 48.3 mm, focal points 25 mm behind the front of the
model at the height of the model origin, Basler +15.75 mm and FLIR -16.8 mm to
the side (32.55 mm baseline), the Ouster centered 5 mm ahead of the mount
center on its 15 mm base. On the Husky a metal plate (about 5 mm, measured
with a tape) sits between the mount and the Ouster. Result: each camera focal
point is 30 mm ahead of and 38.3 mm below `os_sensor`.

These transforms are the seed for the camera-LiDAR calibration, not a final
extrinsic. The meshes in `meshes/` are only for rviz and do not affect the TF
tree: the mount (its CAD export), the FLIR, and the Basler and Ouster from the
manufacturers' CAD, the last two reduced by vertex clustering (0.6 and 1 mm
cells: 89k and 169k triangles down to 11k and 20k), as used on HITOS.
