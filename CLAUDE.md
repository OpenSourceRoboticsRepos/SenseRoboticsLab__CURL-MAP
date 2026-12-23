# CLAUDE.md

## What this is

CURL-MAP (Zhang et al., ICRA 2024): LiDAR odometry and mapping in which the map is a set of patches, each a
quasi-conformal map plus spherical harmonics coefficients (CURL). One stored map gives point clouds of any density.
ROS 1 Noetic, C++17, package `curl_slam`. Licence: Apache 2.0.

## Build and run

Upstream: `docker/curl_map_cpu.dockerfile` / `curl_map_gpu.dockerfile` (everything from source, several hours) and the
README launch files (rviz). Headless replication image:

```
docker build -f docker/Dockerfile.demo --build-arg NUM_THREADS=3 -t osrr/senseroboticslab__curl-map:demo .
docker run --rm osrr/senseroboticslab__curl-map:demo        # 21 bundled KITTI scans
```

The header of `docker/Dockerfile.demo` shows the run on full KITTI sequences (`docker/demo/run_demo.py`).

## Architecture

- Ground segmentation and the KITTI publisher are in another repository, `patchwork-plusplus-ros-modified`
  (package `patchworkpp`): `/kitti_cloud` -> `/patchworkpp/ground_pc` and `/patchworkpp/nonground_pc`.
- `src/odometry_node.cpp <config.yaml> [seq]`: `ConformalMappingSPH` cuts the clouds into patches (5 m ground, 3 m
  the rest) and queues them; `CurlTracking` associates patches by box IoU, optimises the pose with Ceres (ground
  patches: z, roll, pitch; the others: x, y, yaw), adds patches and updates coefficients in two more threads.
  Poses go to `<results_dir>/KITTI_trajectory_<seq>/<frame>_T_w_j.txt`; the map is saved on SIGINT.
- `src/map_generation_node.cpp <config.yaml> [seq]`: loads `aabb_map.txt` and `middle_map.txt`, reconstructs with
  `w` (omega, density) and `degree`; dynamic_reconfigure options are also private parameters
  (`_w:=20 _is_shown_in_open3d:=false ...`), which is how the demo uses it without rqt.
- `config/config.yaml` is "F2M Slow" of Table I (new-patch IoU 0.1, degree 10); `config_fast.yaml` is "F2M Fast"
  (0.05, degree 5). `CURL_TRACKING.is_frame_to_frame` is the F2F row.
- The numeric type is `double` (`BT` in `types.h`), so the ASCII maps are written with 17 digits.

## Docker (replication)

`docker/Dockerfile.demo`, `docker/demo/` (`run_demo.py`, `kitti_eval.py`, `entrypoint.sh`). `CMakeLists.txt` has fixed
paths under `/home/user/Application`, which the image reproduces.
