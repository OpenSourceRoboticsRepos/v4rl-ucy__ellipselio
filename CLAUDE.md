# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

EllipseLIO (Border & Chli, RA-L 2026, DOI 10.1109/LRA.2026.3726372): an adaptive LiDAR-inertial
odometry for ROS 2 (Humble / Jazzy). It is a tightly coupled iterated error-state Kalman filter
(IKFoM, FAST-LIO2 heritage) whose map is an incremental i-Octree of points with per-point ellipsoids
(tensor voting -> plane / line / ball primitives). Scans are split into range bins with
range-adaptive octree resolution and search radii. Single package `ellipselio`, C++17 with OpenMP.

## Build

Standard colcon build in a ROS 2 workspace (package at `src/ellipselio`):

```sh
colcon build --packages-select ellipselio --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Deps: rclcpp(_components), pcl_ros, pcl_conversions, cv_bridge, image_transport, std_srvs,
visualization_msgs, Eigen3, PCL, OpenCV, Boost. CMake adds `-Ofast -fopenmp`; Jazzy is
auto-detected via `/opt/ros/jazzy`. A custom message `msg/EllipseLioAnalytics.msg` is generated.

## Run

```sh
ros2 launch ellipselio ellipselio_standalone.launch.py config_file:=<cfg>.yaml [rviz:=false] [config_path:=<dir>]
ros2 bag play --clock <imu_rate> <bag> --topics <lidar_topic> <imu_topic>
```

- `ellipselio_standalone.launch.py` starts a `component_container_mt` and includes
  `ellipselio.launch.py`, which loads the composable node `ellipselio::MappingNode` (+ optional RViz).
- `use_sim_time` defaults to true: the node runs on timers driven by `/clock`, so the bag must be
  played with `--clock`.
- Configs in `config/` (one per dataset/sensor): `lidar.type` (1 Livox, 2 Velodyne, 3 Ouster,
  4 Hesai), topics, `t_imu_lidar` / `r_imu_lidar` (3x3 row-major or quaternion [x y z w]), IMU noise.
  `publish.*` switches outputs (map / scan / markers / odometry / analytics / tf).
- Outputs: `/ellipselio_odom` (IMU-rate propagated odometry), TF `odom_ellipselio -> imu_ellipselio`
  (per-scan filter state) and `-> imu_prop_ellipselio`, `/analytics` (per-scan timing, map size,
  RAM/CPU), `/cloud_map`, `/cloud_scan`, `/visualization_marker`.

## Architecture

- `src/map_processing.cpp` / `include/map_processing.h`: `MappingNode` - parameters, publishers,
  timers; `SyncPackages()` assembles a scan + IMU window; `TimerCallback()` runs undistortion ->
  `UpdateStatesWithLidar` (IEKF with `TensorRegistration` as measurement model) -> `MapIncremental()`;
  tensor voting (`ComputeTensorVote`, `ComputeTensorEigen`) builds the ellipsoids.
- `src/lidar_processing.cpp`: per-sensor point types (`include/common_pcl.h`), range binning,
  per-bin i-Octrees (`include/ioctree/`), adaptive resolutions.
- `src/imu_processing.cpp`: IMU init (gravity, biases), forward propagation, undistortion,
  IESKF wrapper (`include/ikfom/` = IKFoM / MTK).
- `src/cam_processing.cpp`: optional camera colouring of the map (`cameras.num_cams`).

## Docker (replication)

Files added for the OSRR replication (upstream files untouched):

- `Dockerfile`: `ros:humble` + PCL/OpenCV deps + evo 1.31.1 + rosbags 0.10.9; builds the package
  with `MAKEFLAGS=-j3 colcon build --parallel-workers 1`. Image `osrr/v4rl-ucy__ellipselio:demo`.
- `docker/run_demo.bash <bag> <config> <gt.tum|-> <out> [rate]`: headless run (no RViz), records
  trajectories/analytics with `docker/record_odom.py`, prints per-scan time, evo APE/RPE and
  `[demo] RESULT: PASS|FAIL` (FAIL if no poses or APE >= 10 m = the paper's divergence threshold).
  `EST_TO_GT="tx ty tz qx qy qz qw"` re-expresses the IMU trajectory in the GT body frame
  (`docker/to_sensor_frame.py`) before evo.
- `docker/fastdds.xml`: `domainIDGain=100` (needed for ROS_DOMAIN_ID > 232) and a 32 MB SHM segment
  (Hesai scans are ~2-3 MB); run containers with `--shm-size=1g`.
- `docker/config/qt64_spires_headless.yaml`: `config/qt64_spires.yaml` with map/scan/marker
  publishing off.
- `docker/fetch_spires.sh` + `docker/spires_to_ros2bag.py`: Oxford Spires sequence from Hugging Face
  (raw `lidar-clouds.zip` PCDs + `imu.csv` + `gt-tum.txt`, no images, no account) -> ROS 2 bag with
  `/hesai/pandar` and `/alphasense_driver_ros/imu` (the topics of `qt64_spires.yaml`).
- `docker/baseline_dlio/`: DLIO (ROS 2 branch, paper baseline) image `osrr/v4rl-ucy__ellipselio:dlio`
  layered on the demo image, with `run_dlio.bash` for the same bag.

```sh
docker build --network=host -t osrr/v4rl-ucy__ellipselio:demo .
docker/fetch_spires.sh <data>            # then convert as printed
docker run --rm --cpus=3 --shm-size=1g -e ROS_DOMAIN_ID=348 -e OMP_NUM_THREADS=3 \
  -e EST_TO_GT="0.0187 -0.0078 -0.0706 -0.0002 0.0018 -0.7110 0.7032" -v <data>:/data \
  osrr/v4rl-ucy__ellipselio:demo /ellipselio_ws/src/ellipselio/docker/run_demo.bash \
  /data/observatory-quarter-01/bag /ellipselio_ws/src/ellipselio/docker/config/qt64_spires_headless.yaml \
  /data/observatory-quarter-01/gt-tum.txt /data/out_obs01 1.0
```

Notes: playback is real time and the node is timer-driven, so results depend on CPU availability;
put the bag on a fast disk (or in page cache): a 5 GB bag on a busy HDD starved `ros2 bag play`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/v4rl-ucy__ellipselio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/v4rl-ucy__ellipselio:demo osrr/v4rl-ucy__ellipselio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
