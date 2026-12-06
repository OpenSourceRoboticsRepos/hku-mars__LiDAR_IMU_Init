# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

**LI-Init** (Zhu, Ren, Zhang, "Robust Real-time LiDAR-inertial Initialization", IROS 2022): a ROS 1 (catkin) C++ package `lidar_imu_init` that, from raw LiDAR + IMU streams with no target or prior, estimates the LiDAR-IMU **temporal offset**, **extrinsic rotation/translation**, **gravity** and **IMU biases**, then hands over to FAST-LIO2 for online refinement. Single executable `li_init` (node name `laserMapping`).

## Build

ROS Melodic/Noetic, PCL >= 1.8, Eigen >= 3.3.4, ceres-solver (tested 2.0.0), `livox_ros_driver` (for `livox_ros_driver/CustomMsg`) sourced in the same workspace, Python dev headers (matplotlibcpp).

```bash
cd ~/catkin_ws/src && git clone https://github.com/hku-mars/LiDAR_IMU_Init.git
cd .. && catkin_make -j && source devel/setup.bash
```

## Run

```bash
roslaunch lidar_imu_init livox_avia.launch [rviz:=false]   # also: velodyne, ouster, hesai_pandarXT, livox_mid360, livox_horizon, robosense
rosbag play <bag>
```

Keep the sensor still ~5 s, then excite all axes. Output: console `[Final Result]` block and `result/Initialization_result.txt` (written into the **source** dir: `ROOT_DIR` is baked in at compile time). Debug traces go to `Log/`.

Key params (`config/*.yaml`): `common/lid_topic`, `common/imu_topic`, `preprocess/lidar_type` (1 Livox, 2 Velodyne, 3 Ouster, 4 Hesai, 5 Robosense), `initialization/{cut_frame_num, orig_odom_freq, mean_acc_norm (1 for Livox built-in IMU, 9.805 otherwise), data_accum_length, online_refine_time}`, `mapping/filter_size_*`. Params are read from the global namespace.

Test bags (authors' Google Drive folder `1PVbJ7Tj5FOFE0pkVJ_k3_ata-5j9UwR3`): `Temporal Calibration/avia_{50,100,500}ms_indoor.bag`, `mid360_{50,100,500}ms_delay.bag` (~200-350 MB each, topics `/livox/lidar` CustomMsg + `/livox/imu/async`, ~38 s, **unindexed: run `rosbag reindex` first**), `Extrinsic Calibration/avia_apartment.bag` (550 MB), `Hesai_apartment.bag` (4.5 GB).

## Architecture

- `src/laserMapping.cpp` — main loop: callbacks (`standard_pcl_cbk`, `livox_pcl_cbk`, `imu_cbk`; coarse "hard" time sync if LiDAR/IMU clocks differ by >1 s), LiDAR-only odometry (FAST-LO, constant-velocity model, frames cut into `cut_frame_num` sub-frames) until `data_accum_length` / excitation is sufficient, then `LI_Init::LI_Initialization`, then switches to FAST-LIO2 (`imu_en = true`) for `online_refine_time` seconds of refinement; writes results.
- `include/LI_init/LI_init.{h,cpp}` — the initialization: B-spline/central-difference LiDAR angular velocity & acceleration, temporal offset by cross-correlation + ceres refinement, rotation calibration, gravity/bias/translation estimation, excitation assessment (`data_sufficiency_assess`). `plot_result()` (matplotlibcpp) exists but is not called.
- `src/IMU_Processing.hpp` (IMU propagation / undistortion; IMU disabled until initialization done), iterated EKF update in `laserMapping.cpp`, `include/ikd-Tree/` (incremental kd-tree map), `src/preprocess.{h,cpp}` (per-LiDAR point parsing), `include/common_lib.h` (`ROOT_DIR`-based `Log/` and `result/` paths).
- `matlab_code/`, `python_code/` — offline plotting of the `Log/` files.

## Docker

- `docker/Dockerfile` (upstream, untouched): `ros:melodic` + PCL + ceres 2.0.0 + livox_ros_driver v2.6.0 workspace in `/home/catkin_ws`; does not copy/build LI-Init itself (expects the repo mounted). Builds as-is (~20 min, ceres with `-j2`).
- `docker/Dockerfile.demo`: `FROM osrr/hku-mars__lidar_imu_init:upstream`, copies the repo into the workspace, `catkin_make`, default command `docker/demo/run_demo.sh`.
- `docker/demo/run_demo.sh`: downloads `$DEMO_BAG` (default `avia_500ms_indoor`) into `/data` (mount a volume to cache), reindexes it, starts roscore on port `$ROS_MASTER_PORT` (11355), launches `docker/demo/li_init_demo.launch` (headless `livox_avia` equivalent with the bag's topics, `mean_acc_norm=1` and `online_refine_time=10` so refinement finishes within the 38 s bag), plays the bag, stops the node, prints the `[Final Result]` block and result file, and passes if the initialization result is written, |time lag| matches the delay in the bag name within `$DEMO_LAG_TOL` (0.05 s) and the initial rotation is within `$DEMO_ROT_TOL` (3 deg) of identity (Livox built-in IMU). Observed: 500 ms bag -> -0.5015 s, 100 ms bag -> -0.1015 s, rotation < 0.8 deg.

```bash
docker build --progress=plain -t osrr/hku-mars__lidar_imu_init:upstream docker/
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/hku-mars__lidar_imu_init:demo .
docker run --rm --name osrr_liinit -v $PWD/bags:/data osrr/hku-mars__lidar_imu_init:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hku-mars__lidar_imu_init:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hku-mars__lidar_imu_init:demo osrr/hku-mars__lidar_imu_init:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
