# CLAUDE.md

## What this is

QLIO: Quantized LiDAR-Inertial Odometry (IROS 2025, arXiv 2503.07949). A FAST-LIO2 fork in which the
point-to-plane residuals (and optionally the points) are quantized, and an rQ-vector-based adaptive
resampling ("rQrs") picks the points that enter the iterated EKF update. The paper evaluates ATE on six
MCD-NTU sequences (D01, D02, D10, N04, N08, N13) with the Livox Mid70 and the Ouster OS1-128 and a VN100 IMU.

## Layout

- `FAST_LIO-main/` - the catkin package `fast_lio` (ROS 1).
  - `src/laserMapping.cpp` - node `fastlio_mapping`: IESKF, rQ quantization/resampling (`use_resample`,
    `use_r`, `bits_p`, `bit_disr`, `quantizationLevel`, `thr_`, `max_points_all`, `dis_scale`), writes
    `<save_dir>/fastlio_tum.txt` (TUM poses), `res_nums.txt` (per-scan bits/points), `beside_after.txt`.
  - `src/preprocess.cpp` - Livox/Velodyne/Ouster preprocessing; `src/IMU_Processing.hpp` - IMU propagation.
  - `include/ikd-Tree`, `include/IKFoM_toolkit` - vendored FAST-LIO dependencies.
  - `config/mcdviral_atv_livox.yaml`, `config/mcdviral_atv_ouster.yaml` - MCD-NTU sensor configs.
  - `launch/mapping_mid70_MCD_ntu.launch`, `launch/mapping_ouster128_MCD_ntu.launch` - authors' launches
    (start rviz, hard-coded `/home/<author>/...` save_dir).
  - Writes debug files to `FAST_LIO-main/Log/` (ROOT_DIR) at runtime, so the source tree must be writable.
- Depends on `livox_ros_driver` (only for `CustomMsg`).

## Build (native)

catkin workspace with ROS Noetic, PCL, Eigen, python3-dev, plus `livox_ros_driver`; `catkin_make`.

## Docker (replication)

- `Dockerfile` - ros:noetic-perception-focal, fixes the ROS apt source, builds `fast_lio` and
  `docker/livox_ros_driver` (message-only stand-in) with `catkin_make -j3`, runs as user `qlio`.
- `docker/qlio_headless.launch` - Mid70 MCD launch parameters without rviz, plays the bags with
  `--clock`, ends when the bag ends.
- `docker/run_demo.sh` - runs rQ resampling on and/or off, then `docker/ate.py` (ATE RMSE after
  SE(3) Umeyama alignment against MCD `pose_inW.csv`), prints `[demo] RESULT: PASS|FAIL`.
- `docker/fetch_mcd_d02.sh <data>` - gdown of ntu_day_02 Mid70 + VN100 bags and ground truth.

```
docker build -t osrr/luobodan__qlio:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/luobodan__qlio:demo
```
Env: QLIO_BAGS, QLIO_GT, QLIO_CONFIG, RATE (0.5), RQRS (on|off|both), ATE_MAX (0.48), QLIO_OUT, QLIO_ARGS
(extra `name:=value` launch args).

Known behaviour on ntu_day_02 (Mid70): the upstream launch parameters diverge, because `float_or_fixed=true`
uses `PointCloudCompressor::quantizeFloat` (`src/laserMapping.cpp`), which keeps the top 3 exponent bits and puts
them back in the lowest exponent positions, so every coordinate becomes about 1e-37 at 8 bits. Pass
`QLIO_ARGS="float_or_fixed:=false"` (fixed-range quantizer) or `QLIO_ARGS="use_r:=false"` (no quantization).
