# CLAUDE.md

BEV-LIO(LC) (IROS 2025): LiDAR-inertial odometry built on FAST-LIO2. Each scan is also projected to a bird's-eye
view (BEV) density image; FAST keypoints with descriptors of a rotation-equivariant CNN (REIN of BEVPlace++, trained
weights in `models/gpu.pt`) are matched between consecutive images, and their reprojection error enters the iterated
Kalman filter next to the point-to-plane residuals. Optional loop closure: global descriptor search, BEV matching, ICP, GTSAM.

## Build and run
ROS 1 Noetic package `bev_lio_lc`, node `bevlio_mapping`. Needs PCL, GTSAM 4.0, OpenCV with `xfeatures2d` and the
non-free option, LibTorch 2.7.1 (cu118) with the edit of the README, `livox_ros_driver` (messages only), an NVIDIA GPU.
`roslaunch bev_lio_lc mcd_ntu.launch | mcd_kth_tuhh.launch | NCD.launch | m2dgr.launch`, then play a bag.
`m2dgr.launch` names `config/sjtu.yaml`, which is not in the repository; the file is `config/m2dgr.yaml`.

## Architecture
- `src/laserMapping.cpp`: main loop, measurement models (`h_share_model` geometry, `h_share_bev_matches` BEV,
  `h_share_combined` both, BEV weighted by `filter/bev_scale`), keyframes, loop closure thread, factor graph.
- `src/BEVprojector.cpp` (points to image), `src/bev_feature.cpp` (network, keypoints, matching), `src/image_processing.cpp`.
- `src/preprocess.cpp` (LiDAR drivers), `src/IMU_Processing.hpp` (deskew, propagation), `include/ikd-Tree`, `include/IKFoM_toolkit`.
- `include/REM.hpp`: C++ version of the network, compiled but not used; the node loads the TorchScript file.
- `config/*.yaml`: per dataset; `filter/bev_scale` differs per sequence (values in the comments).

## Docker (added for the replication)
`Dockerfile` (usage in its header), `docker/fetch_data.py` (LiDAR + IMU of M2DGR street_08 by HTTP ranges),
`docker/run_demo.sh` (plays the bag, records `/Odometry`, scores), `docker/evaluate.py` (ATE), `docker/demo.launch`,
`docker/loop_m2dgr.yaml` (loop closure settings, not from the authors), `docker/livox_msgs/`.
- `-e TIME_UNIT=0` uses seconds for the point times of M2DGR (ATE 0.182 m instead of 0.228); `docker/shift_stamps.py` was used to check this.
