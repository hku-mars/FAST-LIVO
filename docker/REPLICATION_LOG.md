---
venue: IROS
year: 2022
repo: hku-mars__FAST-LIVO
url: https://github.com/hku-mars/FAST-LIVO
commit: f7e1af5
paper: "FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/fetch_ntu_viral.sh, docker/mapping_ntu_headless.launch, docker/traj_recorder.py, docker/eval_ate.py, docker/livox_ros_driver/
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded NTU-VIRAL eee_03 (2.0 GB zip from the Hugging Face mirror, 4.0 GB bag, 181 s, includes Leica ground truth)
demo: fastlivo_mapping (LIO+VIO, config/NTU_VIRAL.yaml) on the whole NTU-VIRAL eee_03 bag played at 0.5x, trajectory recorded and compared with Leica GT (ATE after SE(3) alignment)
run_command: docker build --progress=plain -t osrr/hku-mars__fast-livo:demo . && docker run --rm --name osrr_fastlivo -v $PWD/ntu:/data osrr/hku-mars__fast-livo:demo
result: success
result_detail: "NTU-VIRAL eee_03 full sequence: 1792 LIO + 1792 VIO updates, 3584 poses, 128 m trajectory; ATE RMSE 0.185 m (lever-arm corrected), 0.267 m (plain SE3); RESULT: PASS"
fixes: Sophus a621ff so2.cpp std::complex real()/imag() assignment patched; Sophus build tree kept in /opt/Sophus with Sophus_DIR (no installed SophusConfig.cmake); rpg_vikit OpenCV 4 constants (CV_RANSAC, CV_INTER_LINEAR, CV_WINDOW_AUTOSIZE) and -march=native removed; message-only livox_ros_driver stand-in; headless launch without rviz/image republish; (2026-12-05, for CI) generate fast_livo messages before the parallel catkin_make (upstream header-dependency race seen with -j4 on GitHub runners); (CI) unquote MP_PROC_NUM in the image copy of CMakeLists.txt (upstream bug on 4-5 core hosts)
image_size: 4.64 GB
build_minutes: 7
work_minutes: 45
date: "2026-12-04"
---

## Summary

FAST-LIVO builds on ROS 1 Noetic (Ubuntu 20.04, the newest Ubuntu the README supports) and runs headless on CPU
on a full NTU-VIRAL benchmark sequence (eee_03), which the repository supports with `launch/mapping_avia_ntu.launch`
and `config/NTU_VIRAL.yaml`. Both subsystems run on every frame: 1792 LIO updates and 1792 VIO
(sparse-direct photometric) updates. The estimated trajectory matches the Leica ground truth with an ATE RMSE
of 0.185 m over 128 m, after SE(3) alignment and estimation of the prism lever arm (0.267 m without the
lever-arm term).

## Repository

- Single catkin package `fast_livo`, node `fastlivo_mapping` (`src/laserMapping.cpp` + IMU processing,
  preprocessing, and the `vio` and `ikdtree` libraries). No Python apart from a Log plotting script. No neural networks.
- Dependencies: PCL, Eigen, OpenCV, Sophus at commit a621ff (non-templated), `rpg_vikit`, and `livox_ros_driver` (messages only).
- Data: the authors' own Avia datasets are in a OneDrive folder (hard to fetch from a script). The NTU-VIRAL and
  MARS-LVIG benchmarks have their own launch and config files. NTU-VIRAL sequences are on a Hugging Face mirror;
  eee_03 is the smallest (2.0 GB zip).

## Steps

1. Read the README, CMakeLists, launch and config files. NTU-VIRAL config: Ouster OS1-16 points + OS1 IMU +
   `/left/image_raw` (raw images, so the launch file's compressed-image republish is not needed).
2. Started the eee_03 download (about 15 min at about 2 MB/s) while building.
3. Dockerfile on `ros:noetic-ros-base-focal`. The message-only `livox_ros_driver` was reused from the ROLL replication.
   - Build 1: `Invoking "cmake" failed`, with nothing useful in the `tail`. Changed the RUN step to keep the full catkin log.
   - Build 2: `vikit_common/CMakeLists.txt:26 Could not find a package configuration file provided by "Sophus"`.
     Old Sophus installs only headers and the library; its config is registered with `export(PACKAGE)` and points
     at the build tree, which I had deleted. Fix: clone and build into `/opt/Sophus` and set `ENV Sophus_DIR=/opt/Sophus/build`.
     The so2.cpp `unit_complex_.real() = 1.` patch was applied in advance; Sophus built cleanly.
   - Build 3: `vikit_common ... error: 'CV_RANSAC' / 'CV_INTER_LINEAR' / 'CV_WINDOW_AUTOSIZE' was not declared` (OpenCV 4).
     Fix: sed these to `cv::` constants in the rpg_vikit clone, then remove `-march=native`.
   - Build 4: OK. fast_livo itself compiled unchanged against OpenCV 4.2 / PCL 1.10.
4. Demo scripts in `docker/`:
   - `run_demo.sh` extracts the GT from `/leica/pose/relative`, starts roscore on port 11354 with `use_sim_time`,
     and runs `mapping_ntu_headless.launch` (same config files, no rviz) plus `traj_recorder.py`
     (`/aft_mapped_to_init` to a TUM file).
   - It then plays the bag at 0.5x (lidar, IMU and left image topics only) and runs `eval_ate.py`.
   - `eval_ate.py` interpolates the GT, applies Umeyama SE(3) and estimates the constant prism lever arm by alternating least squares.
5. First full run: PASS.

## Result

```
[demo] bag: /data/eee_03/eee_03.bag
[demo] ground truth poses: 2990
[demo] rosbag play -r 0.5
[demo] playback finished in 369 s
[traj_recorder] wrote 3584 poses
[demo] fastlivo log excerpt:
[ VIO ]: time: addFromSparseMap: 0.001719 addSparseMap: 0.000201 ComputeJ: 0.000674 addObservation: 0.000010 total time: 0.002604 ave_total: 0.003100.
[ LIO ]: Raw feature num: 2013 downsamp num 1704 Map num: 267541.
[ VIO ]: Raw feature num: 2013.
[demo] LIO updates: 1792, VIO updates: 1792
[demo] final position: -0.489 -6.138 -0.004
poses: estimated 3584, ground truth 2990, associated 3015 (GT interpolated, gaps < 0.25s)
trajectory length (GT, associated part): 127.8 m, duration 150.7 s
estimated prism lever arm in body frame: [-0.179, -0.127, -0.129] m
ATE_RMSE_SE3 0.2668
ATE_RMSE_LEVER 0.1846
ATE max (lever-corrected) 0.9752
[demo] RESULT: PASS (eee_03, ATE RMSE 0.1846 m < 0.5 m, 1792 LIO / 1792 VIO updates)
```

The average VIO update time was about 3 ms per frame on this host. The only warnings in the node log were
`Reset ImuProcess` at the start and the final SIGINT.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__FAST-LIVO.git
cd hku-mars__FAST-LIVO
docker build --progress=plain -t osrr/hku-mars__fast-livo:demo .
mkdir -p ntu
docker run --rm --name osrr_fastlivo -v $PWD/ntu:/data osrr/hku-mars__fast-livo:demo   # downloads eee_03 if missing
# options: -e PLAY_RATE=1.0  -e MAX_SEC=60  -e SEQ=eee_01  -e ATE_THRESH=0.5
```

Outputs are written to `/data/out_<SEQ>/` (`traj_tum.txt`, `gt.txt`, `ate.txt`, `fastlivo.log`).

## Limitations / notes

- The pass threshold (0.5 m ATE) is my own sanity bound, not a number from the paper. The paper's main
  experiments use the authors' own hardware-synchronized Avia datasets on OneDrive, which were not tried here.
- The Leica measures a prism about 0.3-0.4 m from the IMU. The NTU-VIRAL body frame (VN100) is not FAST-LIVO's
  body frame (Ouster IMU), so the lever arm is estimated rather than taken from `leica_prism.yaml`. Both ATE
  values (with and without the lever-arm term) are reported.
- The bag is played at 0.5x to leave CPU headroom on a shared host. The node runs at 4 OpenMP threads (`MP_PROC_NUM=4`).
- CPU only. No GPU is used or needed. No rviz; the demo checks the trajectory output rather than the map.
- The data download (2.0 GB) is at the size limit; the unzipped bag is 4.0 GB.
