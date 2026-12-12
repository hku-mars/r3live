---
venue: ICRA
year: 2022
repo: hku-mars__r3live
url: https://github.com/hku-mars/r3live
commit: 6143a38
paper: "R3LIVE: A Robust, Real-time, RGB-colored, LiDAR-Inertial-Visual tightly-coupled state Estimation and mapping package"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/entrypoint.sh, docker/mcap_to_bag.py, docker/record_odom.py, docker/eval_drift.py, docker/r3live_demo.launch, docker/fastlio_demo.launch, docker/livox_ros_driver/
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded R3LIVE dataset degenerate_seq_02 (paper Experiment-1), 887 MB ROS 2 MCAP from the Hugging Face mirror DapengFeng/MCAP, converted to a 0.8 GB ROS 1 bag
demo: replays degenerate_seq_02 (LiDAR-degenerate, texture-less indoor loop) through R3LIVE and the FAST-LIO2 baseline headless, reports end-to-start drift, saves the RGB map and reconstructs a textured mesh
run_command: docker build --progress=plain -t osrr/hku-mars__r3live:demo . && docker run --rm --name osrr_r3live -e ROS_DOMAIN_ID=220 -e ROS_PORT=11520 -v /path/to/data:/data osrr/hku-mars__r3live:demo
result: success
result_detail: "degenerate_seq_02: R3LIVE closed-loop drift 7.4-8.5 cm / 0.84-1.03 deg over 3 runs (paper 4.57 cm / 1.62 deg), all 1018 LiDAR and 3338 camera frames processed; FAST-LIO2 drifts 34.9 m / 22.6 deg; 4.1 M-point RGB map and 0.97 M-vertex textured mesh produced"
fixes: Google Drive dataset folder gone (404) and OneDrive needs a browser, so used the HF MCAP mirror + rosbags converter; message-only livox_ros_driver package; build livox/FAST-LIO messages first (missing CMake dependencies); link pcl_filters for pcl::VoxelGrid<PointXYZINormal>; Xvfb + xdotool to press 's' in the OpenCV control panel to save the map; scipy 1.3 has no Rotation.magnitude
image_size: 5.4 GB
build_minutes: 8
work_minutes: 60
date: "2026-12-06"
---

## Summary

R3LIVE builds in a ROS 1 Noetic container (CPU only; no GPU code in the repository) and runs headless on the
authors' own Experiment-1 sequence, `degenerate_seq_02`: a ~100 s indoor loop through a narrow T-shaped passage
where the sensor faces white walls (LiDAR degenerate, very little texture). R3LIVE tracks the whole sequence and
returns to the start with 7.4-8.5 cm / 0.84-1.03 deg end-to-start drift (three runs), the same order as the
paper's 4.57 cm / 1.62 deg. The FAST-LIO2 LiDAR-inertial baseline on the same bag diverges (34.9 m / 22.6 deg),
which supports the paper's claim that the visual subsystem is what keeps the estimate alive in LiDAR-degenerate
scenes. The demo also saves the RGB-colored map (4.1 M points) and runs the offline mesh reconstruction and
texturing tool (0.97 M vertices, 1.9 M faces).

## Repository

- Catkin package `r3live/` (C++14): nodes `r3live_LiDAR_front_end` (Livox CustomMsg to `/laser_cloud_flat`),
  `r3live_mapping` (LIO + VIO in one ESIKF; odometry on `/aft_mapped_to_init`) and `r3live_meshing` (OpenMVS-derived
  mesh reconstruction + texturing, needs CGAL). Parameters in `config/r3live_config.yaml`.
- Depends on `livox_ros_driver` (only its messages are used).
- No tests and no Docker files upstream. The map is saved only by pressing 's' in an OpenCV "Control panel" window.
- The README's Google Drive dataset link now returns 404; the r3live_dataset README points to OneDrive and Baidu.

## Steps

1. Read the README, the paper (in `papers/`) and the r3live_dataset README. Paper Experiment-1 (Sec. VI-B) is the
   indoor LiDAR-and-camera degenerate sequence `degenerate_seq_02` (ArUco ground truth: 1.62 deg, 4.57 cm drift);
   Table II gives drift for the large hkust_campus sequences (1.2-1.5 km, 7-8 GB bags, too large).
2. Data: `gdown` on the Google Drive folder gives `status code 404`. The OneDrive share needs a browser token
   (anonymous API: `unauthenticated`); I did not try to work around that. Found a public Hugging Face mirror of the
   whole dataset converted to ROS 2 MCAP (`datasets/DapengFeng/MCAP`, `R3LIVE/degenerate_seq_02/degenerate_seq_02_0.mcap`,
   887 MB, sha256 matches the HF LFS etag). Wrote `docker/mcap_to_bag.py` (rosbags 0.9.23, the last release for Python 3.8)
   to convert `/livox/imu`, `/livox/lidar`, `/camera/image_color/compressed` back to ROS 1. The ROS 1 md5sums it
   writes (`e4d6829b...` CustomMsg, `6a62c6da...` Imu, `8f7a1290...` CompressedImage) are the same as in the
   original bags (r3live_dataset README). First version: `Type 'livox_ros_driver/msg/CustomMsg' is unknown` with
   the old global registry; fixed with explicit ROS2_FOXY (CDR read) and ROS1_NOETIC (msgdef/md5) typestores.
   Conversion takes ~40 s.
3. Dockerfile on `osrf/ros:noetic-desktop-full` (OpenCV 4.2, PCL 1.10, CGAL 5.0) + CGAL, Xvfb, xdotool; a
   message-only `docker/livox_ros_driver` package (CustomMsg/CustomPoint) instead of the Livox SDK driver; FAST-LIO2
   (main @ 7cc4175) cloned as the baseline. Build errors and fixes:
   - FAST-LIO: `Cannot find source file include/ikd-Tree/ikd_Tree.cpp`: I had cloned ikd-Tree master by hand;
     switched to `git submodule update --init` (the `fast_lio` branch).
   - `fatal error: livox_ros_driver/CustomMsg.h: No such file or directory` and later `fast_lio/Pose6D.h`: no
     `add_dependencies` on the generated messages. Fixed by building `livox_ros_driver` first (whitelist), then the
     target `fast_lio_generate_messages`, then everything.
   - `undefined reference to pcl::VoxelGrid<pcl::PointXYZINormal>::applyFilter` linking `r3live_mapping`: it links
     only `pcl_common pcl_io`. Fixed with `-DCMAKE_CXX_STANDARD_LIBRARIES=-lpcl_filters` (no upstream edits).
   - Build ~8 min in total (catkin step 107-222 s with `-j3`, host load 10-25).
4. `docker/run_demo.sh`: roscore on port `$ROS_PORT` (11520), Xvfb for the OpenCV window, R3LIVE launched without
   rviz (`docker/r3live_demo.launch`), `rosbag play -r 0.5`, odometry recorded to TUM (`docker/record_odom.py`),
   end-to-start drift computed by `docker/eval_drift.py`. Then 's' is sent to the control panel to save the map, the
   node is stopped and `r3live_meshing` runs on the saved `test.r3live`. FAST-LIO2 runs the same way on `/Odometry`.
   - Run 1: the drift script failed (`'Rotation' object has no attribute 'magnitude'`, scipy 1.3), fixed with
     `as_rotvec()`. `xdotool key --window` (XSendEvent) was ignored by the GTK window, so the map was not saved.
     Without a window manager `windowfocus` fails (`BadMatch`); moving the pointer onto the panel, clicking and
     sending an XTEST key works (`xdotool mousemove --window $w 5 5 click 1 key s`).
   - Run 2 (R3LIVE only; I sent the key by hand to test the save): PASS, meshing 144 s.
   - Run 3 (final image, default command, both algorithms): PASS, with the save sent by the script.
5. FAST-LIO2 settings: the Avia config from its repo, but `blind` lowered from 4 m to 0.5 m because the corridor is
   narrow (R3LIVE's front end uses 0.1 m). Its result was the same in both runs.

## Result

Final run (`run3.log`), host load 10-24 (other replications running in parallel):

```
[demo] bag /data/degenerate_seq_02.bag duration 101.860271s, play rate 0.5
[demo] ===== r3live =====
[demo] r3live: replay+processing wall time 225 s (bag 101.860271s at rate 0.5); load: 23.62 23.28 18.47
[eval] r3live: poses=1016 span=208.0s length=50.2m max_dist_from_start=14.5m drift_trans=7.77cm drift_rot=0.95deg (0.155% of length) OK
[demo] ===== fastlio =====
[demo] fastlio: replay+processing wall time 220 s (bag 101.860271s at rate 0.5); load: 10.37 16.90 17.00
[eval] fastlio: poses=1015 span=101.4s length=87.2m max_dist_from_start=35.5m drift_trans=3490.54cm drift_rot=22.61deg (40.015% of length) OK
[demo] RGB map: /data/out/degenerate_seq_02/rgb_pt.pcd, POINTS 4100727
[demo] meshing took 150 s
-rw-r--r-- 1 root root 72316206 Dec  6 05:54 /data/out/degenerate_seq_02/reconstructed_mesh.obj
-rw------- 1 root root 36360957 Dec  6 05:54 /data/out/degenerate_seq_02/reconstructed_mesh.ply
-rw-r--r-- 1 root root 40230831 Dec  6 05:55 /data/out/degenerate_seq_02/textured_mesh.ply
[demo] RESULT: PASS
```

R3LIVE dashboard at the end: 1018 LiDAR frames, 3338 camera frames (of 3339 images; no "Pop image" drops), 4.23 M
map points. Mesh: `Mesh saved: 967445 vertices, 1903956 faces`.

| degenerate_seq_02 (closed loop) | drift trans | drift rot | path length | max dist from start |
|---|---|---|---|---|
| Paper, R3LIVE (ArUco ground truth) | 4.57 cm | 1.62 deg | 74.9 m (dataset table) | - |
| R3LIVE run 1 / 2 / 3 | 8.50 / 7.37 / 7.77 cm | 0.84 / 1.03 / 0.95 deg | 51.0 / 50.4 / 50.2 m | 14.5-14.7 m |
| FAST-LIO2 (LiDAR-inertial only), runs 1 and 3 | 3490.5 cm | 22.61 deg | 87.2 m | 35.5 m (diverged) |

Timing (per frame, this CPU at load ~20, 1280x1024 images, map resolution 0.01 m): VIO mean 26.3 ms (median 19.0;
run 2: 32.1 ms), LIO mean 9.8 ms (median 8.0). Paper Table IV (i7-9700K, same setting): VIO 23.17 ms, LIO 18.40 ms.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__r3live.git
cd hku-mars__r3live
docker build --progress=plain -t osrr/hku-mars__r3live:demo .
mkdir -p /path/to/data     # the sequence is downloaded and converted here on the first run
docker run --rm --name osrr_r3live -e ROS_DOMAIN_ID=220 -e ROS_PORT=11520 \
    -v /path/to/data:/data osrr/hku-mars__r3live:demo
# options: -e ALGOS=r3live | "r3live fastlio";  -e RATE=0.5;  -e MESH=0;  -e SEQ=hku_campus_seq_00
```

Outputs go to `/path/to/data/out/<seq>/`: `r3live.tum`, `fastlio.tum`, logs, `rgb_pt.pcd`, `test.r3live`,
`textured_mesh.ply`. Total run ~12 min (2 x 220 s replay at 0.5x, 150 s meshing).

## Limitations / notes

- The drift comparison is approximate. The paper's 4.57 cm / 1.62 deg is measured against an ArUco ground-truth
  relative pose between start and end. Here I assume the device returns exactly to its start pose (the ArUco
  pipeline is not part of the repository). Our numbers are the same order (cm-level, about 1 deg), not exactly the
  same, and vary by about 1 cm between runs because of multithreading and timing.
- The path length we estimate (~50 m) is lower than the 74.9 m in the dataset table. Duration (101.9 s) and message
  counts match the dataset, and the maximum distance from start (~14.5 m) fits paper Fig. 8. I cannot explain the
  difference.
- The data come from a third-party ROS 2 conversion (Hugging Face mirror), not from the authors' drive. The md5sums
  and message counts are the same as in the original bags, but I could not compare the bytes with the originals.
- Odometry timestamps from `r3live_mapping` are wall-clock (`ros::Time::now()`), which is why its span is 208 s at
  0.5x replay. FAST-LIO uses bag time.
- FAST-LIO2 is a comparison I added: Experiment-1 in the paper has no baseline. It uses the Avia config with
  `blind=0.5` and a different extrinsic than R3LIVE's config. Its divergence fits the paper's claim, but this is not
  a tuned comparison. The Experiment-3 RTK sequences behind Table III (LVI-SAM, R2LIVE, VINS-Mono, FAST-LIO2) are not
  in the released dataset, so Table III could not be reproduced. Table II needs the 7-12 GB hkust_campus bags.
- Replay at 0.5x because the host was shared (load 10-25). At this rate R3LIVE processed every frame.
- CPU only (the GPU on the host was down). R3LIVE has no GPU code.
- Saving the map needs a key press in an OpenCV window, so the demo uses Xvfb + xdotool. After saving, R3LIVE calls
  `pcl_viewer`, which is not installed in the image, so it returns at once instead of blocking.
- Outputs written to the mounted volume are owned by root.
