---
venue: RAL
year: 2021
repo: hku-mars__livox_camera_calib
url: https://github.com/hku-mars/livox_camera_calib
commit: 061fdaa
paper: Pixel-Level Extrinsic Self Calibration of High Resolution LiDAR and Camera in Targetless Environments
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/eval_trials.py, docker/prepare_scene.py, docker/headless_shim.cpp, docker/calib_headless.launch
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded Koide et al. LiDAR-camera calibration dataset livox_ros1.tar.gz (Zenodo 7780490, 1.9 GB, 5 ROS1 bags, Livox Avia + 2448x2048 camera); authors' OneDrive example data 404, Baidu share needs login
demo: "paper's robustness protocol (Sec. IV-A): 5 single scenes + all 5 jointly (multi-scene node), 4 runs each from initial values uniform in +-5 deg / +-10 cm around the Koide-toolbox reference; convergence spread, agreement with the reference, residual, runtime"
run_command: docker build --progress=plain -t osrr/hku-mars__livox_camera_calib:demo . && docker run --rm --cpus=3 --name osrr_lcc -e ROS_DOMAIN_ID=396 -v <data>:/data:ro -v <out>:/out osrr/hku-mars__livox_camera_calib:demo
result: partial
result_detail: "24/24 runs return an extrinsic (single scene 55-80 s, multi 210 s); multi-scene converges consistently (3/4 within 0.35 deg / 1 cm, 0.17 deg / 7.9 cm from Koide ref) but single scenes from +-5 deg/+-10 cm do not (0/20 converge to a common value; spread 3.8-8.7 deg / 32-175 cm); paper: all 20 runs of all 7 settings converge; demo prints RESULT: FAIL"
fixes: authors' data unavailable -> public Koide livox dataset with Koide-toolbox reference; LD_PRELOAD shim for cv::imshow/waitKey and the endless getchar()/getc(stdin) loop; headless launch without rviz; /home/ycj/data/calib created for the hard-coded imwrite paths; multi-scene inputs written as <i>.bmp/<i>.pcd
image_size: 4.13 GB
build_minutes: 2
work_minutes: 85
date: "2026-12-07"
---

## Summary

livox_camera_calib (targetless LiDAR-camera extrinsic calibration from voxel-plane-intersection LiDAR
edges matched to image Canny edges, with rough grid-search initialisation and a Ceres refinement)
builds unchanged on ROS Noetic (Ceres 1.14, PCL 1.10, OpenCV 4) and runs headless in Docker on 3 CPU
cores. The authors' example data (OneDrive) returns HTTP 404, and the Baidu mirror needs a login. No
public mirror of the pcd files was found: GitHub forks and related repositories have only the
images. So the demo uses the public Koide et al. Livox Avia dataset (5 outdoor scenes, about 16 s
each). The Koide-toolbox extrinsic serves as the reference, the same data and reference as the
MFCalib (IROS 2024) replication, which used this repo as a baseline.

The paper's robustness protocol (20 runs per setting, initial value uniform within +-5 deg / +-10 cm
of the nominal value) was run with 4 runs per setting:
- **Multi-scene calibration (all 5 scenes jointly)** reproduces the claim well. 3/4 runs converge to the
  same extrinsic (spread 0.03 deg / 0.8 cm among them). That extrinsic is 0.17 deg / 7.9 cm from the
  Koide reference. The fourth run stopped 0.45 deg / 24 cm away. Starting exactly at the reference
  gives the same point (0.18 deg / 7.6 cm).
- **Single-scene calibration** does not reproduce the claim on this data. None of the 5 scenes converges to a
  common value from +-5 deg / +-10 cm: the per-scene spread is 3.8 to 8.7 deg and 32 to 175 cm, and
  several runs end 5 to 9 deg off. Even started exactly at the reference, single scenes drift to 0.19
  to 1.33 deg / 7 to 64 cm from it (mostly along the optical axis). Only one scene (13_42_46) lands
  near the multi-scene result.
- Runtime: single scene 55 to 83 s on 3 cores (paper: "less than 60 seconds"); multi-scene (5 scenes) about 215 s.
- The final matching residual is about 4 px RMS (from the last Ceres cost, 2.6 to 22.7 k edge
  matches). The paper reports about 50 % of residuals within 1 px, measured on its own data with a
  1920x1080 camera.

The method works and the multi-scene mode is consistent and plausibly accurate. But the paper's
headline robustness claim for single scenes was not reproduced on substitute data (short ~16 s
accumulations of distant facades, a camera mounted rotated by 90 deg). Hence `partial`.

## Repository

- `include/lidar_camera_calib.hpp`: class `Calibration` (config, Canny image edges, voxel cutting
  + RANSAC planes + plane-intersection edges, `buildVPnp` matching, projection/colouring).
- `src/lidar_camera_calib.cpp` (single scene) and `src/lidar_camera_multi_calib.cpp` (several scenes
  jointly): `roughCalib` grid search, Ceres `vpnp_calib` (point-to-edge with distortion), matching
  distance 30 -> 11 px, result written as 4x4 T_camera_lidar.
- `src/bag_to_pcd.cpp`; `config/calib.yaml`, `multi_calib.yaml`, `config_outdoor.yaml`, `config_indoor.yaml`; launch files
  with rviz. No tests, no Dockerfile, no neural network.
- Headless quirks: OpenCV windows, `imwrite("/home/ycj/data/calib/...")`, and a final
  `while(ros::ok()) { ...; getchar(); }` loop.

## Steps

1. Read the code and the paper (arXiv 2103.01627, Sec. IV): 6 scenes + all-together, 20 runs each,
   initial value uniform within +-5 deg / +-10 cm of the CAD value; "in all 7 scene settings and 20 test
   runs of each, the pipeline converges"; "< 60 s"; cross validation with about 50 % of residuals
   within 1 px. The baselines (ACSC and Zhou et al.) are checkerboard methods and need checkerboard
   data, which neither dataset has, so they were not run.
2. Data: both OneDrive links in the README return `404`, and the Baidu share needs a login (checked by
   the earlier MFCalib replication; not worked around). I searched GitHub for mirrors.
   `skarthikbe96/livox_camera_calibration` and `alfayoung/LivoxCameraCalib` contain the authors'
   single-scene `0.png` (1920x1080, identical size), but not the pcd files; alfayoung's `0.bag` is
   their own 2024 recording. Hugging Face: nothing. I switched to the Koide et al. dataset (Zenodo
   7780490), already downloaded on this host for the MFCalib replication (mounted read-only). Its
   intrinsics and reference `T_lidar_camera` come from the Koide toolbox example page.
3. `Dockerfile`: ros:noetic-perception-focal + libceres-dev; `catkin_make -j3` built on the first try
   (warnings only, about 1 min). The upstream sources are copied before `docker/` so that changes to the
   helpers do not rebuild.
4. Headless (reused from the MFCalib replication): `docker/headless_shim.so` (LD_PRELOAD) turns highgui
   calls into no-ops, saves each `imshow` window as `<name>_first/_last.png` in the run dir, and exits
   on `getchar()`/`getc(stdin)`. That call is only reached after the result file is written.
   `docker/calib_headless.launch` runs either node without rviz.
5. `docker/eval_trials.py`: per setting, draw the initial extrinsic (ZYX Euler +-ROT_DEG per angle,
   +-TRANS_M per axis, seeded). Write calib.yaml/config.yaml, run roslaunch on the private master
   (port 11696), and read the result. Report the error vs. the reference, the deviation from the setting's
   medoid/median extrinsic ("converged" = within 0.5 deg / 3 cm of it), the RMS residual
   sqrt(2*final_cost/N) from the last Ceres report, and the runtime. For the multi-scene node, the scene
   images are written as `<i>.bmp` and the pcds are symlinked as `<i>.pcd`.
6. A first test run found a regex bug in the residual parser (`pnp size:6535`, no space). Fixed. Then
   the full run (5 scenes x 4 + multi x 4, about 40 min), and a fixed-point run started exactly at the
   reference (`TRIALS=1 ROT_DEG=0 TRANS_M=0`, about 9 min).

## Result

Full demo (host load average 1.7 at start, 2.0 at end; container capped at 3 CPUs; the nodes are
mostly single-threaded, docker stats showed ~60 % CPU):

```
[demo] rosbag2_2023_03_09-13_42_46  trial 0  init 5.29 deg / 14.17 cm -> final vs ref 0.67 deg / 30.87 cm, 6535 matches, residual 3.87 px (80 s, rc=0)
[demo] rosbag2_2023_03_09-13_42_46  trial 1  init 2.56 deg / 14.65 cm -> final vs ref 0.23 deg / 13.06 cm, 6301 matches, residual 4.00 px (83 s, rc=0)
[demo] rosbag2_2023_03_09-13_42_46  trial 2  init 6.36 deg /  9.77 cm -> final vs ref 8.10 deg / 169.89 cm, 3827 matches, residual 4.48 px (79 s, rc=0)
...
[demo] ALL_SCENES                   trial 0  init 4.95 deg /  7.18 cm -> final vs ref 0.20 deg /  8.02 cm, 22573 matches, residual 4.15 px (213 s, rc=0)
[demo] ALL_SCENES                   trial 1  init 6.00 deg /  4.70 cm -> final vs ref 0.45 deg / 24.21 cm, 21106 matches, residual 4.28 px (227 s, rc=0)
[demo] ALL_SCENES                   trial 2  init 3.81 deg /  7.07 cm -> final vs ref 0.17 deg /  7.61 cm, 22635 matches, residual 4.12 px (219 s, rc=0)
[demo] ALL_SCENES                   trial 3  init 4.81 deg / 10.12 cm -> final vs ref 0.19 deg /  7.99 cm, 22557 matches, residual 4.14 px (209 s, rc=0)
[demo] ---- per setting: spread of converged extrinsics (consistency) and agreement with the reference ----
[demo] setting                         ok converged  spread_deg   spread_cm med_vs_ref_d med_vs_ref_cm  resid_px  time_s
[demo] rosbag2_2023_03_09-13_42_46   4/4     0/4          8.672      174.62         0.67        13.13      4.05      80
[demo] rosbag2_2023_03_09-13_44_10   4/4     0/4          3.779      100.42         3.22        62.29      3.99      78
[demo] rosbag2_2023_03_09-13_44_54   4/4     0/4          4.884       37.36         0.46        55.21      4.24      64
[demo] rosbag2_2023_03_09-13_46_10   4/4     0/4          5.201       32.07         0.64        14.14      4.37      70
[demo] rosbag2_2023_03_09-13_46_54   4/4     0/4          8.185       52.98         0.79        50.79      4.76      69
[demo] ALL_SCENES                    4/4     3/4          0.345       21.83         0.17         7.85      4.17     217
[demo] ---- single-scene medians vs. the all-scenes (multi) median ----
[demo] rosbag2_2023_03_09-13_42_46  0.601 deg / 15.97 cm
[demo] rosbag2_2023_03_09-13_44_10  3.264 deg / 61.85 cm
[demo] rosbag2_2023_03_09-13_44_54  0.466 deg / 49.45 cm
[demo] rosbag2_2023_03_09-13_46_10  0.633 deg / 19.95 cm
[demo] rosbag2_2023_03_09-13_46_54  0.730 deg / 48.72 cm
[demo] 24/24 runs produced a result; 3/24 converged to within 0.5 deg / 3 cm of their setting's median
[demo] RESULT: FAIL
```

(spread = max deviation of a run from the setting's median extrinsic; ALL_SCENES: the 3 converged runs
are within 0.03 deg / 0.8 cm of each other; the outlier is trial 1.)

Fixed-point check (start exactly at the Koide reference; host load 1.7 -> 1.1):

| setting | final vs. reference | runtime |
|---|---|---|
| 13_42_46 | 0.19 deg / 7.0 cm | 74 s |
| 13_44_10 | 1.33 deg / 40.9 cm | 74 s |
| 13_44_54 | 0.64 deg / 63.6 cm | 55 s |
| 13_46_10 | 0.62 deg / 20.1 cm | 55 s |
| 13_46_54 | 0.83 deg / 22.5 cm | 61 s |
| all 5 scenes (multi) | **0.18 deg / 7.6 cm** | 210 s |

Comparison with the paper (Sec. IV-A, own Avia + D435i data, 20 s accumulation, 6 scenes):

| claim | paper | here (Koide data) |
|---|---|---|
| convergence from +-5 deg / +-10 cm | 7/7 settings, 20/20 runs each | multi: 3/4 runs; single scenes: 0/4 in each of 5 |
| multi-scene result within the single-scene 3-sigma bounds | yes | single-scene results are 0.5 to 3.3 deg / 16 to 62 cm from the multi result |
| runtime | < 60 s | 55 to 83 s single, ~215 s multi (3 CPU cores, host load ~2) |
| residual | ~50 % within 1 px | RMS ~4 px (2448x2048 image) |

For reference, the MFCalib (IROS 2024) replication ran this same code (as its baseline) on the same 5
scenes from smaller perturbations (1 deg / 8.5 cm, 2 runs per scene). It got 0.75 deg / 34.0 cm mean error vs.
the Koide reference (MFCalib 0.56 deg / 38.3 cm). This is consistent with the single-scene numbers
above. MFCalib's paper reports this method (Yuan) at 0.70 deg / 11.51 cm on its own SZU data.

Outputs (local): `/data/ecervera/replication_scratch/hku-mars__livox_camera_calib/out/` (`results.csv`,
`runs/<setting>_t<k>/{Initial_extrinsic,After_rough_extrinsic,Optimization_result,residual}_*.png`,
`extrinsic.txt`, `node.log`), `out_ref/` (fixed-point run), `run_full.log`, `run_ref.log`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__livox_camera_calib.git
cd hku-mars__livox_camera_calib
docker build --progress=plain -t osrr/hku-mars__livox_camera_calib:demo .
# public data, no login (1.9 GB):
mkdir -p <data> <out> && curl -L -o <data>/livox_ros1.tar.gz \
  https://zenodo.org/api/records/7780490/files/livox_ros1.tar.gz/content
tar xzf <data>/livox_ros1.tar.gz -C <data>        # -> <data>/livox_ros1/*.bag
docker run --rm --cpus=3 --name osrr_lcc -e ROS_DOMAIN_ID=396 \
  -v <data>:/data:ro -v <out>:/out osrr/hku-mars__livox_camera_calib:demo      # ~45 min
# options: -e TRIALS=4 -e MULTI_TRIALS=4 -e MULTI=0|1 -e ROT_DEG=5 -e TRANS_M=0.10 -e SEED=0
#          -e CONFIG=outdoor|indoor -e SCENES="rosbag2_2023_03_09-13_42_46 ..."
# fixed-point check (start at the reference): -e TRIALS=1 -e ROT_DEG=0 -e TRANS_M=0
```

## Limitations / notes

- The paper's data (and the README example data) could not be obtained, so the paper's figures
  (Fig. 13, 15, 16) cannot be compared directly. The substitute scenes are outdoor, dominated by
  distant facades and trees, and only ~16 s long (the paper uses 20 s). The camera is mounted rotated by 90
  deg. The upstream `config_outdoor.yaml` parameters were used unchanged, with no per-dataset tuning.
- The reference is itself an estimate (Koide's targetless toolbox), not ground truth. The multi-scene
  result agrees with it in rotation (0.17 deg) but differs by ~8 cm in translation.
- 4 runs per setting instead of 20 (CPU time: ~45 min for 24 runs). The paper's checkerboard baselines
  (ACSC, Zhou et al.) and its cross-validation figure were not reproduced (no checkerboard data;
  the cross-validation needs per-point residuals that the node does not export). The residual reported
  here is the RMS from the final Ceres cost, not the paper's residual distribution.
- `RESULT: FAIL` of the default demo reflects the single-scene non-convergence. The gate is >= 80 % of all
  runs converging to their setting's common value.
- CPU only, no GPU. The rviz colored point cloud published at the end is not inspected; the overlays are
  saved as PNG instead.
