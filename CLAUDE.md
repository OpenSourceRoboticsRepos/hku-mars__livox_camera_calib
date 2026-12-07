# CLAUDE.md

## What this is
livox_camera_calib (Yuan et al., "Pixel-Level Extrinsic Self Calibration of High Resolution LiDAR and
Camera in Targetless Environments", RA-L 2021): targetless LiDAR-camera extrinsic calibration for
high-resolution (Livox, non-repetitive) LiDARs. Depth-continuous LiDAR edges are extracted as
intersections of RANSAC planes fitted inside voxels, matched to Canny edges of the camera image, and the
extrinsic is refined with Ceres (point-to-edge-line residuals that include the camera distortion), with
the matching distance shrinking from 30 to 11 px. An optional rough calibration (grid search that
maximises the fraction of matched edge points) widens the convergence basin. Classical geometry
only, no neural network.

## Build
ROS 1 catkin package (README: Kinetic/Melodic; builds unchanged on Noetic). Deps: cv_bridge,
pcl_ros/pcl_conversions, PCL, OpenCV, Ceres (1.14 API: `ceres::LocalParameterization`), Eigen.
`catkin_make` builds `lidar_camera_calib` (single scene), `lidar_camera_multi_calib` (several scenes
jointly) and `bag_to_pcd` (bag -> pcd).

## Run
- Single scene: `roslaunch livox_camera_calib calib.launch` loads `config/calib.yaml` (image_file,
  pcd_file, result_file, camera K and distortion, calib_config_file, use_rough_calib).
- Multi scene: `roslaunch livox_camera_calib multi_calib.launch` loads `config/multi_calib.yaml`
  (image_path/<i>.bmp, pcd_path/<i>.pcd for i < data_num, result_path).
- `config/config_outdoor.yaml` / `config_indoor.yaml`: initial `ExtrinsicMat` (T_camera_lidar) and the
  Canny/voxel/plane/RANSAC parameters. The result (4x4 T_camera_lidar, comma separated) goes to
  result_file.

## Architecture
- `include/lidar_camera_calib.hpp`: class `Calibration` (config loading, image Canny edges, voxel
  cutting, plane fitting, plane-intersection edges, `buildVPnp` edge matching, projections, colouring).
- `src/lidar_camera_calib.cpp` / `src/lidar_camera_multi_calib.cpp`: main(), `roughCalib`, the Ceres
  `vpnp_calib` cost, the coarse-to-fine loop, writing the result.
- Upstream quirks: OpenCV windows (`imshow`/`waitKey`), rviz in the launch files, hard-coded
  `imwrite("/home/ycj/data/calib/...")` in the single-scene node, and an endless
  `while(ros::ok()) getchar();` loop at the end.

## Docker (replication)
- `Dockerfile` (ros:noetic-perception-focal + libceres-dev 1.14, catkin_make -j3; upstream sources
  are copied before `docker/` so helper changes do not trigger a rebuild).
- `docker/headless_shim.cpp` -> `headless_shim.so` (LD_PRELOAD): no-op highgui windows, saves every
  `imshow` frame to `$LCC_OUT` as PNG (first/last per window), and `getchar()`/`getc(stdin)` exit the node.
- `docker/calib_headless.launch`: calib/multi_calib launch without rviz (`node:=`, `calib_yaml:=`).
- `docker/prepare_scene.py`: ROS1 bag -> accumulated binary PCD (<= 30 s) + first image.
- `docker/eval_trials.py`: the paper's robustness protocol (Sec. IV-A): per scene and for all scenes
  together, TRIALS runs from initial values uniform in +-ROT_DEG per Euler angle / +-TRANS_M per axis
  (default 5 deg / 10 cm, as in the paper) around the reference. Reports convergence spread,
  agreement with the reference, the Ceres residual, runtime; writes `/out/results.csv`.
- `docker/run_demo.sh`: default CMD; roscore on port 11696, prepares scenes, runs the trials, prints
  `[demo] RESULT: PASS|FAIL`.
- Data: the authors' OneDrive example data is gone (404), and the Baidu share needs a login. The demo
  uses the Koide et al. dataset (Zenodo 7780490, `livox_ros1.tar.gz`, Livox Avia + 2448x2048
  camera). Reference = Koide toolbox result from its example page.

```
docker build --progress=plain -t osrr/hku-mars__livox_camera_calib:demo .
docker run --rm --cpus=3 --name osrr_lcc -e ROS_DOMAIN_ID=396 -v <data>:/data:ro -v <out>:/out \
  osrr/hku-mars__livox_camera_calib:demo
# env: TRIALS=4 MULTI_TRIALS=4 MULTI=1 ROT_DEG=5 TRANS_M=0.10 SEED=0 CONFIG=outdoor SCENES="<bag names>"
```
