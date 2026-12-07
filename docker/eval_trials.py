#!/usr/bin/env python3
"""Robustness/consistency protocol of the paper (Sec. IV-A) on the Koide livox dataset.

For every scene (single-scene node lidar_camera_calib) and for all scenes together (multi-scene node
lidar_camera_multi_calib), TRIALS runs start from a random initial extrinsic drawn uniformly from
+-ROT_DEG per ZYX Euler angle and +-TRANS_M per translation axis around a nominal value (paper:
+-5 deg / +-10 cm around the CAD value, 20 runs; here the nominal value is the reference below).
Reported: convergence spread per setting (the paper's "converges to almost the same value"),
agreement with the reference, the final matching residual from Ceres, and runtime.
Reference = Koide et al. direct_visual_lidar_calibration result for this dataset
(T_lidar_camera = [x y z qx qy qz qw], toolbox example page)."""
import os, sys, subprocess, time, shutil, glob, re
import numpy as np

REPO = "/catkin_ws/src/livox_camera_calib"
CONFIG = os.environ.get("CONFIG", "outdoor")
CFG_TPL = os.path.join(REPO, "config/config_%s.yaml" % CONFIG)
LAUNCH = os.path.join(REPO, "docker/calib_headless.launch")
ROUGH = os.environ.get("ROUGH", "true")
OUT = os.environ.get("OUT", "/out")
TRIALS = int(os.environ.get("TRIALS", "4"))
MTRIALS = int(os.environ.get("MULTI_TRIALS", str(TRIALS)))
MULTI = os.environ.get("MULTI", "1") == "1"
ROT_DEG = float(os.environ.get("ROT_DEG", "5.0"))
TRANS_M = float(os.environ.get("TRANS_M", "0.10"))
SEED = int(os.environ.get("SEED", "0"))
TIMEOUT = int(os.environ.get("RUN_TIMEOUT", "1800"))
CONV_DEG, CONV_CM = 0.5, 3.0   # "converged to the same value": within this of the setting's median
K = [1452.711762456289, 0.0, 1265.25895179213, 0.0, 1455.877531619469, 1045.818593664107, 0.0, 0.0, 1.0]
D = [-0.04203564850455424, 0.0873170980751213, 0.002386381727224478, 0.005629700706305988, -0.04251149335870252]
REF_T_LIDAR_CAM = [0.023215513184544914, -0.049304803782681345, -0.0010268378243773314,
                   0.002756788930227678, 0.7121675520572427, 0.0038417302647440915, 0.7019936032615696]

def quat2R(x, y, z, w):
    n = np.sqrt(x*x+y*y+z*z+w*w); x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def Rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def Ry(a): c, s = np.cos(a), np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rx(a): c, s = np.cos(a), np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])

def rot_err(R1, R2):
    dR = R1 @ R2.T
    return np.degrees(np.arccos(np.clip((np.trace(dR)-1)/2, -1, 1)))

def errs(T, Tref):
    return rot_err(T[:3,:3], Tref[:3,:3]), np.linalg.norm(T[:3,3]-Tref[:3,3])

T_lc = np.eye(4); T_lc[:3,:3] = quat2R(*REF_T_LIDAR_CAM[3:]); T_lc[:3,3] = REF_T_LIDAR_CAM[:3]
T_ref = np.linalg.inv(T_lc)   # camera <- lidar: convention of ExtrinsicMat and the result file

cfg_tpl = open(CFG_TPL).read()
scenes = sorted(d for d in glob.glob(os.path.join(OUT, "scenes", "*")) if os.path.exists(os.path.join(d, "scene.pcd")))
rng = np.random.default_rng(SEED)

# multi-scene input layout: <dir>/image/<i>.bmp, <dir>/pcd/<i>.pcd
mdir = os.path.join(OUT, "multi_input")
if MULTI and len(scenes) > 1:
    import cv2
    shutil.rmtree(mdir, ignore_errors=True)
    os.makedirs(os.path.join(mdir, "image")); os.makedirs(os.path.join(mdir, "pcd"))
    for i, sc in enumerate(scenes):
        cv2.imwrite(os.path.join(mdir, "image", "%d.bmp" % i), cv2.imread(os.path.join(sc, "scene.png")))
        os.symlink(os.path.join(sc, "scene.pcd"), os.path.join(mdir, "pcd", "%d.pcd" % i))
settings = [(os.path.basename(sc), sc, TRIALS) for sc in scenes]
if MULTI and len(scenes) > 1:
    settings.append(("ALL_SCENES", None, MTRIALS))

def parse_log(path):
    txt = open(path, errors="replace").read()
    costs = re.findall(r"Ceres Solver Report: Iterations: \d+, Initial cost: ([0-9.e+-]+), Final cost: ([0-9.e+-]+)", txt)
    sizes = re.findall(r"pnp size:\s*(\d+)", txt)
    if costs and sizes:
        n = int(sizes[-1]); c = float(costs[-1][1])
        return n, (np.sqrt(2*c/n) if n else float("nan"))
    return 0, float("nan")

rows = []
for name, sc, ntr in settings:
    for k in range(ntr):
        run = os.path.join(OUT, "runs", "%s_t%d" % (name, k))
        shutil.rmtree(run, ignore_errors=True); os.makedirs(run)
        T0 = T_ref.copy()
        a = np.radians(rng.uniform(-ROT_DEG, ROT_DEG, 3))
        T0[:3,:3] = Rz(a[0]) @ Ry(a[1]) @ Rx(a[2]) @ T_ref[:3,:3]
        T0[:3,3] = T_ref[:3,3] + rng.uniform(-TRANS_M, TRANS_M, 3)
        data = ",\n         ".join(", ".join("%.9f" % x for x in T0[i]) for i in range(4))
        cfg = re.sub(r"data:\s*\[[^\]]*\]", "data: [" + data + "]", cfg_tpl, count=1)
        open(os.path.join(run, "config.yaml"), "w").write(cfg)
        res = os.path.join(run, "extrinsic.txt")
        if sc is not None:
            node = "lidar_camera_calib"
            common = "  image_file: \"%s/scene.png\"\n  pcd_file: \"%s/scene.pcd\"\n  result_file: \"%s\"\n" % (sc, sc, res)
        else:
            node = "lidar_camera_multi_calib"
            common = ("  image_path: \"%s/image\"\n  pcd_path: \"%s/pcd\"\n  result_path: \"%s\"\n  data_num: %d\n"
                      % (mdir, mdir, res, len(scenes)))
        open(os.path.join(run, "calib.yaml"), "w").write(
            "common:\n%scamera:\n  camera_matrix: %s\n  dist_coeffs: %s\ncalib:\n  calib_config_file: \"%s/config.yaml\"\n  use_rough_calib: %s\n"
            % (common, K, D, run, ROUGH))
        env = dict(os.environ, LD_PRELOAD=os.path.join(REPO, "docker/headless_shim.so"), LCC_OUT=run)
        t0 = time.time()
        with open(os.path.join(run, "node.log"), "w") as lf:
            try:
                rc = subprocess.run(["roslaunch", "--wait", LAUNCH, "node:=" + node,
                                     "calib_yaml:=" + os.path.join(run, "calib.yaml")],
                                    stdout=lf, stderr=subprocess.STDOUT, env=env, timeout=TIMEOUT,
                                    cwd=run).returncode
            except subprocess.TimeoutExpired:
                rc = "timeout"
        dt = time.time() - t0
        e0 = errs(T0, T_ref)
        T = np.loadtxt(res, delimiter=",") if os.path.exists(res) else None
        e1 = errs(T, T_ref) if T is not None else (float("nan"), float("nan"))
        npnp, rms = parse_log(os.path.join(run, "node.log"))
        rows.append(dict(setting=name, trial=k, T=T, e0r=e0[0], e0t=e0[1]*100, e1r=e1[0], e1t=e1[1]*100,
                         dt=dt, n=npnp, rms=rms))
        print("[demo] %-28s trial %d  init %.2f deg / %5.2f cm -> final vs ref %.2f deg / %5.2f cm, "
              "%d matches, residual %.2f px (%.0f s, rc=%s)"
              % (name, k, e0[0], e0[1]*100, e1[0], e1[1]*100, npnp, rms, dt, rc), flush=True)

if not rows:
    print("[demo] RESULT: FAIL (no scenes)"); sys.exit(1)

print("[demo] ---- per setting: spread of converged extrinsics (consistency) and agreement with the reference ----")
print("[demo] %-28s %5s %9s %11s %11s %12s %12s %9s %7s" % ("setting", "ok", "converged", "spread_deg", "spread_cm",
      "med_vs_ref_d", "med_vs_ref_cm", "resid_px", "time_s"))
csv = ["setting,trial,init_rot_deg,init_trans_cm,final_rot_deg,final_trans_cm,dev_from_median_deg,dev_from_median_cm,matches,residual_px,runtime_s,T_camera_lidar(12)"]
n_conv = n_all = 0; all_ok = True; meds = {}
for name, _, _ in settings:
    R = [r for r in rows if r["setting"] == name]
    good = [r for r in R if r["T"] is not None]
    all_ok &= len(good) == len(R)
    if not good:
        print("[demo] %-28s 0/%d produced a result" % (name, len(R))); continue
    # median extrinsic: rotation = chordal L2 mean projected to SO(3) (median-robust enough here), translation = median
    Ts = np.array([r["T"] for r in good])
    t_med = np.median(Ts[:, :3, 3], axis=0)
    # pick the run whose rotation is closest to all others (medoid) as the rotation median
    D_ = np.array([[rot_err(a[:3,:3], b[:3,:3]) for b in Ts] for a in Ts])
    R_med = Ts[np.argmin(D_.sum(1)), :3, :3]
    Tm = np.eye(4); Tm[:3,:3] = R_med; Tm[:3,3] = t_med; meds[name] = Tm
    dev = [(rot_err(r["T"][:3,:3], R_med), np.linalg.norm(r["T"][:3,3]-t_med)*100) for r in good]
    conv = sum(1 for d in dev if d[0] < CONV_DEG and d[1] < CONV_CM)
    n_conv += conv; n_all += len(R)
    for r, d in zip(good, dev):
        csv.append("%s,%d,%.4f,%.3f,%.4f,%.3f,%.4f,%.3f,%d,%.3f,%.1f,%s" % (r["setting"], r["trial"], r["e0r"], r["e0t"],
                   r["e1r"], r["e1t"], d[0], d[1], r["n"], r["rms"], r["dt"], " ".join("%.6f" % x for x in r["T"][:3].ravel())))
    em = errs(Tm, T_ref)
    print("[demo] %-28s %2d/%-2d %4d/%-4d %11.3f %11.2f %12.2f %12.2f %9.2f %7.0f" % (
        name, len(good), len(R), conv, len(R), max(d[0] for d in dev), max(d[1] for d in dev),
        em[0], em[1]*100, np.nanmean([r["rms"] for r in good]), np.mean([r["dt"] for r in good])))
if "ALL_SCENES" in meds:
    print("[demo] ---- single-scene medians vs. the all-scenes (multi) median ----")
    for name in meds:
        if name == "ALL_SCENES": continue
        e = errs(meds[name], meds["ALL_SCENES"])
        print("[demo] %-28s %.3f deg / %.2f cm" % (name, e[0], e[1]*100))
with open(os.path.join(OUT, "results.csv"), "w") as f:
    f.write("\n".join(csv) + "\n")
print("[demo] %d/%d runs produced a result; %d/%d converged to within %.1f deg / %.0f cm of their setting's median"
      % (sum(r["T"] is not None for r in rows), len(rows), n_conv, n_all, CONV_DEG, CONV_CM))
passed = all_ok and n_conv >= 0.8 * n_all
print("[demo] PASS criterion: every run returns an extrinsic and >=80% of runs converge to the same value "
      "(paper: all 20 runs of all 7 settings converge); agreement with the Koide reference is reported, not gated")
print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
