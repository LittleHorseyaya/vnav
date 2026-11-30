import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

parser = argparse.ArgumentParser(description="Compare trajectories at the same EuRoC timestamps.")
parser.add_argument("--orb", required=True, type=Path)
parser.add_argument("--kimera", required=True, type=Path)
parser.add_argument("--ldso", required=True, type=Path)
parser.add_argument("--truth", required=True, type=Path)
parser.add_argument("--cam0", required=True, type=Path)
parser.add_argument("--out", required=True, type=Path)
parser.add_argument("--holdout", action="store_true",
                    help="Fit on the first half of elapsed time and evaluate on the second half.")
args = parser.parse_args()

def read_whitespace(path, timestamp_divisor=1.0):
    data = np.loadtxt(path, ndmin=2)
    if data.shape[1] != 8:
        raise ValueError(f"{path}: expected eight TUM columns")
    return PoseTrajectory3D(positions_xyz=data[:,1:4],
                            orientations_quat_wxyz=data[:,[7,4,5,6]],
                            timestamps=data[:,0]/timestamp_divisor)

def nearest(stamps, query):
    right = np.clip(np.searchsorted(stamps, query), 1, len(stamps)-1)
    left = right-1
    return np.where(query-stamps[left] <= stamps[right]-query, left, right)

def subset(trajectory, indices, timestamps):
    return PoseTrajectory3D(poses_se3=np.asarray(trajectory.poses_se3)[indices],
                            timestamps=timestamps)

methods = {
    "ORB-SLAM3": read_whitespace(args.orb, 1e9),
    "Kimera-VIO": file_interface.read_euroc_csv_trajectory(args.kimera),
    "LDSO": read_whitespace(args.ldso),
}
truth = file_interface.read_euroc_csv_trajectory(args.truth)
for name, trajectory in {**methods, "Ground truth":truth}.items():
    if (trajectory.num_poses < 2 or not np.isfinite(trajectory.timestamps).all()
            or not np.isfinite(trajectory.poses_se3).all()
            or not (np.diff(trajectory.timestamps) > 0).all()):
        raise ValueError(f"{name}: invalid poses or timestamps")

# Use the sparsest estimator as the anchor so all results use identical frames.
# 10 ms is below half of the 50 ms camera sampling interval.
anchor = methods["LDSO"].timestamps
indexed = {name: nearest(traj.timestamps, anchor)
           for name, traj in {**methods, "Ground truth":truth}.items()}
keep = np.logical_and.reduce([
    np.abs(traj.timestamps[indexed[name]]-anchor) <= .010
    for name, traj in {**methods, "Ground truth":truth}.items()
])
stamps = anchor[keep]
if len(stamps) < 3 or any(len(np.unique(idx[keep])) != len(stamps) for idx in indexed.values()):
    raise ValueError("Expected at least three unique shared matches")

fit_count = -1
scored = slice(None)
if args.holdout:
    midpoint = (stamps[0]+stamps[-1])/2
    fit_count = int(np.searchsorted(stamps, midpoint))
    if min(fit_count, len(stamps)-fit_count) < 3:
        raise ValueError("Expected at least three matches on each side of the midpoint")
    scored = slice(fit_count, None)
score_stamps = stamps[scored]

ref_body = subset(truth, indexed["Ground truth"][keep], stamps)
body_poses = np.asarray(ref_body.poses_se3)
calibration = yaml.safe_load(args.cam0.read_text().replace("%YAML:1.0", ""))
body_from_camera = np.array(calibration["T_BS"]["data"]).reshape(4, 4)
camera_from_body = np.linalg.inv(body_from_camera)
ref_camera = PoseTrajectory3D(poses_se3=body_poses@body_from_camera, timestamps=stamps)
ref_positions = ref_body.positions_xyz
rows, errors = [], {}
args.out.mkdir(parents=True, exist_ok=True)
for name, traj in methods.items():
    est = subset(traj, indexed[name][keep], stamps)
    mono = name == "LDSO"
    _, _, scale = est.align(ref_camera if mono else ref_body, correct_scale=mono, n=fit_count)
    poses = np.asarray(est.poses_se3)
    if mono:
        poses = poses@camera_from_body
    error = np.linalg.norm(poses[scored, :3,3]-ref_positions[scored], axis=1)
    errors[name] = error
    rows.append(dict(method=name, common_poses=len(score_stamps), span_s=score_stamps[-1]-score_stamps[0],
                     scale=scale, rmse_m=np.sqrt(np.mean(error**2)), median_m=np.median(error),
                     p95_m=np.percentile(error,95), max_m=np.max(error)))

with (args.out/"common-timestamps-metrics.csv").open("w", newline="", encoding="utf-8") as stream:
    writer=csv.DictWriter(stream, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
with (args.out/"common-timestamps-errors.csv").open("w", newline="", encoding="utf-8") as stream:
    writer=csv.writer(stream)
    writer.writerow(["timestamp_s", "orbslam3_m", "kimera_m", "ldso_m"])
    writer.writerows(zip(score_stamps, *errors.values()))

fig, ax=plt.subplots(figsize=(9.5,3.8),layout="constrained")
for (name,error), color in zip(errors.items(), ["#0072b2","#009e73","#d55e00"]):
    ax.scatter(score_stamps-stamps[0], error*100, label=name, color=color, s=7, alpha=.78, linewidths=0)
plot_label = "held-out shared timestamps" if args.holdout else "shared timestamps"
ax.set(title=f"EuRoC MH_01_easy | {len(score_stamps)} {plot_label}",
       xlabel="Time since first shared sample (s)", ylabel="3D position error (cm)")
ax.grid(alpha=.25)
ax.legend()
fig.savefig(args.out/"common-timestamps-errors.pdf")
fig.savefig(args.out/"common-timestamps-errors.png",dpi=120)
if args.holdout:
    print(f"Fit samples: {fit_count}; held-out samples: {len(score_stamps)}; split: {midpoint-stamps[0]:.2f} s after first shared sample")
for row in rows:
    print(row)
