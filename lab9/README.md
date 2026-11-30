# VNAV Lab 9 — EuRoC MH_01_easy

## Re-run the common-timestamp evaluation

Use Python with evo, NumPy, PyYAML and matplotlib. Download the EuRoC
MH_01_easy ASL-format sequence from the course data link in
[Lab 9 Exercises](https://vnav.mit.edu/labs_2023/lab9/exercises.html).
Point `mav` at its `mav0` directory. The three estimator outputs are included.

```bash
mav=/path/to/MH_01_easy/mav0
python3 compare_common.py \
  --orb results/raw/CameraTrajectory.txt \
  --kimera results/raw/traj_vio.csv \
  --ldso results/raw/ldso-results.txt \
  --truth "$mav/state_groundtruth_estimate0/data.csv" \
  --cam0 "$mav/cam0/sensor.yaml" \
  --out evaluation
```

The script matches all methods to the same LDSO timestamps within 10 ms. It
fits SE(3) for ORB-SLAM3 and Kimera-VIO and Sim(3) for LDSO, then compares
positions in the IMU/body frame using the EuRoC camera extrinsic. Fit and
evaluation use the same shared timestamps.

## Prepare Docker build inputs

```bash
bash fetch_sources.sh
bash lab9_pipeline.sh build
sudo docker build -t ldso:lab9 ldso-build
sudo docker build -t orbslam:lab9-shutdown-fix orb-shutdown-fix
```

The fetch script verifies the commit IDs in sources.lock and generates the
archives expected by the Dockerfiles. Pass a source directory name, such as
DBoW2, to fetch just that source. The tested VM used an Ubuntu Focal local
base built with debootstrap after registry connections timed out. On a new
host, ubuntu:20.04 and its APT repositories must be reachable or the base
image must be imported locally. APT packages are not locked to the VM snapshot.

## Runtime notes

The Dockerfiles are the recipes used in the Ubuntu 20.04 VM. Their ADD
instructions expect source archives in the respective build directories.
The offline archives and the full EuRoC image dataset are stored separately.
The pipeline accepts LAB9_DATASET_ROOT, the directory containing MH_01_easy.
The original run used the corrected MH01-lf.txt mounted by the pipeline and
the upstream Kimera EuRoC LcdParams.yaml.

In the recorded ORB-SLAM3 run, the program saved the camera trajectory before
crashing in the keyframe export path. The last saved camera pose matches the
final image timestamp. The original image reproduced the error outside GDB (exit 139). The build in orb-shutdown-fix/ waits for worker shutdown and initializes the keyframe-export map pointer. One direct full-sequence verification with this fix exited 0 and produced 3678 camera poses and 125 keyframe poses. See logs/images.txt for the original image IDs.

## Reproduction evidence

The original run and the clean rebuild are archived separately. Original
raw trajectories are in `results/raw`, and the clean-build trajectories
and run logs are in `results/clean-reproduction`. The latter contains
independent verification runs for all three estimators.

Add `--holdout` to the evaluation command and select a separate output
directory to fit using the first half of elapsed time and score only the
second half. Only LDSO is scale-corrected. The clean-build holdout uses 116
fit samples and 66 held-out samples.

Figures in `figures` contain the raw two-method comparison, the aligned
two-method comparison, and the aligned three-method comparison.
