#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

dataset_root="${LAB9_DATASET_ROOT:-$HOME/datasets/vnav}"
dataset="$dataset_root/MH_01_easy/mav0"
ground_truth="$dataset/state_groundtruth_estimate0/data.csv"
results="$PWD/output/comparison"
phase="${1:-all}"
need_file() {
    if [[ ! -s "$1" ]]; then
        printf 'Missing or empty file: %s\n' "$1" >&2
        exit 1
    fi
}
case "$phase" in
    all|build|run|compare) ;;
    *) printf 'Usage: bash %s [all|build|run|compare]\n' "$0" >&2; exit 2 ;;
esac

if [[ "$phase" != build ]]; then
    need_file "$ground_truth"
fi

if [[ "$phase" == all || "$phase" == build ]]; then
    sudo docker version
    mkdir -p "$results"
    sudo docker build -f Dockerfile_ORBSLAM3 -t orbslam:latest . 2>&1 \
        | tee "$results/build-orbslam.log"
    sudo docker build -f Dockerfile_KIMERA -t kimera:latest . 2>&1 \
        | tee "$results/build-kimera.log"
    sudo docker image inspect --format '{{index .RepoTags 0}} {{.Id}}' \
        orbslam:latest kimera:latest | tee "$results/images.txt"
fi

orb_raw="$PWD/output/orbslam/CameraTrajectory.txt"
kimera_raw="$PWD/output/kimera/traj_vio.csv"
if [[ "$phase" == all || "$phase" == run ]]; then
    need_file "$dataset/cam0/data.csv"
    need_file "$dataset/cam1/data.csv"
    need_file "$dataset/imu0/data.csv"
    if [[ -z "${DISPLAY:-}" ]]; then
        printf 'Run from a terminal in the Ubuntu graphical desktop (DISPLAY is empty).\n' >&2
        exit 1
    fi
    mkdir -p "$PWD/output/orbslam" "$PWD/output/kimera" "$results"
    archive="$(mktemp -d "$results/run-XXXXXX")"
    for file in "$orb_raw" "$kimera_raw"; do
        if [[ -e "$file" ]]; then mv -- "$file" "$archive/"; fi
    done
    xhost +si:localuser:root
    trap 'xhost -si:localuser:root >/dev/null' EXIT
    for image in orbslam kimera; do
        extra_mount=()
        if [[ "$image" == orbslam ]]; then
            extra_mount=(-v "$PWD/MH01-lf.txt:/workspace/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt:ro")
        fi
        sudo docker run --rm "${extra_mount[@]}" \
            -v /tmp/.X11-unix:/tmp/.X11-unix \
            -v "$dataset_root:/datasets:ro" \
            -v "$PWD/output:/output:rw" \
            -v "$PWD/params:/kimera_params:ro" \
            -e DISPLAY "$image:latest" 2>&1 | tee "$archive/$image.log"
        if [[ "$image" == orbslam ]]; then need_file "$orb_raw"; else need_file "$kimera_raw"; fi
    done
fi

if [[ "$phase" == all || "$phase" == compare ]]; then
    need_file "$orb_raw"
    need_file "$kimera_raw"
    command -v evo_traj >/dev/null || {
        printf 'Install evo and activate its virtual environment first.\n' >&2
        exit 1
    }
    mkdir -p "$results"
    python3 fix_timestamps.py
    kimera="$PWD/output/kimera/kimera.txt"
    orb="$PWD/output/orbslam/orb_slam3.txt"
    cd "$results"
    evo_traj_path="$(command -v evo_traj)"
    evo_headless() {
        python3 -c 'import sys, runpy
from evo.tools.settings import SETTINGS
SETTINGS.plot_backend = "Agg"
sys.argv.pop(0)
runpy.run_path(sys.argv[0], run_name="__main__")' "$evo_traj_path" "$@"
    }
    evo_headless euroc "$ground_truth" --save_as_tum
    evo_headless tum "$kimera" "$orb" --plot_mode xy --save_plot raw.pdf | tee raw.log
    evo_headless tum "$kimera" "$orb" --ref data.tum --align \
        --plot_mode xy --save_plot aligned.pdf | tee aligned.log
fi
