#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
IMAGE_NAME="hdmapping_loop_closure_inspection"
RENDER_IMAGE_NAME="hdmapping_loop_closure_render"
BUILD_JOBS="${HDMAPPING_BUILD_JOBS:-2}"
OPENCL=auto
VIEWS=true
DATA_DIR="$HOME/hdmapping-benchmark/data"
OUTPUT_DIR=""
FORCE=true
DETECTOR_ARGS=()
COMPARE_ARGS=()
RESULTS=(ground_truth_loops.csv ground_truth_loops.png loop_comparison.csv loop_comparison.md loop_clouds loop_views)

usage() {
    echo "Usage: $0 [--data-dir DIRECTORY] [--output-dir DIRECTORY] [--radius METERS]"
    echo "          [--min-time-gap SECONDS] [--merge-gap METERS] [--limit-window METERS]"
    echo "          [--keyframe-spacing METERS] [--cut-radius METERS] [--section-time SECONDS]"
    echo "          [--voxel-size METERS] [--threshold METERS] [--max-pose-gap SECONDS]"
    echo "          [--alignment source|none] [--opencl auto|nvidia|intel|amd|cpu] [--no-views]"
    echo "          [--no-force]"
    echo
    echo "Step 10: find loops in the ground-truth trajectory (<data-dir>/tum/ground_truth.tum,"
    echo "written by Step 4), draw them on a 3D plot and compare how each loop-closing"
    echo "algorithm recreates the point cloud of every loop."
    echo "The plot opens in an interactive window at the end if a display is available; close"
    echo "it to finish. Unset DISPLAY to run without the window."
    echo "Skipped when no selected algorithm has loop_closure_supported = yes in algorithms.conf."
    echo
    echo "Defaults depend on the dataset's sensor (<data-dir>/canonical_sensor): the first value"
    echo "is for hdl64 (KITTI, a car), the second for the others."
    echo "Loops in the ground truth:"
    echo "  --radius            maximum distance between the two loop poses (3 m | 0.7 m)"
    echo "  --min-time-gap      minimum time between them (30 s | 30 s)"
    echo "A stretch driven back and forth yields one loop, at its limit:"
    echo "  --merge-gap         stretches interrupted for a shorter path than this are one (10 m | 3 m)"
    echo "  --limit-window      path length at the limit searched for the closest pair (10 m | 2 m)"
    echo "  --keyframe-spacing  path length between the poses searched (0.5 m | 0.05 m)"
    echo "Comparison of the ground-truth sections placed at ground-truth and algorithm poses:"
    echo "  --cut-radius        maximum distance of points from their pose (50 m | 20 m)"
    echo "  --section-time      duration of a section, centred on its pose (1 s | 5 s)"
    echo "  --voxel-size        voxel filter of each section, 0 disables it (0.2 m | 0.05 m)"
    echo "  --threshold         precision/recall distance (0.2 m | 0.05 m)"
    echo "  --max-pose-gap      longest gap between algorithm poses that is interpolated (1 s | 1 s)"
    echo "  --alignment         source: move each algorithm so its source pose matches the ground"
    echo "                      truth (default); none: use the Step 4 poses as they are"
    echo "The clouds of each loop are rendered from the same 14 views, source points in blue and"
    echo "target points in red:"
    echo "  --opencl            OpenCL device (default: auto)"
    echo "  --no-views          skip rendering"
    echo "Set HDMAPPING_BUILD_JOBS to limit compilation parallelism (default: 2)."
    echo "Input defaults to \$HOME/hdmapping-benchmark/data."
    echo "Output defaults to <data-dir>/step10_loop_closure."
    echo "Set ONLY_ALGOS=\"id1 id2 ...\" to select algorithms from algorithms.conf."
    echo "Existing results are replaced by default. Use --no-force to preserve them."
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
        --data-dir|--output-dir|--radius|--min-time-gap|--merge-gap|--limit-window|--keyframe-spacing|\
        --cut-radius|--section-time|--voxel-size|--threshold|--max-pose-gap|--alignment)
            if [[ $# -lt 2 || -z "$2" || "$2" == --* ]]; then
                echo "ERROR: $1 requires a value" >&2
                exit 1
            fi
            case "$1" in
                --data-dir) DATA_DIR="$2" ;;
                --output-dir) OUTPUT_DIR="$2" ;;
                --radius|--min-time-gap|--merge-gap|--limit-window|--keyframe-spacing) DETECTOR_ARGS+=("$1=$2") ;;
                *) COMPARE_ARGS+=("$1=$2") ;;
            esac
            shift 2
            ;;
        --opencl)
            if [[ $# -lt 2 || ! "$2" =~ ^(auto|nvidia|intel|amd|cpu)$ ]]; then
                echo "ERROR: --opencl requires auto, nvidia, intel, amd or cpu" >&2
                exit 1
            fi
            OPENCL="$2"
            shift 2
            ;;
        --no-views)
            VIEWS=false
            shift
            ;;
        --no-force)
            FORCE=false
            shift
            ;;
        *)
            echo "ERROR: unknown argument: $1" >&2
            usage >&2
            exit 1
            ;;
    esac
done

source "$REPO_DIR/algos_lib.sh"
source "$SCRIPT_DIR/opencl_lib.sh"
check_only_algos

if [[ ! "$BUILD_JOBS" =~ ^[1-9][0-9]*$ ]]; then
    echo "ERROR: HDMAPPING_BUILD_JOBS must be a positive integer" >&2
    exit 1
fi

# The Python scripts' own defaults suit a slow robot. A car covers about 1 m per
# scan, passes the same place metres aside and sees further. These go first, so
# options given on the command line win.
SENSOR="$(canonical_sensor "$DATA_DIR")" || exit 1
echo "Sensor: $SENSOR"
if [[ "$SENSOR" == hdl64 ]]; then
    DETECTOR_ARGS=(--radius=3 --merge-gap=10 --limit-window=10 --keyframe-spacing=0.5 "${DETECTOR_ARGS[@]}")
    COMPARE_ARGS=(--cut-radius=50 --section-time=1 --voxel-size=0.2 --threshold=0.2 "${COMPARE_ARGS[@]}")
fi

selected=()
loop_closing=" $(loop_closure_algo_ids | paste -sd' ' -) "
for category in ROS1 ROS2 NON_ROS; do
    while IFS=$'\t' read -r _repo id output _input; do
        if [[ "$loop_closing" == *" $id "* ]]; then
            selected+=("$id")
            COMPARE_ARGS+=("--algorithm=$id=$output")
        fi
    done < <(algo_rows "$category")
done
if [[ ${#selected[@]} -eq 0 ]]; then
    echo "No selected algorithm supports loop closure. Skipping Step 10."
    exit 0
fi
echo "Loop-closing algorithms selected: ${selected[*]}"

GROUND_TRUTH="$DATA_DIR/tum/ground_truth.tum"
if [[ ! -s "$GROUND_TRUTH" ]]; then
    echo "ERROR: missing or empty ground-truth trajectory: $GROUND_TRUTH; run Step 4 first" >&2
    exit 1
fi
SESSION_DIR="$DATA_DIR/HDMappingGroundTruth/lio_result_0"
if [[ ! -s "$SESSION_DIR/session.mjs" ]]; then
    echo "ERROR: missing ground-truth session: $SESSION_DIR/session.mjs" >&2
    exit 1
fi
TUM_DIR="$(realpath -e -- "$DATA_DIR/tum")"
SESSION_DIR="$(realpath -e -- "$SESSION_DIR")"
OUTPUT_DIR="$(realpath -m -- "${OUTPUT_DIR:-$DATA_DIR/step10_loop_closure}")"
for path in "$TUM_DIR" "$SESSION_DIR" "$OUTPUT_DIR" "$SCRIPT_DIR"; do
    if [[ "$path" == *,* ]]; then
        echo "ERROR: Docker mount paths must not contain commas: $path" >&2
        exit 1
    fi
done
if [[ "$FORCE" == false ]]; then
    for name in "${RESULTS[@]}"; do
        if [[ -e "$OUTPUT_DIR/$name" ]]; then
            echo "ERROR: refusing to overwrite (--no-force): $OUTPUT_DIR/$name" >&2
            exit 1
        fi
    done
fi

echo "Building Docker image '$IMAGE_NAME'..."
docker build --tag "$IMAGE_NAME" "$SCRIPT_DIR"
if [[ "$VIEWS" == true ]]; then
    echo "Building Docker image '$RENDER_IMAGE_NAME' (parallel jobs: $BUILD_JOBS)..."
    docker build \
        --file "$SCRIPT_DIR/Dockerfile.render" \
        --build-arg "BUILD_JOBS=$BUILD_JOBS" \
        --tag "$RENDER_IMAGE_NAME" \
        "$SCRIPT_DIR"
    select_opencl_device "$OPENCL" "$RENDER_IMAGE_NAME"
fi

mkdir -p -- "$OUTPUT_DIR"
# Results are built aside, so a failed run leaves the previous ones untouched.
STAGING_DIR="$(mktemp -d "$OUTPUT_DIR/.step10.XXXXXX")"
trap 'rm -rf -- "$STAGING_DIR"' EXIT

run_container() {
    docker run --rm --init \
        --user "$(id -u):$(id -g)" \
        --mount "type=bind,source=$TUM_DIR,target=/tum,readonly" \
        --mount "type=bind,source=$SESSION_DIR,target=/session,readonly" \
        --mount "type=bind,source=$STAGING_DIR,target=/output" \
        "$@"
}

echo "--- Finding loops in the ground truth"
run_container "$IMAGE_NAME" \
    /usr/bin/python3 /app/inspect_loops.py /tum/ground_truth.tum /output "${DETECTOR_ARGS[@]}"

echo "--- Comparing the loops of each algorithm"
run_container --env PYTHONPATH=/workspace/point_clouds_evaluation "$IMAGE_NAME" \
    /workspace/point_clouds_evaluation/.venv/bin/python /app/compare_loops.py \
    /session/session.mjs /tum /output/ground_truth_loops.csv /output "${COMPARE_ARGS[@]}"

if [[ "$VIEWS" == true ]]; then
    echo "--- Rendering the clouds of each loop"
    docker run --rm --init \
        "${DEVICE_ARGS[@]}" \
        --user "$(id -u):$(id -g)" \
        --mount "type=bind,source=$SCRIPT_DIR/render_loops.sh,target=/render_loops.sh,readonly" \
        --mount "type=bind,source=$STAGING_DIR,target=/output" \
        "$RENDER_IMAGE_NAME" \
        bash /render_loops.sh "${selected[@]}"
fi

for name in "${RESULTS[@]}"; do
    rm -rf -- "${OUTPUT_DIR:?}/$name"
    if [[ -e "$STAGING_DIR/$name" ]]; then
        mv -- "$STAGING_DIR/$name" "$OUTPUT_DIR/$name"
    fi
done
echo "Step 10 results: $OUTPUT_DIR"

# Last, because it waits until the window is closed. Same X access as Step 5.
if [[ -n "${DISPLAY:-}" ]]; then
    xhost +local:docker >/dev/null || echo "WARNING: xhost failed; the plot window may not open" >&2
    run_container --network host --env "DISPLAY=$DISPLAY" \
        --volume /tmp/.X11-unix:/tmp/.X11-unix "$IMAGE_NAME" \
        /usr/bin/python3 /app/inspect_loops.py /tum/ground_truth.tum /output --window "${DETECTOR_ARGS[@]}"
else
    echo "No display: the plot window is not opened."
fi
