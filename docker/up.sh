#!/usr/bin/env bash
set -euo pipefail

compose_files=(-f compose.yaml)
camera_mode=euroc
tello=false
build_only=false
offline=false

while (( $# )); do
    case "$1" in
        -h|--help)
            cat <<'HELP'
Usage: docker/up.sh [--gpu] [--autopilot] [EUROC_DIRECTORY]
       docker/up.sh --bridge [--gpu] [--autopilot] [CAMERA_YAML]
       docker/up.sh --tello [--bridge [--gpu] [--autopilot] [CAMERA_YAML]]

Start GCS, SLAM/OctoMap, and Vision with an EuRoC sequence.
--bridge uses the GCS bridge as the camera source. Set PAWN_BRIDGE_SOURCE,
PAWN_BRIDGE_PACKAGE, and PAWN_BRIDGE_LAUNCH, and provide a calibration YAML.
--autopilot also starts pawn_autopilot. Set PAWN_AUTOPILOT_SOURCE and
PAWN_AUTOPILOT_LAUNCH.
--gpu runs Vision on NVIDIA. Requires the NVIDIA Container Toolkit.
--tello starts live GCS at localhost:8081. Add --bridge for live ROS processing.
--build-only builds the selected images without starting containers.
--offline starts from local images without a build or pull.
HELP
            exit 0
            ;;
        --bridge) camera_mode=bridge ;;
        --autopilot) compose_files+=(-f compose.autopilot.yaml) ;;
        --gpu) compose_files+=(-f compose.nvidia.yaml) ;;
        --tello) tello=true ;;
        --build-only) build_only=true ;;
        --offline) offline=true ;;
        --) shift; break ;;
        -*) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
        *) break ;;
    esac
    shift
done

if (( $# > 1 )); then
    printf 'Expected one EuRoC directory or calibration YAML. See %s --help.\n' "$0" >&2
    exit 2
fi

if "$build_only" && "$offline"; then
    printf '%s\n' 'Use either --build-only or --offline.' >&2
    exit 2
fi

services=()
if "$tello"; then
    if [[ "$camera_mode" == bridge ]]; then
        export PAWN_ROS_DOMAIN_ID="${PAWN_ROS_DOMAIN_ID:-42}"
    else
        if (( $# || ${#compose_files[@]} > 2 )); then
            printf '%s\n' 'Use --tello --bridge for live ROS services and camera calibration.' >&2
            exit 2
        fi
        services=(gcs)
    fi
    compose_files+=(-f compose.tello.yaml)
fi

if [[ "$camera_mode" == bridge ]]; then
    camera_settings=${1:-${PAWN_CAMERA_SETTINGS:-}}
    if [[ -n "$camera_settings" ]]; then
        if [[ ! -f "$camera_settings" || ! -r "$camera_settings" ]]; then
            printf 'Cannot read camera calibration YAML: %s\n' "$camera_settings" >&2
            exit 2
        fi
        PAWN_CAMERA_SETTINGS=$(realpath -- "$camera_settings")
        export PAWN_CAMERA_SETTINGS
    fi
    compose_files+=(-f compose.bridge.yaml)
    if "$tello"; then
        compose_files+=(-f compose.tello-bridge.yaml)
    fi
elif ! "$tello"; then
    euroc_dir=${1:-${PAWN_EUROC_DIR:-}}
    if [[ -n "$euroc_dir" ]]; then
        if [[ ! -r "$euroc_dir/mav0/cam0/data.csv" || ! -d "$euroc_dir/mav0/cam0/data" ]]; then
            printf 'EuRoC camera data not found under %s.\n' "$euroc_dir" >&2
            exit 2
        fi
        PAWN_EUROC_DIR=$(cd -- "$euroc_dir" && pwd -P)
        export PAWN_EUROC_DIR
    fi
    compose_files+=(-f compose.euroc.yaml)
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if "$build_only"; then
    exec docker compose "${compose_files[@]}" build "${services[@]}"
fi
if "$offline"; then
    exec docker compose "${compose_files[@]}" up --no-build --pull never --wait --wait-timeout 180 "${services[@]}"
fi
exec docker compose "${compose_files[@]}" up --build --wait --wait-timeout 180 "${services[@]}"
