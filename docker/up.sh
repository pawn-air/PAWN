#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

resolve_path() {
    if command -v realpath >/dev/null 2>&1 && realpath -- "$1" 2>/dev/null; then
        return 0
    fi
    (
        cd -- "$(dirname -- "$1")"
        printf '%s/%s\n' "$(pwd -P)" "$(basename -- "$1")"
    )
}

compose_files=(-f compose.yaml)
camera_mode=bridge
explicit_camera_mode=false
tello=false
autopilot=false
build_only=false
offline=false

while (( $# )); do
    case "$1" in
        -h|--help)
            cat <<'HELP'
Usage: docker/up.sh [--sim|--bridge] [--gpu] [--autopilot] [CAMERA_YAML]
       docker/up.sh --euroc [--gpu] [--autopilot] [EUROC_DIRECTORY]
       docker/up.sh --tello [--bridge [--gpu] [--autopilot] [CAMERA_YAML]]

Start GCS simulator, Bridge, SLAM/OctoMap, and Vision (default).
--sim, --bridge uses the GCS bridge as the camera source (default) with
pawn_ws/src/pawn_bringup/config/tello_960x720.yaml unless CAMERA_YAML is given.
--euroc uses an EuRoC sequence directory (auto-detected if EUROC_DIRECTORY has
mav0/cam0/data.csv).
--autopilot also starts pawn_autopilot.
--gpu runs Vision on NVIDIA. Requires the NVIDIA Container Toolkit.
--tello starts live GCS at localhost:8081. Add --bridge for live ROS processing.
--build-only builds the selected images without starting containers.
--offline starts from local images without a build or pull.
HELP
            exit 0
            ;;
        --sim|--bridge) camera_mode=bridge; explicit_camera_mode=true ;;
        --euroc) camera_mode=euroc; explicit_camera_mode=true ;;
        --autopilot) autopilot=true ;;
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

if ! "$tello" && ! "$explicit_camera_mode" && (( $# == 1 )) && [[ -d "$1" && -r "$1/mav0/cam0/data.csv" ]]; then
    camera_mode=euroc
fi

services=()
if "$tello"; then
    if ! "$explicit_camera_mode" || [[ "$camera_mode" != bridge ]]; then
        if (( $# || ${#compose_files[@]} > 2 )) || "$explicit_camera_mode" || "$autopilot"; then
            printf '%s\n' 'Use --tello --bridge for live ROS services and camera calibration.' >&2
            exit 2
        fi
        camera_mode=tello_gcs
        services=(gcs)
    fi
    compose_files+=(-f compose.tello.yaml)
fi

if "$autopilot"; then
    if "$tello"; then
        compose_files+=(--profile autopilot)
    else
        compose_files+=(-f compose.autopilot.yaml)
    fi
fi

if [[ "$camera_mode" == bridge ]]; then
    default_camera_settings="$repo_root/pawn_ws/src/pawn_bringup/config/tello_960x720.yaml"
    camera_settings=${1:-${PAWN_CAMERA_SETTINGS:-$default_camera_settings}}
    if [[ ! -f "$camera_settings" || ! -r "$camera_settings" ]]; then
        printf 'Cannot read camera calibration YAML: %s\n' "$camera_settings" >&2
        exit 2
    fi
    PAWN_CAMERA_SETTINGS=$(resolve_path "$camera_settings")
    export PAWN_CAMERA_SETTINGS
    compose_files+=(-f compose.bridge.yaml)
    if "$tello"; then
        compose_files+=(-f compose.tello-bridge.yaml)
    fi
elif [[ "$camera_mode" == euroc ]]; then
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

cd -- "$repo_root"
if "$build_only"; then
    exec docker compose "${compose_files[@]}" build "${services[@]}"
fi
if "$offline"; then
    exec docker compose "${compose_files[@]}" up --no-build --pull never --wait --wait-timeout 180 "${services[@]}"
fi
exec docker compose "${compose_files[@]}" up --build --wait --wait-timeout 180 "${services[@]}"
