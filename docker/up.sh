#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

compose_files=(-f compose.yaml -f compose.tello.yaml)
bridge=false
autopilot=false
build_only=false
offline=false

while (( $# )); do
    case "$1" in
        -h|--help)
            cat <<'HELP'
Usage: docker/up.sh [--bridge [--gpu] [--autopilot]]

Starts the GCS for a real Tello at localhost:8081 (Linux host network).
--bridge also starts the Bridge, SLAM (pawn_slam) and Vision. SLAM takes
the calibration of the GCS drone from pawn_ws/src/pawn_slam/config.
--autopilot also starts pawn_autopilot (with --bridge).
--gpu runs Vision on NVIDIA (with --bridge). Requires the NVIDIA Container Toolkit.
--tello is accepted and changes nothing (the real Tello is always used).
--build-only builds the selected images without starting containers.
--offline starts from local images without a build or pull.
HELP
            exit 0
            ;;
        --bridge) bridge=true ;;
        --autopilot) autopilot=true ;;
        --gpu) compose_files+=(-f compose.nvidia.yaml) ;;
        --tello) ;;
        --build-only) build_only=true ;;
        --offline) offline=true ;;
        --) shift; break ;;
        -*) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
        *) break ;;
    esac
    shift
done

if (( $# )); then
    printf 'Unexpected argument: %s. See %s --help.\n' "$1" "$0" >&2
    exit 2
fi

if "$build_only" && "$offline"; then
    printf '%s\n' 'Use either --build-only or --offline.' >&2
    exit 2
fi

services=()
if "$bridge"; then
    export PAWN_ROS_DOMAIN_ID="${PAWN_ROS_DOMAIN_ID:-42}"
    compose_files+=(-f compose.bridge.yaml -f compose.tello-bridge.yaml)
    if "$autopilot"; then
        compose_files+=(--profile autopilot)
    fi
else
    if (( ${#compose_files[@]} > 4 )) || "$autopilot"; then
        printf '%s\n' 'Use --bridge for the ROS services (--gpu, --autopilot).' >&2
        exit 2
    fi
    services=(gcs)
fi

cd -- "$repo_root"
if "$build_only"; then
    exec docker compose "${compose_files[@]}" build "${services[@]}"
fi
if "$offline"; then
    exec docker compose "${compose_files[@]}" up --no-build --pull never --wait --wait-timeout 180 "${services[@]}"
fi
exec docker compose "${compose_files[@]}" up --build --wait --wait-timeout 180 "${services[@]}"
