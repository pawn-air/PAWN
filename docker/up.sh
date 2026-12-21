#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

compose_files=(-f compose.yaml)
camera_mode=bridge
explicit_camera_mode=false
tello=false
build_only=false
offline=false

while (( $# )); do
    case "$1" in
        -h|--help)
            cat <<'HELP'
Usage: docker/up.sh [--sim|--bridge] [--gpu] [--autopilot]
       docker/up.sh --tello [--bridge [--gpu] [--autopilot]]

Start GCS simulator, Bridge, SLAM (pawn_slam), and Vision (default).
--sim, --bridge use the GCS bridge as the camera source (default). SLAM takes
the calibration of the GCS drone from pawn_ws/src/pawn_slam/config.
--autopilot also starts pawn_autopilot.
--gpu runs Vision on NVIDIA. Requires the NVIDIA Container Toolkit.
--tello starts live GCS at localhost:8081. Add --bridge for live ROS processing.
--build-only builds the selected images without starting containers.
--offline starts from local images without a build or pull.
HELP
            exit 0
            ;;
        --sim|--bridge) camera_mode=bridge; explicit_camera_mode=true ;;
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

if (( $# )); then
    printf 'Unexpected argument: %s. See %s --help.\n' "$1" "$0" >&2
    exit 2
fi

if "$build_only" && "$offline"; then
    printf '%s\n' 'Use either --build-only or --offline.' >&2
    exit 2
fi

services=()
if "$tello"; then
    if "$explicit_camera_mode" && [[ "$camera_mode" == bridge ]]; then
        export PAWN_ROS_DOMAIN_ID="${PAWN_ROS_DOMAIN_ID:-42}"
    else
        if (( ${#compose_files[@]} > 2 )) || "$explicit_camera_mode"; then
            printf '%s\n' 'Use --tello --bridge for live ROS services.' >&2
            exit 2
        fi
        camera_mode=tello_gcs
        services=(gcs)
    fi
    compose_files+=(-f compose.tello.yaml)
fi

if [[ "$camera_mode" == bridge ]]; then
    compose_files+=(-f compose.bridge.yaml)
    if "$tello"; then
        compose_files+=(-f compose.tello-bridge.yaml)
    fi
fi

cd -- "$repo_root"
if "$build_only"; then
    exec docker compose "${compose_files[@]}" build "${services[@]}"
fi
if "$offline"; then
    exec docker compose "${compose_files[@]}" up --no-build --pull never --wait --wait-timeout 180 "${services[@]}"
fi
exec docker compose "${compose_files[@]}" up --build --wait --wait-timeout 180 "${services[@]}"
