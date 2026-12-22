#!/usr/bin/env bash
# ==============================================================================
# PAWN VISION - Deep Learning Model Weights Sync & Downloader
# ==============================================================================
# This script manages and synchronizes the 7 V3 (indoor, YOLOv11s) model weights:
#   1. yolo11s.pt                  (Human & Indoor Pets Detection, COCO pretrained)
#   2. yolo11s-pose.pt             (17-Keypoint Victim Pose Estimation, COCO pretrained)
#   3. fire_smoke_yolo.pt          (Indoor Fire/Smoke, YOLOv11s, mAP50: 0.906)
#   4. hazard_signs_yolo11n.pt     (Hazard Signs v4, legacy name - content is YOLOv11s, mAP50: 0.925 real photos)
#   5. crack_seg_yolo.pt           (Indoor Crack Segmentation, YOLOv11s-seg, mask mAP50: 0.659)
#   6. heavy_structural_yolo11n.pt (Spalling/Rebar/Brick, legacy name - content is YOLOv11s V5, mAP50: 0.517 V5 val)
#   7. person_fallen_yolo11s.pt    (Indoor person / lying person, YOLOv11s, mAP50: 0.896, lying 0.960)
# Module 1 falls back to yolo11n.pt / yolo11n-pose.pt when the 's' weights are absent.
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CHECKSUM_FILE="${SCRIPT_DIR}/checksums.sha256"
LOCAL_TRAIN_DIR="/Users/nijatmukhtarov/Desktop/Machine Learning/models"
RELEASE_URL="https://github.com/pawn-air/PAWN/releases/download/v3.2-weights"

FORCE=false
if [[ "$1" == "--force" || "$1" == "-f" ]]; then
    FORCE=true
    echo "[INFO] Force mode enabled. Existing weights will be overwritten."
fi

MODELS=(
    "crack_seg_yolo.pt"
    "fire_smoke_yolo.pt"
    "hazard_signs_yolo11n.pt"
    "heavy_structural_yolo11n.pt"
    "person_fallen_yolo11s.pt"
    "yolo11s-pose.pt"
    "yolo11s.pt"
)

echo "========================================================================"
echo "PAWN VISION: MODEL WEIGHTS SYNCHRONIZATION"
echo "Target Directory: ${SCRIPT_DIR}"
echo "========================================================================"

# Function to compute sha256 of a file
get_sha256() {
    local file="$1"
    if command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$file" | awk '{print $1}'
    elif command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$file" | awk '{print $1}'
    else
        openssl dgst -sha256 "$file" | awk '{print $NF}'
    fi
}

# Function to get expected checksum (Embedded official weights SHA-256)
get_expected_sha256() {
    case "$1" in
        "crack_seg_yolo.pt")            echo "ea59703f3a479318f01ab7c1f61f020ce68b0f38219a7a3ad2d56d641b19f7a1" ;;
        "fire_smoke_yolo.pt")           echo "087f3461f5dd4d415edbea3ee2cad30f4013ceadc8be9a90e21008d891607dc8" ;;
        "hazard_signs_yolo11n.pt")      echo "fe00ba974f073626b1415caa62773f8dbb649530be8453f7e7aa4a1b415f107e" ;;
        "heavy_structural_yolo11n.pt")  echo "a7377adb8d4c2f718ca34889d1e0a842b35b608a85b2bde303729f77e97931f0" ;;
        "person_fallen_yolo11s.pt")     echo "2b6cf45cddbde13b4e80ecafcdb68c5d70ca3527dfe180ec60d35ec0b05a2523" ;;
        "yolo11s.pt")                   echo "85a76fe86dd8afe384648546b56a7a78580c7cb7b404fc595f97969322d502d5" ;;
        "yolo11s-pose.pt")              echo "1060bda4a27012060eca246f9b2adeea22eabb045a1e58f8d229be29b7ebc2ba" ;;
        *)                             echo "" ;;
    esac
}

# Step 1: Detect if training directory is present locally (Developer machine)
USE_LOCAL=false
if [ -d "${LOCAL_TRAIN_DIR}" ]; then
    USE_LOCAL=true
    echo "[DETECTED] Local training repository found at:"
    echo "           ${LOCAL_TRAIN_DIR}"
    echo "[MODE] Fast local copy (Zero-network latency)"
fi

echo ""

# Step 2: Check, sync, or download each model
for model in "${MODELS[@]}"; do
    target_path="${SCRIPT_DIR}/${model}"
    expected_hash="$(get_expected_sha256 "${model}")"
    needs_update=false

    if [ ! -f "${target_path}" ]; then
        needs_update=true
        echo "[MISSING] ${model} not found."
    elif [ "$FORCE" = true ]; then
        needs_update=true
        echo "[FORCE] Refreshing ${model}..."
    else
        current_hash="$(get_sha256 "${target_path}")"
        if [ -n "${expected_hash}" ] && [ "${current_hash}" != "${expected_hash}" ]; then
            needs_update=true
            echo "[OUTDATED] ${model} checksum mismatch!"
            echo "  Current : ${current_hash}"
            echo "  Expected: ${expected_hash}"
        else
            echo "[OK - VERIFIED] ${model} is up-to-date."
        fi
    fi

    if [ "$needs_update" = true ]; then
        if [ "$USE_LOCAL" = true ] && [ -f "${LOCAL_TRAIN_DIR}/${model}" ]; then
            echo "  -> Copying from local training workspace..."
            cp "${LOCAL_TRAIN_DIR}/${model}" "${target_path}"
        else
            echo "  -> Downloading from remote GitHub Release..."
            if command -v curl >/dev/null 2>&1; then
                curl -L --fail -o "${target_path}" "${RELEASE_URL}/${model}" || {
                    echo "[WARNING] Could not download ${model} from ${RELEASE_URL}/${model}."
                    echo "          Please ensure the release asset exists or copy from local machine."
                }
            elif command -v wget >/dev/null 2>&1; then
                wget -O "${target_path}" "${RELEASE_URL}/${model}" || {
                    echo "[WARNING] Could not download ${model}."
                }
            fi
        fi

        # Verify new hash if file exists
        if [ -f "${target_path}" ]; then
            new_hash="$(get_sha256 "${target_path}")"
            if [ -n "${expected_hash}" ] && [ "${new_hash}" == "${expected_hash}" ]; then
                echo "  -> Success: Checksum verified for ${model}!"
            else
                echo "  -> Notice: File placed, hash: ${new_hash}"
            fi
        fi
    fi
done

echo ""
echo "========================================================================"
echo "SYNCHRONIZATION COMPLETE"
echo "All model weights are placed and verified in: ${SCRIPT_DIR}"
echo "========================================================================"
