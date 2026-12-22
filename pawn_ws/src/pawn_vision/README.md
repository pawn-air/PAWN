# PAWN Vision (`pawn_vision`) — V2 Robust Perception Engine

This ROS 2 package provides the complete multi-modal Search & Rescue (SAR) Perception, Hazard Detection, Temporal Trust Tracking, and Real-Time Risk Assessment engine for the **PAWN** multi-drone autonomous exploration system.

---

## 1. Subsystem Architecture (V2)

The package integrates **6 specialized lightweight YOLOv11 deep learning models**, a **Temporal Trust Score & Anti-Flicker Tracking Engine (`temporal_tracker.py`)**, and a deterministic **INSARAG/AFAD Risk Assessment & Triage Engine** operating under a 30–40 FPS **Frame Multiplexing Scheduler**:

| Module | Task | Model Architecture | Metric / Benchmark |
| :--- | :--- | :--- | :--- |
| **Module 1** | Human & Pet Detection + 17-Keypoint Pose + Lying-Person Detector | `yolo11s.pt` + `yolo11s-pose.pt` (COCO, falls back to `yolo11n*`) + optional `person_fallen_yolo11s.pt` (indoor person / lying person, mAP50 0.896, lying class 0.960) | Distinguishes Fallen Victims (Critical P1) vs. Standing Normal (P2). V2 adds Frame-Edge Awareness (`KADRAJ_KIRPILMASI_BELIRSIZ`) & cross-model skeleton validation. V3.2: the lying-person detector corrects pose-rule statuses (lying victims correctly flagged on 700 person-val images: 30% -> 68%; boxes cut by the top frame edge are excluded because close-ups of seated people were misread as lying), and a partially visible person whose lower body is hidden by furniture, or whom the detector sees as an upright person, is reported as `KISMI_GORUNUM_ENGEL_ARKASI` (orbit to confirm) instead of a critical under-debris alarm (false under-debris on upright people: 46 -> 8 of 684). |
| **Module 2** | Flame & Smoke Detection | `fire_smoke_yolo.pt` (V3 indoor YOLOv11s, mAP50 0.906) | V2 dual verification: Flame core + Canny edge roughness + Farnebäck dense optical flow & plume texture analysis. |
| **Module 3** | ISO 7010 & GHS Hazard Signs | `hazard_signs_yolo11n.pt` (content YOLOv11s, v4) | **mAP50: 98.7%** on the v4 synthetic indoor val set and **92.5%** on 78 real photos (v3: 82.9%) (6 classes, 19 ISO/GHS templates) with two-stage pictogram/stroke density verification. |
| **Module 4** | Structural Cracks & Heavy Damage (v4) | `crack_seg_yolo.pt` + `heavy_structural_yolo11n.pt` (both YOLOv11s; heavy damage is V5) | Crack mask mAP50 65.9%. Heavy damage V5 (dacl10k merged masks + CODEBRIM, 768 px): mAP50 51.7% on the harder V5 val set (V3 scored 43.9% on the same set); exposed rebar mAP50 45.3% (V3: 20.9%). V2 adds fissure darkness drop (`ddrop`) and centerline tortuosity (`cdev`) verification to reject carpet borders, thresholds, and seams. |
| **Module 5** | Multi-Modal Risk Engine & Triage | Deterministic MCDM / Expert System | **0.012 ms latency**. Computes 4D risk vector, compound synergies, and INSARAG P1–P5 codes. |
| **Tracking** | Temporal Trust Score & Active Perception | Spatial IoU + Center Distance Tracker | Accumulates trust score ($T_t$), suppresses single-frame false positives, smooths bounding boxes via EMA, and triggers inspection maneuvers for truncated targets. |

---

## 2. Topic & ROS 2 Contract (`ARCHITECTURE_AND_RULES.md`)

* **Subscribed Topics:**
  * `/drone_<id>/camera/image_raw` (`sensor_msgs/msg/Image`) — Synced raw video stream from drone receiver.
* **Published Topics:**
  * `/drone_<id>/vision/hud_annotated` (`sensor_msgs/msg/Image`) — Composite viewport with bounding boxes, segmentation masks, and live Risk HUD for PySide6 GCS. Preserves input `header.stamp`.
  * `/drone_<id>/vision/detections_2d` (`pawn_interfaces/msg/Detection2D`) — 2D bounding boxes and `raycast_uv` pins for the SLAM raycasting engine to spawn 3D hazard pins.

---

## 3. Quick Start: Setting Up Model Weights

Model weights are managed via the official weights script. Run from the package directory:

```bash
cd pawn_ws/src/pawn_vision/weights
bash download_weights.sh
```

* **Local Machine:** If trained weights exist locally in `Desktop/Machine Learning/models`, they are linked/copied with zero download time.
* **Remote Machines:** Downloads official verified models and validates their SHA-256 checksums automatically.
* **Force Update:** Use `bash download_weights.sh --force` to refresh models to the latest release.

---

## 4. Standalone Testing (Without ROS 2)

You can test the vision engine standalone using your webcam, video files, or test images:

### Live Webcam Stream (FaceTime / USB Camera):
```bash
python3 -m pawn_vision.sar_video_pipeline --source 0 --display
```

### Video File Processing (Saves Annotated Output):
```bash
python3 -m pawn_vision.sar_video_pipeline --source test_video.mp4 --output outputs/annotated_output.mp4
```

### Single Photo Full Analysis:
```bash
python3 -m pawn_vision.sar_master_pipeline test_image.jpg
```

---

## 5. ROS 2 Launch, Performance Tuning & Ubuntu GPU Mode

Inside your ROS 2 workspace:

```bash
cd pawn_ws
colcon build --packages-select pawn_vision
source install/setup.bash

# Launch vision node for Drone 1 (default infer_width=640, all 4 modules enabled):
ros2 launch pawn_vision pawn_vision.launch.py drone_id:=1

# Launch with reduced inference width and selected modules for CPU field laptops:
ros2 launch pawn_vision pawn_vision.launch.py \
  drone_id:=1 \
  infer_width:=480 \
  enable_structural:=false \
  enable_hazard_signs:=false
```

### Live Runtime Parameter Updates (`ros2 param set`)
`vision_node` runs a single-slot **Latest-Frame Worker Thread** (dropping stale intermediate frames while an inference pass is in flight) and supports live parameter changes without restarting:

```bash
ros2 param set /drone_1/pawn_vision_node infer_width 480
ros2 param set /drone_1/pawn_vision_node enable_structural false
ros2 param set /drone_1/pawn_vision_node enabled_modules "human_animal,fire_smoke"
```

### Ubuntu Docker CUDA 12.6 (`--gpu`) & Throughput Benchmark
On Ubuntu machines with an NVIDIA GPU and NVIDIA Container Toolkit:

```bash
# Start Tello + Bridge stack with CUDA 12.6 PyTorch + FP16 vision container:
./docker/up.sh --tello --bridge --gpu

# Run built-in 960x720 FPS & latency benchmark inside the container (or locally):
python3 -m pawn_vision.sar_video_pipeline --benchmark --max_frames 80 --infer_width 640 --modules all
```
