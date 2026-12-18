# PAWN — Yerel ROS 2 Jazzy Entegrasyon & Çalıştırma Kılavuzu

Bu doküman `feat/integration` branch'i üzerinde birleştirilmiş tüm alt sistemlerin yerel ROS 2 Jazzy ortamında nasıl derleneceğini ve çalıştırılacağını özetler.

---

## 1. Birleştirilen Paketler (`pawn_ws/src/`)

| Paket | Kaynak Branch | Rolü |
| :--- | :--- | :--- |
| `pawn_interfaces` | `feat/integration` | Ortak ROS 2 mesaj tanımları (`Detection2D.msg`, `Hazard3D.msg`) |
| `pawn_gcs` | `main` | FastAPI + WebSocket tabanlı Yer Kontrol İstasyonu ve Tello Simülatörü |
| `pawn_gcs_bridge` | `pawn-autopilot` | `pawn_gcs` ⇄ ROS 2 köprüsü (`camera/image_raw`, `imu/data_raw`, `gcs/battery`, `autopilot/cmd_vel`) |
| `pawn_orbslam3` | `slam-orb` | Monoküler ORB-SLAM3 (`orb_slam_node`) ve 3B haritalama (`octomap_mapper_node`) |
| `pawn_slam` | `slam-orb` + `burkay-slam` | Ortak kamera/poz matematiği (`pawn_slam.common`) ve EuRoC/video oynatıcılar |
| `pawn_vision` | `pawn-vision` | YOLOv11 tabanlı SAR algılama düğümü (`vision/hud_annotated`, `vision/detections_2d`) |
| `pawn_autopilot` | `pawn-autopilot` | Frontier keşif, 3B A* ve RTH (geliştirme aşamasında; varsayılan olarak kapalı/opsiyonel) |
| `pawn_bringup` | `docker-compose` | Tüm ROS 2 yığınını başlatan ana launch paketi (`bringup.launch.py`) |

---

## 2. Hızlı Başlatma (Simülatör veya Gerçek Tello ile)

İki ayrı terminal açın:

### Terminal 1 — Yer Kontrol İstasyonu (`pawn_gcs`)
Simülatör modunda başlatmak için:
```bash
cd /home/sebnem/Projects/PAWN/pawn_ws/src/pawn_gcs
./start.sh --sim 1
```
*(Gerçek DJI Tello Wi-Fi ağına bağlıyken `--sim 1` olmadan `./start.sh` çalıştırın. Tarayıcıda `http://127.0.0.1:8080` açılır.)*

### Terminal 2 — Birleşik ROS 2 Yığını (`Bridge + ORB-SLAM3 + OctoMap + Vision`)
```bash
cd /home/sebnem/Projects/PAWN
./pawn_ws/run_local.sh
```

> **Notlar:**
> * `pawn_autopilot` varsayılan olarak **kapalıdır** (`enable_autopilot:=false`). Autopilot düğümünü de dahil etmek istediğinizde:
>   ```bash
>   ./pawn_ws/run_local.sh enable_autopilot:=true
>   ```
> * Yalnızca belirli alt sistemleri kapatıp açmak için `enable_vision:=false`, `enable_slam:=false`, `enable_mapping:=false` veya farklı kamera kalibrasyonu için `settings_path:=/yol/kamera.yaml` parametrelerini verebilirsiniz.

---

## 3. Canlı Veri Akışını Kontrol Etme

Üçüncü bir terminalde aktif düğümleri ve topic'leri izlemek için:
```bash
source /opt/ros/jazzy/setup.bash
source /home/sebnem/Projects/PAWN/pawn_ws/install/setup.bash

ros2 node list
ros2 topic list -t
ros2 topic hz /drone_1/camera/image_raw
ros2 topic hz /drone_1/vision/hud_annotated
ros2 topic echo /drone_1/slam/pose --once
```

---

## 4. Yeniden Derleme Gerektiğinde

```bash
cd /home/sebnem/Projects/PAWN/pawn_ws
source /opt/ros/jazzy/setup.bash
export PATH="/home/sebnem/Projects/PAWN/.venv/bin:$PATH"

ORB_SLAM3_DIR=$HOME/ORB_SLAM3 colcon build \
  --cmake-args -DORB_SLAM3_DIR=$HOME/ORB_SLAM3
colcon build --symlink-install --packages-select pawn_gcs_bridge pawn_vision
```
