# PAWN — GCS Köprüsü & Otonom Kontrol Durum Takibi

**Branch:** `pawn-autopilot`  
**Son Güncelleme:** 16 Aralık 2026

---

## 1. Tamamlananlar & Doğrulananlar

### `pawn_ws/src/pawn_gcs_bridge` (GCS ↔ ROS 2 Köprüsü)
* **Protokol & Dönüşümler (`protocol.py`):**
  * `/ws/video/{id}` 12-byte little-endian başlık (`frame_id`, `unix_ms`) + JPEG ayrıştırıcı.
  * Tello telemetrisini REP-103 FLU `sensor_msgs/Imu` dönüşümü.
  * FLU `geometry_msgs/Twist` → Tello RC stick `[lr, fb, ud, yaw]` eşleme (deadband + `stick_limit` clamp).
* **İstemci & Otomatik ID Çözümleme (`gcs_client.py`):**
  * `PawnGcsHttpClient` (REST) + `/ws` ve `/ws/video/{id}` async akışları.
  * `resolve_drone_id()`: `/api/status` üzerinden simülatör (`sim1`) ve gerçek Tello (`tello1`) kimliklerini otomatik çözümler.
* **ROS 2 Düğümü & Launch (`bridge_node.py`, `launch/gcs_bridge.launch.py`):**
  * Yayınlar: `camera/image_raw` (`sensor_msgs/Image`, `bgr8`), `imu/data_raw` (`sensor_msgs/Imu`), `gcs/battery` (`std_msgs/Float32`), `gcs/state_json` (`std_msgs/String`).
  * Dinler: `autopilot/cmd_vel` (`geometry_msgs/Twist`), `autopilot/command` (`std_msgs/String`).
  * Başlangıçta `auto_connect` retry döngüsü ve `PAWN_GCS_URL` + `drone_id` parametreleriyle Doğa'nın `compose.bridge.yaml` / `pawn_bringup` yapısına doğrudan uyumlu.

### `pawn_ws/src/pawn_autopilot` (Otonom Keşif + Engel/Tehlike Kaçınma + RTH)
* **Veri Modelleri (`models.py`):** REP-103 FLU tipleri (`Vec3`, `Pose3D`, `Frontier`, `HazardZone`, `ControlCommand`, `AutopilotMode`).
* **Frontier Seçimi (`frontier_planner.py`):** Mesafe, yönelim açısı, irtifa sınırı, küme büyüklüğü, tehlike bölgesi dışlama ve ziyaret edilmiş/erişilemeyen frontier takibi (`FR-033`, `FR-036`).
* **3B Yol Planlama (`path_planner.py`):** Robot yarıçapı şişirmeli (inflation) 26-bağlantılı 3B voxel A*, tehlike tampon bölgeleri ve line-of-sight yol yumuşatma (`FR-034`, `FR-035`, `FR-036`).
* **Görev & Güvenlik Kontrolcüsü (`controller.py`):**
  * Kapalı döngü keşif ve en yakın engel vektörüne göre reaktif itme.
  * Düşük batarya (`<= %20`), görev tamamlanması veya manuel tetikleme ile **Return-to-Home (RTH)** (A* + güvenli breadcrumb koridoru fallback, `FR-038`).
  * Lokalizasyon kaybında/gecikmesinde otomatik hover (`FR-040`) ve operatör manuel devralma (`FR-041`).
* **ROS 2 Düğümü & Launch (`autopilot_node.py`, `launch/autopilot.launch.py`):**
  * `octomap_mapper_node` topic'leriyle (`map/scaled_pose`, `/autopilot/frontiers`, `map/closest_obstacle`, `map/collision_warning`, `/global_map/pointcloud`) ve `gcs/battery` ile entegre.
  * `/hazards/confirmed_3d` (`pawn_interfaces/Hazard3D`) `try/except ImportError` ile opsiyonel; `pawn_interfaces` kurulduğunda otomatik aktifleşir.
  * Servisler: `autopilot/start_explore`, `autopilot/rth`, `autopilot/manual_override` (`std_srvs/Trigger`).
  * `autopilot/planned_path` canlı drone konumundan başlayacak şekilde polyline yayınlar (`RViz2`/GCS uyumlu).

### Doğrulama Sonuçları (16 Aralık 2026)
* **Mac Native Unit Testler:** `pawn_gcs_bridge` **7/7**, `pawn_autopilot` **10/10** geçti.
* **Docker ROS 2 Jazzy (`rosdep` + `colcon build` + `colcon test`):** Her iki paket `ros:jazzy-ros-base-noble` içinde sıfır hatayla derlendi; `colcon test` **17/17** geçti.
* **Canlı Docker E2E Testi (`pawn_gcs --sim` ↔ `pawn_gcs_bridge` ↔ `pawn_autopilot`):**
  * `sim1` otomatik çözümlendi ve bağlandı; `960x720 bgr8` video kareleri, IMU ve batarya (`95.0`) canlı aktı.
  * `start_explore` → `EXPLORING` + `planned_path` (>=2 poz) + sıfır dışı `cmd_vel` doğrulandı.
  * `rth` → `RTH`, `manual_override` → `MANUAL_OVERRIDE` ve `cmd_vel` sıfırlama doğrulandı.

---

## 2. Kalan İşler (Nijat & Lütfü Heysem)

1. **`pawn_gcs` Web UI Sekmeleri & Köprü Genişletmesi:**
   * `Autonomy` sekmesi: `Start Explore`, `RTH`, `Manual Override` butonları ve `/drone_<id>/autopilot/state` canlı göstergesi.
   * `Vision` sekmesi: `/drone_<id>/vision/hud_annotated` akışının arayüzde gösterilmesi.
   * `Map` sekmesi: poz / planned_path / hazard özeti görünümü.
2. **`pawn_vision` Entegrasyonu:**
   * `pawn-vision` branch'inin `main`'e merge edilmesi.
   * `TemporalTrustTracker` `active_perception` sinyalinin `pawn_autopilot`'a bağlanması.
3. **`pawn_interfaces` Geldiğinde (Şebnem):**
   * `Detection2D` ve `/hazards/confirmed_3d` (`Hazard3D`) canlı entegrasyon testi (`pawn_autopilot` içinde `try/except` bloğu hazır).
4. **Tam Stack Docker Entegrasyonu (Doğa + Burkay + Vision):**
   * `docker-compose` (`./docker/up.sh --bridge --autopilot`) üzerinde `gcs` + `bridge` + `ros-core` (`pawn_orbslam3` + `octomap_mapper_node`) + `vision` + `autopilot` birlikte uçtan uca test.
5. **Gerçek DJI Tello Saha/Kapalı Alan Testi:**
   * Tek Tello ile kalkış → otonom keşif & haritalama → insan/çatlak/işaret tespiti → otonom RTH → iniş.
6. **Mimari Doküman Güncellemesi:**
   * `ARCHITECTURE_AND_RULES.md`'nin PySide6/PyVista yerine fiili Web `pawn_gcs` + `pawn_gcs_bridge` mimarisine göre güncellenmesi.

---

## 3. Hızlı Test Komutları

### Mac (ROS 2 olmadan hızlı birim testleri)
```bash
(cd pawn_ws/src/pawn_gcs_bridge && python3 -m unittest discover -s test -v)
(cd pawn_ws/src/pawn_autopilot && python3 -m unittest discover -s test -v)
```

### Docker Compose (tam stack hazır olduğunda — `docker-compose` branch'indeki `docker/up.sh` ile)
```bash
PAWN_BRIDGE_SOURCE=./pawn_ws/src/pawn_gcs_bridge \
PAWN_BRIDGE_PACKAGE=pawn_gcs_bridge \
PAWN_BRIDGE_LAUNCH=gcs_bridge.launch.py \
PAWN_AUTOPILOT_SOURCE=./pawn_ws/src/pawn_autopilot \
PAWN_AUTOPILOT_LAUNCH=autopilot.launch.py \
./docker/up.sh --bridge --autopilot /path/to/camera.yaml
```
