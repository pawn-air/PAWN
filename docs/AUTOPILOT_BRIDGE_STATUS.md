# PAWN — GCS Köprüsü & Otonom Kontrol Durum Takibi

**Branch:** `feat/integration`  
**Son Güncelleme:** 18 Aralık 2026

---

## 1. Tamamlananlar & Doğrulananlar

### `pawn_ws/src/pawn_gcs_bridge` (GCS ↔ ROS 2 Köprüsü)
* **Protokol & Dönüşümler (`protocol.py`):**
  * `/ws/video/{id}` 12-byte little-endian başlık (`frame_id`, `unix_ms`) + JPEG ayrıştırıcı.
  * Tello telemetrisini REP-103 FLU `sensor_msgs/Imu` dönüşümü.
  * FLU `geometry_msgs/Twist` → Tello RC stick `[lr, fb, ud, yaw]` eşleme (deadband + `stick_limit` clamp).
* **İstemci & Otomatik ID Çözümleme (`gcs_client.py`):**
  * `PawnGcsHttpClient` (REST) + `/ws` ve `/ws/video/{id}` async akışları.
  * `resolve_drone_id()`: `/api/status` üzerinden Tello kimliğini (`tello1`) otomatik çözümler.
* **ROS 2 Düğümü & Launch (`bridge_node.py`, `launch/gcs_bridge.launch.py`):**
  * Yayınlar: `camera/image_raw` (`sensor_msgs/Image`, `bgr8`), `imu/data_raw` (`sensor_msgs/Imu`), `gcs/battery` (`std_msgs/Float32`), `gcs/state_json` (`std_msgs/String`).
  * Dinler: `autopilot/cmd_vel` (`geometry_msgs/Twist`), `autopilot/command` (`std_msgs/String`).
  * `auto_connect` (varsayılan kapalı: GCS'de Connect'e sadece insan basar; `true` olunca köprü bağlanana kadar dener) ve `PAWN_GCS_URL` + `drone_id` parametreleriyle Doğa'nın `compose.bridge.yaml` / `pawn_bringup` yapısına doğrudan uyumlu.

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

### `feat/integration` Üzerinde Tamamlanan Entegrasyonlar
* **`pawn_gcs` Web UI Sekmeleri (`Vision` / `Autonomy` / `Map`):**
  * `Vision` sekmesi: `/drone_<id>/vision/hud_annotated` canlı görüntü akışı ve algılama/risk özeti.
  * `Autonomy` sekmesi: `Start Explore`, `RTH`, `Manual Override` kontrolleri ve `/drone_<id>/autopilot/state` canlı FSM durumu.
  * `Map` sekmesi: 2B harita, drone pozu, `planned_path` ve tehlike görünümü.
* **ROS → GCS HUD & Durum Geri Bildirimi:**
  * `pawn_gcs_bridge` üzerinden `vision/hud_annotated`, `vision/risk_report`, `autopilot/state` ve `autopilot/planned_path` geri bildirimlerinin REST + `/ws` aracılığıyla `pawn_gcs`'e aktarılması.
* **Vision Active Perception → Autopilot `INSPECTING` Bağlantısı:**
  * `pawn_vision` tarafından yayınlanan `/drone_<id>/vision/active_inspection_goal` ve `/drone_<id>/vision/risk_report` sinyallerinin `pawn_autopilot` `INSPECTING` durum geçişine bağlanması.
* **Ayrık Uçuş Komutları (`takeoff` / `land` / `hover`):**
  * `pawn_autopilot` üzerinden `/drone_<id>/autopilot/command` (`std_msgs/String`) ayrık `takeoff`, `land`, `hover` komut yayını ve `pawn_gcs_bridge` üzerinden `pawn_gcs`'e iletimi.
* **Docker Tek Komutla Entegrasyon:**
  * `./docker/up.sh`, `./docker/up.sh --autopilot` ve `./docker/up.sh --tello --bridge` ile birleşik Docker Compose çalıştırma desteği.

### Doğrulama Sonuçları (16 Aralık 2026)
* **Mac Native Unit Testler:** `pawn_gcs_bridge` **7/7**, `pawn_autopilot` **10/10** geçti.
* **Docker ROS 2 Jazzy (`rosdep` + `colcon build` + `colcon test`):** Her iki paket `ros:jazzy-ros-base-noble` içinde sıfır hatayla derlendi; `colcon test` **17/17** geçti.
* **Canlı Docker E2E Testi (`pawn_gcs --sim` ↔ `pawn_gcs_bridge` ↔ `pawn_autopilot`):**
  * `sim1` otomatik çözümlendi ve bağlandı; `960x720 bgr8` video kareleri, IMU ve batarya (`95.0`) canlı aktı.
  * `start_explore` → `EXPLORING` + `planned_path` (>=2 poz) + sıfır dışı `cmd_vel` doğrulandı.
  * `rth` → `RTH`, `manual_override` → `MANUAL_OVERRIDE` ve `cmd_vel` sıfırlama doğrulandı.

### Doğrulama Sonuçları (18 Aralık 2026 — `feat/integration`)
* **Mac Native Unit Testler (38/38 geçti):** `pawn_vision` **11/11**, `pawn_autopilot` **14/14**, `pawn_gcs_bridge` **8/8**, `pawn_gcs` (`test_ros_feedback.py`) **5/5**.
* **Sözdizimi & Compose Doğrulaması:** 10 Python dosyası (`py_compile`), 4 JS modülü (`node --check`), `docker/up.sh` (`bash -n` + `--help`) ve 5 Docker Compose kombinasyonu (`docker-compose ... config --quiet`) sıfır hatayla geçti.
* **Not:** Canlı `docker compose build/up` ve ROS 2 runtime E2E testi, Docker daemon erişimi olan Linux/macOS ortamında çalıştırılacak.

---

## 2. Kalan İşler (Ertelenenler / Sonraki Faz)

1. **2B → 3B Raycaster Düğümü (Burkay):**
   * `Detection2D` piksellerini 3B SLAM haritası üzerine projekte edip tekilleştirilmiş `/hazards/confirmed_3d` (`Hazard3D`) üretecek raycaster düğümü.
2. **TF2 / `world` Çerçeve Hizalaması:**
   * Tüm alt sistemler arasında `world` → `drone_<id>/odom` → `drone_<id>/base_link` → `drone_<id>/camera_optical_frame` TF2 dönüşümlerinin hizalanması.
3. **IMU / ToF VI-SLAM Metrik Ölçekleme:**
   * Monoküler ORB-SLAM3 çıkışı için IMU/ToF tabanlı VI-SLAM metrik ölçek kalibrasyonu.
4. **Çoklu Drone Harita Birleştirme (Multi-Drone Map Merging):**
   * Birden fazla drone'dan gelen haritaların ortak `world` çerçevesinde birleştirilmesi.
5. **Gerçek DJI Tello Kapalı Alan Uçuş Testi:**
   * Gerçek Tello ile kalkış → otonom keşif & haritalama → tehlike tespiti → otonom RTH → iniş uçuş doğrulaması.

---

## 3. Hızlı Test Komutları

### Mac (ROS 2 olmadan hızlı birim testleri)
```bash
(cd pawn_ws/src/pawn_vision && python3 -m unittest discover -s test -v)
(cd pawn_ws/src/pawn_gcs && python3 -m unittest discover -s tests -p "test_ros_feedback.py" -v)
(cd pawn_ws/src/pawn_gcs_bridge && python3 -m unittest discover -s test -v)
(cd pawn_ws/src/pawn_autopilot && python3 -m unittest discover -s test -v)
```

### Docker Compose (tek komutla çalıştırma)
```bash
# Sadece GCS (gerçek Tello, http://127.0.0.1:8081)
./docker/up.sh

# GCS + Bridge + SLAM + Vision
./docker/up.sh --bridge

# Autopilot dahil
./docker/up.sh --bridge --autopilot
```
