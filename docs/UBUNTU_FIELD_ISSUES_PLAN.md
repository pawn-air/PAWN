# PAWN — Ubuntu Fiziksel DJI Tello Saha Testi Sorunları & Görev Bölümü Planı

**Tarih:** 19 Aralık 2026  
**Ortam:** Ubuntu Linux (tamamen Docker üzerinden `--tello --bridge --offline`, arayüz `http://127.0.0.1:8081`)  
**Branch:** `feat/integration`

> **Not:** macOS tarafında çalıştırma durduruldu; tüm geliştirme ve doğrulama Ubuntu üzerinde yürütülecektir. SLAM stabilize olmadan otonom uçuş testi güvenli olmadığı için iş planı **Faz 1 (Autopilot Öncesi — 5 İş Maddesi, 5 Sorumlu)** ve **Faz 2 (SLAM Sonrası — Autopilot & Uçuş)** olarak ikiye ayrılmıştır.

---

## 1. Test Özeti

### Çalışanlar (Korunacak)
* **GCS Web Arayüzü (`http://127.0.0.1:8081`):** Açılıyor, container'lar `healthy`.
* **DJI Tello Wi-Fi Bağlantısı:** Canlı video ve telemetri akışı çalışıyor.
* **Telemetry Sekmesi / Grafikler:** Veriler düzenli geliyor; bu akışa dokunulmayacak.

### Tespit Edilen Problemler
1. **SLAM çıktıları GCS'e gitmiyor (veya üretilmiyor)** → `Map` sekmesinde poz / harita yok.
2. **`Vision` sekmesi ekrana sığmıyor** → yalnızca üst şeridi görünüyor, tam görüntü izlenemiyor.
3. **`Vision` tanıma işi aşırı yavaş** → düşük FPS ve yüksek gecikme.
4. **`Autopilot` `RTH` → `LOST_LOCALIZATION`** veriyor; SLAM pozu gelmediği için `Start Explore` güvenli biçimde test edilemedi.

---

## 2. Faz 1: Autopilot Öncesi 5 İş Maddesi & Görev Bölümü

Her ekip üyesine **1 bağımsız ve net teslimatlı madde** atanmıştır; `İş 1` tamamlandığında `İş 2–5` paralel ilerleyebilir.

---

### İş 1 (P0 — Altyapı): Ubuntu Docker `--tello --bridge` Ağ/DDS Birliği & `orb_slam_node` Tracking Durumu
* **Sorumlu:** **Doğa Ertürk**
* **Bağımlılık:** Yok (ilk açılacak engelleyici adım)
* **Kök Neden:** [compose.tello-bridge.yaml](../compose.tello-bridge.yaml) içinde yalnızca `gcs` ve `bridge` `network_mode: host` kullanıyor; `ros-core`, `vision` ve `autopilot` ayrı bir Docker bridge ağında kaldığından ROS 2 DDS discovery kopuyor. Ayrıca [orb_slam_node.cpp](../pawn_ws/src/pawn_orbslam3/src/orb_slam_node.cpp) tracking durumunu (`WAITING` / `INITIALIZING` / `TRACKING_OK` / `LOST`) topic olarak yayınlamıyor.
* **Yapılacaklar:**
  1. `compose.tello-bridge.yaml` içinde tüm ROS servislerini (`ros-core`, `vision`, `autopilot`) ortak `network_mode: host` ve `ROS_DOMAIN_ID=42` ağına almak.
  2. `orb_slam_node.cpp` içine `/drone_<id>/slam/tracking_state` (`std_msgs/msg/String`: `WAITING`, `INITIALIZING`, `TRACKING_OK`, `LOST`) yayını eklemek.
  3. Ubuntu teşhis komutlarıyla node ve görüntü akışını doğrulamak:
     ```bash
     docker ps
     docker exec pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 node list
     docker exec pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 topic hz /drone_1/camera/image_raw
     docker exec pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 topic echo /drone_1/slam/tracking_state --once
     ```
* **Kabul Kriteri:** Tüm ROS container'ları birbirini `ros2 node list` altında görüyor, `/drone_1/camera/image_raw` `ros-core` + `vision` içine düzenli akıyor ve `/drone_1/slam/tracking_state` yayınlanıyor.

---

### İş 2 (P0 — SLAM): Gerçek DJI Tello Kamera Kalibrasyonu & Monoküler ORB-SLAM3 Başlatma Testi
* **Sorumlu:** **Burkay Tunçtürk**
* **Bağımlılık:** İş 1 (ağ/DDS doğrulaması)
* **Kök Neden:** [tello_960x720.yaml](../pawn_ws/src/pawn_bringup/config/tello_960x720.yaml) sentetik simülatör intrinsics (`fx = fy = 690`, distorsiyon `0.0`) kullanıyor; gerçek DJI Tello kamerası farklı odak uzaklığına (`fx ≈ 920` civarı) ve lens distorsiyonuna sahip. Monoküler ORB-SLAM3 hareketsizken başlamadığı için dokulu ortamda yatay paralaks gerekir.
* **Yapılacaklar:**
  1. Gerçek DJI Tello kamerası için checkerboard kalibrasyonuyla `pawn_ws/src/pawn_bringup/config/tello_real_960x720.yaml` hazırlamak.
  2. `--tello --bridge` modunda varsayılan kalibrasyon olarak `tello_real_960x720.yaml` dosyasını bağlamak.
  3. Pervanesiz elde yumuşak yatay paralaks hareketiyle ORB-SLAM3'ün `TRACKING_OK` durumuna geçtiğini ve `/drone_1/slam/pose` + `/drone_1/slam/map_points` yayınladığını doğrulamak.
* **Kabul Kriteri:** Gerçek Tello kamerasıyla `tracking_state = TRACKING_OK` alınıyor; `/drone_1/slam/pose` ve `/drone_1/slam/map_points` kararlı akıyor.

---

### İş 3 (P0 — Haritalama): OctoMap Gerçek Tello Akışı, Ölçek & Frontier Stabilizasyonu
* **Sorumlu:** **Şebnem Keleş**
* **Bağımlılık:** İş 2 (canlı Tello SLAM pozu ve nokta bulutu)
* **Kök Neden:** Gerçek Tello'dan gelen monoküler poz ve seyrek nokta bulutu altında [octomap_mapper_node.cpp](../pawn_ws/src/pawn_orbslam3/src/octomap_mapper_node.cpp) filtre/ölçek eşikleri henüz doğrulanmadığı için `map/scaled_pose`, `/global_map/pointcloud` ve `/autopilot/frontiers` kararsız veya boş kalabilir.
* **Yapılacaklar:**
  1. Gerçek Tello ORB-SLAM3 çıktılarıyla `octomap_mapper_node` üzerinden `/drone_1/map/scaled_pose`, `/global_map/pointcloud` ve `/autopilot/frontiers` yayınlarını canlı ölçmek.
  2. Gerekirse filtre ve ölçek eşiklerini (`min_range`, `outlier_radius`, `min_neighbors`, `target_median_depth`, `resolution`) gerçek iç mekân Tello görüntüsüne göre ayarlamak.
  3. Harita sıfırlama (`/drone_1/map/reset`) ve tracking reset sonrası ölçek/Octree toparlanmasını doğrulamak.
* **Kabul Kriteri:** Gerçekçi metrik ölçekle `/drone_1/map/scaled_pose`, `/global_map/pointcloud` ve `/autopilot/frontiers` kesintisiz ve gürültüsü azaltılmış şekilde üretiliyor.

---

### İş 4 (P1 — Performans): `pawn_vision` Hızlandırma & Gecikme Giderme
* **Sorumlu:** **Nijat Mukhtarov**
* **Bağımlılık:** İş 1 (paralel ilerleyebilir)
* **Kök Neden:** CPU PyTorch üzerinde 960×720 çözünürlükte 6 YOLO11 modeli çalışıyor; [sar_video_pipeline.py](../pawn_ws/src/pawn_vision/pawn_vision/sar_video_pipeline.py) + `TemporalTracker` (`min_hits = 2..3`, 4 modül multiplex) tespit onayına 8–12 kare gecikme ekliyor; [vision_node.py](../pawn_ws/src/pawn_vision/pawn_vision/vision_node.py) çıkarımı ROS callback içinde senkron çalıştırdığı için bayat kareler kuyrukta birikiyor.
* **Yapılacaklar:**
  1. Ubuntu'da NVIDIA GPU ve Container Toolkit varsa `./docker/up.sh --tello --bridge --gpu` ile CUDA 12.6 imajını doğrulamak.
  2. `vision_node.py` içinde **son-kare (latest-frame) worker thread** yapısına geçip çıkarım sürerken gelen ara (bayat) kareleri atlamak.
  3. Yapılandırılabilir çıkarım çözünürlüğü (`infer_width`, ör. `640`) ve modül aç/kapa parametreleri eklemek (saha testinde yalnızca gereken modüller çalıştırılabilsin).
  4. Ubuntu üzerindeki ortalama çıkarım FPS ve uçtan uca gecikme ölçümünü kaydetmek.
* **Kabul Kriteri:** Canlı videoda HUD akışı kuyruk biriktirmeden güncel kareyi takip ediyor; FPS ve gecikme değerleri ölçülüp raporlanıyor.

---

### İş 5 (P1 — GCS & Bridge): `Vision` Ekran Sığma / Raw↔HUD & `Map` Canlı SLAM Akışı
* **Sorumlu:** **Lütfü Heysem Kızıloğlu**
* **Bağımlılık:** İş 1 (`tracking_state` topic sözleşmesiyle paralel geliştirilebilir)
* **Kök Neden:**
  * [index.html](../pawn_ws/src/pawn_gcs/pawn_gcs/web/index.html) içindeki üst `.video-wrap` (`max-height: 58vh`) merkez alanı daraltıyor; [app.css](../pawn_ws/src/pawn_gcs/pawn_gcs/web/css/app.css) `.vision-stage` (`display: grid` + `overflow: hidden`) ve `.vision-hud-img` (`width: 100%; height: 100%`) 960×720 HUD karesini kırpıyor.
  * [bridge_node.py](../pawn_ws/src/pawn_gcs_bridge/pawn_gcs_bridge/bridge_node.py) yalnızca `map/scaled_pose` dinliyor; `slam/tracking_state`, `slam/pose` fallback'i, seyreltilmiş 2B harita noktaları (`/global_map/pointcloud`) ve drone izi (`trail`) GCS'e aktarılmıyor; HUD JPEG boyutu/kalitesi optimize değil.
* **Yapılacaklar:**
  1. `app.css` / [vision.js](../pawn_ws/src/pawn_gcs/pawn_gcs/web/js/tabs/vision.js) düzenini `position: relative` / `position: absolute; inset: 0; max-width: 100%; max-height: 100%; object-fit: contain` yapısına çekip kırpılmayı kaldırmak.
  2. `Vision` sekmesine tek tık büyütme / tam ekran düğmesi ve/veya ana video alanında **Raw ↔ Vision HUD** geçiş düğmesi eklemek.
  3. `bridge_node.py` üzerinden `slam/tracking_state`, `slam/pose` fallback'i, seyreltilmiş 2B harita noktaları, drone izi (`trail`) ve optimize edilmiş HUD JPEG akışını GCS'e taşımak.
  4. [map.js](../pawn_ws/src/pawn_gcs/pawn_gcs/web/js/tabs/map.js) üzerinde SLAM durum rozeti, seyreltilmiş 2B harita noktaları ve uçuş izi çizimini eklemek.
* **Kabul Kriteri:** `Vision` sekmesinde 960×720 HUD karesinin tamamı (üst ve alt risk bantları dahil) kırpılmadan görünüyor; `Map` sekmesinde `SLAM` durumu, poz oku, iz ve harita noktaları canlı çiziliyor.

---

## 3. Faz 2: SLAM Doğrulandıktan Sonra — Autopilot & Güvenli Uçuş Testi

### İş 6 (P2 — Güvenlik & Otonomi): `Autopilot` Pre-Flight Kilidi, Gerçek Servis Yanıtı & Kademeli Saha Testi
* **Sorumlu:** **Lütfü Heysem Kızıloğlu** *(+ tüm ekibin saha desteği)*
* **Bağımlılık:** **Faz 1 (İş 1–5) tamamen doğrulandıktan sonra**
* **Kök Neden:** SLAM pozu yokken `Autonomy` sekmesindeki `Start Explore` ve `RTH` butonları aktif durumda ve fire-and-forget yeşil `"requested"` toast basıyor; arka plandaki `std_srvs/Trigger` servis yanıtı (`success=false, message="no valid pose yet"` / `LOST_LOCALIZATION`) kullanıcıya gösterilmiyor.
* **Yapılacaklar:**
  1. `bridge_node.py` → GCS `/ws` üzerinden `Trigger` servis yanıtlarını (`success`, `message`) `Autonomy` sekmesine ve toast bildirimlerine aktarmak.
  2. [autonomy.js](../pawn_ws/src/pawn_gcs/pawn_gcs/web/js/tabs/autonomy.js) içine **Pre-Flight Readiness** göstergesi eklemek: `SLAM OK`, `Pose Fresh`, `Frontiers`, `Battery`.
  3. SLAM/poz hazır değilken `Start Explore` ve `RTH` butonlarını kilitlemek (**`Manual Override` her zaman açık kalır**).
  4. Kademeli saha testi:
     1. Pervanesiz / elde gezdirme dry-run (`SLAM OK` + `planned_path` + `cmd_vel` yön doğrulaması).
     2. Düşük `stick_limit` (`20–25`) ile kısa kapalı alan uçuş testi.
* **Kabul Kriteri:** SLAM hazır değilken `Start Explore` / `RTH` başlatılamıyor ve gerçek servis mesajı arayüzde görünüyor; elde gezdirme dry-run geçilmeden otonom uçuşa çıkılmıyor.

---

## 4. Özet Görev Tablosu & Onay

| Faz | İş | Öncelik | Sorumlu | Bağımlılık | Etkilenen Ana Dosyalar |
| :-: | :--- | :-: | :--- | :--- | :--- |
| **Faz 1** | **1.** Docker Ağ/DDS Birliği & `tracking_state` | **P0** | Doğa Ertürk | Yok | `compose.tello-bridge.yaml`, `orb_slam_node.cpp` |
| **Faz 1** | **2.** Gerçek Tello Kalibrasyonu & ORB-SLAM3 Testi | **P0** | Burkay Tunçtürk | İş 1 | `tello_real_960x720.yaml`, `compose.tello-bridge.yaml` |
| **Faz 1** | **3.** OctoMap Gerçek Tello Akışı & Ölçek/Frontier | **P0** | Şebnem Keleş | İş 2 | `octomap_mapper_node.cpp` |
| **Faz 1** | **4.** `pawn_vision` Hızlandırma & Son-Kare Worker | **P1** | Nijat Mukhtarov | İş 1 | `vision_node.py`, `sar_video_pipeline.py` |
| **Faz 1** | **5.** GCS `Vision` Sığma/Raw↔HUD & `Map` SLAM Akışı | **P1** | Lütfü Heysem Kızıloğlu | İş 1 | `app.css`, `vision.js`, `map.js`, `bridge_node.py` |
| **Faz 2** | **6.** `Autopilot` Pre-Flight Kilidi & Saha Testi | **P2** | Lütfü Heysem Kızıloğlu (+ Ekip) | Faz 1 (1–5) | `bridge_node.py`, `server.py`, `autonomy.js` |

*(Telemetri sekmesi / grafikleri çalışır durumda olduğu için kapsam dışındadır.)*

**Görev bölümü ve sıralama onaylandıktan sonra Faz 1'in 1. maddesinden (ve paralelinde 4–5. maddelerden) başlanacaktır.**
