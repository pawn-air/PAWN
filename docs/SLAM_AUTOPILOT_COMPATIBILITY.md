# `pawn_slam` ↔ Otomasyon Uyumsuzluk Raporu

Bu rapor, `feat/field-integration` (`339176b`) branch'inin `main` (`ad34281`) üzerine merge edilmesinin (`a8cbdaf`) ardından, mevcut **`pawn_slam`** mimarisi ile otomasyon katmanı (**`pawn_autopilot`**, **`pawn_gcs_bridge`**, **`pawn_gcs`** Autonomy/Map arayüzü ve **`pawn_bringup`**) arasındaki arayüz ve davranış uyumsuzluklarını özetler. Bu rapor yalnızca durum tespiti içerir; kod değişikliği yapılmamıştır.

---

## Özet Tablo

| # | Konu | Önem | Etkilenen bileşenler |
|---|------|------|----------------------|
| 1 | `/autopilot/frontiers` üreticisi yok | Kritik | `pawn_slam`, `pawn_autopilot`, `pawn_gcs_bridge`, `pawn_gcs` |
| 2 | `map/closest_obstacle` ve `map/collision_warning` üreticisi yok | Güvenlik | `pawn_slam`, `pawn_autopilot` |
| 3 | `slam/tracking_state` ↔ `slam/status` uyumsuzluğu + dead-reckoning güvenlik açığı | Kritik | `pawn_slam`, `pawn_gcs_bridge`, `pawn_gcs`, `pawn_autopilot`, `pawn_bringup` |
| 4 | `home_pose` yerde kilitleniyor vs `min_altitude_m = 0.35 m` | Yüksek (RTH) | `pawn_slam`, `pawn_autopilot` |
| 5 | Seyrek nokta bulutu + `TRANSIENT_LOCAL` QoS farkı (`/global_map/pointcloud`) | Orta–Yüksek | `pawn_slam`, `pawn_autopilot`, `pawn_gcs_bridge` |
| 6 | `/hazards/confirmed_3d` raycasting üreticisi yok | Orta | `pawn_slam`, `pawn_vision`, `pawn_autopilot`, `pawn_gcs_bridge` |
| 7 | Çoklu drone frame uyumsuzluğu + standalone `pose_topic` varsayılanı | Orta | `pawn_slam`, `pawn_autopilot` |

---

## Bulgular

### 1. Frontier üreticisi yok (`/autopilot/frontiers`) — Otonom keşif çalışmaz (KRİTİK)
- `pawn_autopilot` (`pawn_ws/src/pawn_autopilot/pawn_autopilot/autopilot_node.py:124`, `pawn_ws/src/pawn_autopilot/pawn_autopilot/controller.py:345-351`) otonom keşif için `/autopilot/frontiers` (`visualization_msgs/MarkerArray`) bekliyor.
- `max_no_frontier_cycles = 5` (10 Hz kontrol döngüsünde ~0.5 sn) içinde frontier gelmezse otopilot otomatik `RTH` moduna geçiyor; `home_pose` yakınsa doğrudan `LANDED_HOME` oluyor.
- Eskiden bu topic'i silinen `pawn_orbslam3/octomap_mapper_node` üretiyordu. `pawn_slam` yalnızca seyrek nokta bulutları (`slam/map_points`, `slam/landmarks`, `/global_map/pointcloud`) yayınlıyor; OctoMap, free-space raycasting ve frontier çıkarımı bulunmuyor.
- Aynı sebeple `pawn_gcs_bridge` ve GCS Autonomy sekmesinde `Frontiers: 0` kalıyor.

### 2. Reaktif çarpışma önleme topic'leri yok (`map/closest_obstacle`, `map/collision_warning`) — Güvenlik eksiği
- `pawn_autopilot` (`pawn_ws/src/pawn_autopilot/pawn_autopilot/autopilot_node.py:125-126`, `pawn_ws/src/pawn_autopilot/pawn_autopilot/controller.py:318`, `436-447`) `/{ns}/map/closest_obstacle` (`geometry_msgs/Vector3Stamped`) ve `/{ns}/map/collision_warning` (`std_msgs/Bool`) topic'lerine abone.
- `pawn_slam` bu topic'leri yayınlamıyor; reaktif engel itme (repulsion) ve `INSPECTING` durumundaki çarpışma iptali tamamen devre dışı kalıyor.

### 3. SLAM takip durumu topic/format uyumsuzluğu + dead-reckoning güvenlik açığı (KRİTİK)
- `pawn_slam` (`pawn_ws/src/pawn_slam/pawn_slam/nodes/slam_node.py:79`, `247-249`) `/{ns}/slam/status` topic'inden JSON (`state`: `"initializing"` | `"ok"` | `"lost"`, `source`: `"slam"` | `"telemetry"` | `"none"`, `scale`, ...) yayınlıyor; `/{ns}/slam/tracking_state` yayınlamıyor.
- `pawn_gcs_bridge` (`pawn_ws/src/pawn_gcs_bridge/pawn_gcs_bridge/bridge_node.py:290-292`) ise düz metin enum (`WAITING` / `INITIALIZING` / `TRACKING_OK` / `LOST`) bekleyen `/{ns}/slam/tracking_state` topic'ine abone.
- Üstelik `pawn_slam` (`pawn_ws/src/pawn_slam/pawn_slam/fusion/metric.py:137-143`, `pawn_ws/src/pawn_slam/pawn_slam/nodes/slam_node.py:217-220`), ORB-SLAM3 `initializing` veya `lost` durumundayken (ya da ölçek henüz belirsizken) bile telemetri dead-reckoning ile `/{ns}/slam/pose` yayınlamaya devam ediyor (`source: "telemetry"`).
- `pawn_ws/src/pawn_bringup/launch/bringup.launch.py:58-59` `map/scaled_pose -> slam/pose` remap'i yaptığı için:
  - `pawn_gcs_bridge` bu pozu `"scaled"` kaynaklı geçerli poz sanıyor; `slam_state` boş olduğundan GCS `pawn_ws/src/pawn_gcs/pawn_gcs/web/js/tabs/autonomy.js:171` fallback'i (`!slamState && poseFresh && p.source === 'scaled'`) tetikleniyor ve **SLAM henüz `ok`/ölçekli değilken (sadece telemetri dead-reckoning varken) bile Start Explore ve RTH butonlarının kilidini açıyor.**
  - `pawn_autopilot` da `slam/status` okumadığı için SLAM `lost` olsa bile `slam/pose` akmaya devam ettiğinden `LOST_LOCALIZATION` (FR-040) durumuna hiç girmiyor.
  - `pawn_gcs_bridge`, `bringup.launch.py` remap'i olmadan tek başına başlatılırsa `slam/pose` `"raw_slam"` olarak işaretleniyor ve `slam_state` boş olduğundan GCS Autonomy butonları **sürekli kilitli** kalıyor.

### 4. `home_pose` yerde kilitleniyor vs `VoxelPathPlanner.min_altitude_m` (`0.35 m`) — RTH A* hatası
- `pawn_slam` drone yerdeyken (`z ≈ 0.0–0.1 m`, `source="telemetry"`) ilk kareden itibaren `slam/pose` yayınlıyor. `pawn_ws/src/pawn_autopilot/pawn_autopilot/controller.py:169-171` ilk gelen pozu `home_pose` olarak kaydediyor.
- `VoxelPathPlanner` (`pawn_ws/src/pawn_autopilot/pawn_autopilot/path_planner.py:28`, `78`, `130`) `min_altitude_m = 0.35 m` altındaki tüm noktaları engelli (blocked) saydığı için RTH sırasında `plan(current, home)` her zaman `None` dönüyor.
- Bunun sonucunda RTH, yeni engel ve tehlikeleri yok sayan kör breadcrumb geri takibine düşüyor; `0.5 m`'den az uçulmuşsa breadcrumb da yetmeyip drone havada asılı kalıyor. Ayrıca `home_pose`, SLAM ölçeği/haritası oturmadan telemetriyle kaydedilmiş oluyor.

### 5. Seyrek nokta bulutu + `TRANSIENT_LOCAL` QoS farkı (`/global_map/pointcloud`)
- `pawn_ws/src/pawn_slam/pawn_slam/nodes/global_map_node.py:51-52`, `/global_map/pointcloud` topic'ini `TRANSIENT_LOCAL` QoS ile ve yalnızca harita değiştikçe (1 Hz) yayınlıyor.
- `pawn_ws/src/pawn_autopilot/pawn_autopilot/autopilot_node.py:127` ve `pawn_ws/src/pawn_gcs_bridge/pawn_gcs_bridge/bridge_node.py:293` varsayılan `VOLATILE` QoS ile abone; DDS bağlantısı kurulsa da geç katılan düğümler harita yeniden değişene kadar son latched bulutu alamıyor.
- Daha önemlisi, `/global_map/pointcloud` yalnızca seyrek ORB-SLAM3 özellik noktalarından (landmarks) oluşuyor; dokusuz duvar veya kapı yüzeylerinde nokta oluşmadığı için `VoxelPathPlanner` boş duvarların içinden rota çizebilir.

### 6. 3D tehlike raycasting üreticisi yok (`/hazards/confirmed_3d`)
- `pawn_autopilot` (`pawn_ws/src/pawn_autopilot/pawn_autopilot/autopilot_node.py:134`) ve `pawn_gcs_bridge` (`pawn_ws/src/pawn_gcs_bridge/pawn_gcs_bridge/bridge_node.py:306`) `/hazards/confirmed_3d` (`pawn_interfaces/Hazard3D`) topic'ini bekliyor.
- `pawn_vision` yalnızca 2D tespit (`detections_2d`) yayınlıyor; `pawn_slam` bunları 3D haritaya raycast etmiyor, dolayısıyla 3D tehlike kaçınma (FR-036) çalışmıyor.

### 7. Çoklu drone frame uyumsuzluğu + standalone `pose_topic` varsayılanı
- Çoklu drone modunda (`drone_id:=1,2`) `pawn_slam` pozu `drone_<n>/world` frame'inde, `/global_map/pointcloud`'ı ise `world` frame'inde yayınlıyor (`pawn_ws/src/pawn_slam/launch/live_slam.launch.py:38`, `pawn_ws/src/pawn_slam/pawn_slam/nodes/global_map_node.py:95`). `pawn_autopilot` TF2 dönüşümü yapmadığı için çoklu drone'da poz ile harita farklı frame'lerde kalıyor (tek drone'da ikisi de `world`).
- `pawn_ws/src/pawn_autopilot/launch/autopilot.launch.py:36` ve `pawn_ws/src/pawn_autopilot/pawn_autopilot/autopilot_node.py:99` varsayılan olarak `pose_topic:="map/scaled_pose"` bekliyor; `bringup.launch.py` bunu `slam/pose` olarak override ediyor ama `autopilot.launch.py` tek başına çalıştırılırsa hiç poz alamaz.

---

## Uyumlu Olanlar
- Tek drone modunda koordinat sistemi (REP-103 FLU, metre, `base_link`, CCW yaw).
- `PointCloud2` `x, y, z` float32 binary alan yerleşimi.
- `pawn_ws/src/pawn_bringup/launch/bringup.launch.py` üzerinden `slam/pose` bağlantısı.

---

## Ek Not
- `origin/pawn-vision` branch'inde `feat/field-integration` merge'üne henüz girmemiş 3 yeni commit bulunuyor: `3fee70d`, `ce8e083`, `a7a9355`.
