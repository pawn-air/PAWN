# PAWN Docker ve bringup

## CPU demosu (varsayılan simülatör + köprü)

Repo kökünden tek komutla bütünleşik GCS simülatörü, `pawn_gcs_bridge`, SLAM (`pawn_slam`, `ros-core` servisi) ve Vision servislerini başlat:

```bash
./docker/up.sh
```

Aynı mod `--sim` veya `--bridge` ile de açıkça seçilebilir. SLAM, GCS'deki drone'un (ör. `tello1`, `sim1`) kalibrasyonunu `pawn_ws/src/pawn_slam/config/` içinden kendisi seçer. Simülatörün görüntüsü SLAM testi değildir (her karede yeni gürültü var): orada konum yalnızca telemetriden gelir.

Otonom uçuş (`pawn_autopilot`) servisini de dahil etmek için `--autopilot` ekle:

```bash
./docker/up.sh --autopilot
```

GCS arayüzü `http://127.0.0.1:8080` adresinde açılır. Tüm servisler repo içindeki yerel `pawn_ws/src/*` dizinlerinden derlenir. `ros-core` imajı ORB-SLAM3'ü `pawn_ws/src/pawn_slam/scripts/build_orbslam3.sh` ile derler (ilk seferde uzun sürer); paralel derleme işi sayısı `PAWN_BUILD_JOBS` ile ayarlanabilir (varsayılan `2`; her ORB-SLAM3 dosyası ~2 GB RAM ister).

## NVIDIA Vision

Uyumlu NVIDIA sürücüsü ve Docker için NVIDIA Container Toolkit hazırsa komuta `--gpu` ekle. Vision için CUDA 12.6 PyTorch imajı derlenir.

```bash
./docker/up.sh --gpu
```

## Gerçek Tello ile GCS ve canlı ROS akışı

İnternet bağlantısı varken GCS imajını hazırla:

```bash
./docker/up.sh --tello --build-only
```

Tello Wi-Fi ağına bağlandıktan sonra yerel imajı aç:

```bash
./docker/up.sh --tello --offline
```

Canlı GCS, Linux host ağını kullanır ve `http://127.0.0.1:8081` adresinde açılır. Yalnızca `--tello` ile başlatıldığında sadece GCS servisi açılır.

Canlı ROS akışı için `--tello --bridge` seçeneklerini birlikte kullan:

```bash
./docker/up.sh --tello --bridge
```

Seçilen imajları internet varken `--build-only` ile hazırla, sonra aynı seçenekleri `--offline` ile çalıştır. Canlı modda köprü, GCS'ye host ağından `http://127.0.0.1:8081` üzerinden erişir. ROS servisleri varsayılan olarak domain 42 kullanır.

## Köprü ve autopilot ortam değişkenleri

Varsayılan olarak repo içindeki `pawn_gcs_bridge` (`gcs_bridge.launch.py`) ve `pawn_autopilot` (`autopilot.launch.py`) kullanılır. Farklı bir paket veya kaynak dizini kullanmak için şu değişkenler ayarlanabilir:

- Köprü için `PAWN_BRIDGE_SOURCE`, `PAWN_BRIDGE_PACKAGE` ve `PAWN_BRIDGE_LAUNCH` (GCS adresi container içinde `PAWN_GCS_URL` olarak bulunur; `ros-core` içindeki SLAM da GCS'yi bu adresten dinler).
- Autopilot için `PAWN_AUTOPILOT_SOURCE` ve `PAWN_AUTOPILOT_LAUNCH`.
- Köprü ve autopilot launch dosyaları `drone_id` argümanını kabul edip robot node'larını ilgili namespace altında başlatır.

Paketlerin tamamının kurulu olduğu bir ROS workspace'te master launch şöyle çalışır:

```bash
ros2 launch pawn_bringup bringup.launch.py \
  bridge_package:="${PAWN_BRIDGE_PACKAGE:-pawn_gcs_bridge}" \
  bridge_launch:="${PAWN_BRIDGE_LAUNCH:-gcs_bridge.launch.py}" \
  autopilot_launch:="${PAWN_AUTOPILOT_LAUNCH:-autopilot.launch.py}"
```

Compose her ROS container'ında aynı launch dosyasını ilgili `role` ile çağırır. Gerçek Tello görüntüsünün ROS'a ve ROS çıktılarının GCS ekranına aktarımı, ekip köprüsü ve GCS arayüzüyle uçtan uca doğrulanmalıdır.
