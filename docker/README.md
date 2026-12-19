# PAWN Docker ve bringup

## CPU demosu (varsayılan simülatör + köprü)

Repo kökünden tek komutla bütünleşik GCS simülatörü, `pawn_gcs_bridge`, SLAM/OctoMap (`ros-core`) ve Vision servislerini başlat:

```bash
./docker/up.sh
```

Aynı mod `--sim` veya `--bridge` ile de açıkça seçilebilir. Varsayılan kamera kalibrasyonu olarak `pawn_ws/src/pawn_bringup/config/tello_960x720.yaml` kullanılır; istenirse farklı bir kalibrasyon YAML dosyası argüman olarak verilebilir.

Otonom uçuş (`pawn_autopilot`) servisini de dahil etmek için `--autopilot` ekle:

```bash
./docker/up.sh --autopilot
```

GCS arayüzü `http://127.0.0.1:8080` adresinde açılır. Tüm servisler repo içindeki yerel `pawn_ws/src/*` ve `orbslam3_patch` dizinlerinden derlenir; paralel derleme işi sayısı `PAWN_BUILD_JOBS` ile ayarlanabilir (varsayılan `2`).

## EuRoC kaydı ile çalıştırma

EuRoC kayıt diziniyle başlatmak için `--euroc` kullan (veya içinde `mav0/cam0/data.csv` bulunan bir EuRoC dizini ver):

```bash
./docker/up.sh --euroc /path/to/MH01
```

SLAM ve Vision, bu modda `/drone_1/camera/image_raw` üzerinden EuRoC görüntüsü alır. Poz, OctoMap ve Vision HUD çıktıları ROS topic'lerindedir.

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

Seçilen imajları internet varken `--build-only` ile hazırla, sonra aynı seçenekleri `--offline` ile çalıştır. Canlı modda köprü, GCS'ye `http://127.0.0.1:8081` üzerinden erişir. Köprü, ROS Core, Vision ve `--autopilot` ile eklenen Autopilot, Fast DDS için Linux host ağını ve paylaşımlı belleğini kullanır. Ortak ROS domain değeri varsayılan olarak `42` olup `PAWN_ROS_DOMAIN_ID` ile değiştirilebilir.

Canlı ROS servisleri [fastdds-tello.xml](fastdds-tello.xml) profilini Compose üzerinden yükler. Profil, yaklaşık 2 MiB boyutundaki 960×720 BGR karelerinin aktarımı için katılımcı başına 16 MiB paylaşımlı bellek ayırır. Mevcut imajlarla bu profili devreye almak için `./docker/up.sh --tello --bridge --offline` çalıştır.

Canlı modda her servisin gördüğü ROS düğümlerini ve SLAM durumunu kontrol et:

```bash
for service in bridge ros-core vision; do
    docker exec "pawn-tello-${service}-1" pawn-ros-entrypoint ros2 node list --no-daemon --spin-time 2
done
docker exec pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 topic echo /drone_1/slam/tracking_state --once
```

Görüntü beklerken `WAITING`, harita kurulurken `INITIALIZING`, takip sırasında `TRACKING_OK`, takip kaybında `LOST` yayınlanır. GCS'de video açıldığında aşağıdaki komutları ayrı terminallerde çalıştır. Her ikisinde de düzenli kare akışını gördükten sonra `Ctrl+C` ile ölçümü durdur.

```bash
docker exec -it pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 topic hz /drone_1/camera/image_raw
docker exec -it pawn-tello-vision-1 pawn-ros-entrypoint ros2 topic hz /drone_1/camera/image_raw
```

## Köprü ve autopilot ortam değişkenleri

Varsayılan olarak repo içindeki `pawn_gcs_bridge` (`gcs_bridge.launch.py`) ve `pawn_autopilot` (`autopilot.launch.py`) kullanılır. Farklı bir paket veya kaynak dizini kullanmak için şu değişkenler ayarlanabilir:

- Köprü için `PAWN_BRIDGE_SOURCE`, `PAWN_BRIDGE_PACKAGE`, `PAWN_BRIDGE_LAUNCH` ve `PAWN_CAMERA_SETTINGS` (GCS adresi container içinde `PAWN_GCS_URL` olarak bulunur).
- Autopilot için `PAWN_AUTOPILOT_SOURCE` ve `PAWN_AUTOPILOT_LAUNCH`.
- Köprü ve autopilot launch dosyaları `drone_id` argümanını kabul edip robot node'larını ilgili namespace altında başlatır.

Paketlerin tamamının kurulu olduğu bir ROS workspace'te master launch şöyle çalışır:

```bash
ros2 launch pawn_bringup bringup.launch.py \
  settings_path:=/path/to/camera.yaml \
  bridge_package:="${PAWN_BRIDGE_PACKAGE:-pawn_gcs_bridge}" \
  bridge_launch:="${PAWN_BRIDGE_LAUNCH:-gcs_bridge.launch.py}" \
  autopilot_launch:="${PAWN_AUTOPILOT_LAUNCH:-autopilot.launch.py}"
```

Compose her ROS container'ında aynı launch dosyasını ilgili `role` ile çağırır. Gerçek Tello görüntüsünün ROS'a ve ROS çıktılarının GCS ekranına aktarımı, ekip köprüsü ve GCS arayüzüyle uçtan uca doğrulanmalıdır.
