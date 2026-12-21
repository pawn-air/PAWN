# PAWN Docker ve bringup

## Gerçek Tello ile GCS ve ROS yığını

Docker her zaman gerçek Tello ile çalışır. GCS Linux host ağını kullanır, çünkü Tello telemetriyi (UDP 8890) ve görüntüyü (UDP 11111) doğrudan bilgisayara yollar; arayüz `http://127.0.0.1:8081` adresinde açılır.

```bash
./docker/up.sh                        # sadece GCS
./docker/up.sh --bridge               # GCS + pawn_gcs_bridge + SLAM (pawn_slam, ros-core) + Vision
./docker/up.sh --bridge --autopilot   # pawn_autopilot da
./docker/up.sh --bridge --gpu         # Vision NVIDIA üzerinde (NVIDIA Container Toolkit gerekir, CUDA 12.6 PyTorch imajı)
```

Tello Wi-Fi'ında internet olmadığından imajları önce internet varken `--build-only` ile hazırla, sonra Tello'ya bağlanıp aynı seçenekleri `--offline` ile çalıştır:

```bash
./docker/up.sh --bridge --build-only
./docker/up.sh --bridge --offline
```

SLAM, GCS'deki drone'un (ör. `tello1`) kalibrasyonunu `pawn_ws/src/pawn_slam/config/` içinden kendisi seçer. Köprü ve SLAM GCS'ye `http://127.0.0.1:8081` üzerinden erişir. Köprü, ROS Core, Vision ve `--autopilot` ile eklenen Autopilot, Fast DDS için Linux host ağını ve paylaşımlı belleğini kullanır. Ortak ROS domain değeri varsayılan olarak `42` olup `PAWN_ROS_DOMAIN_ID` ile değiştirilebilir. Tüm servisler repo içindeki yerel `pawn_ws/src/*` dizinlerinden derlenir. `ros-core` imajı ORB-SLAM3'ü `pawn_ws/src/pawn_slam/scripts/build_orbslam3.sh` ile derler (ilk seferde uzun sürer); paralel derleme işi sayısı `PAWN_BUILD_JOBS` ile ayarlanabilir (varsayılan `2`; her ORB-SLAM3 dosyası ~2 GB RAM ister). `--tello` eski komutlarla uyum için kabul edilir, bir şey değiştirmez.

Canlı ROS servisleri [fastdds-tello.xml](fastdds-tello.xml) profilini Compose üzerinden yükler. Profil, yaklaşık 2 MiB boyutundaki 960×720 BGR karelerinin aktarımı için katılımcı başına 16 MiB paylaşımlı bellek ayırır. Mevcut imajlarla bu profili devreye almak için `./docker/up.sh --bridge --offline` çalıştır.

Canlı modda her servisin gördüğü ROS düğümlerini kontrol et:

```bash
for service in bridge ros-core vision; do
    docker exec "pawn-tello-${service}-1" pawn-ros-entrypoint ros2 node list --no-daemon --spin-time 2
done
```

GCS'de video açıldığında aşağıdaki komutları ayrı terminallerde çalıştır. Her ikisinde de düzenli kare akışını gördükten sonra `Ctrl+C` ile ölçümü durdur.

```bash
docker exec -it pawn-tello-ros-core-1 pawn-ros-entrypoint ros2 topic hz /drone_1/camera/image_raw
docker exec -it pawn-tello-vision-1 pawn-ros-entrypoint ros2 topic hz /drone_1/camera/image_raw
```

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
