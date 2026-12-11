# PAWN Docker ve bringup

## CPU demosu

Repo kökünden bir EuRoC kayıt dizini ver. Compose, GCS simülatörünü, SLAM/OctoMap'i ve Vision'ı ayrı container'larda başlatır.

```bash
sudo ./docker/up.sh /path/to/EuRoC/MH01
```

GCS arayüzü `http://127.0.0.1:8080` adresinde açılır. SLAM ve Vision, bu modda `/drone_1/camera/image_raw` üzerinden EuRoC görüntüsü alır. Poz, OctoMap ve Vision HUD çıktıları ROS topic'lerindedir.

Derleme için varsayılan SLAM ve Vision commit'leri Compose dosyasındadır. `PAWN_SLAM_REF` ve `PAWN_VISION_REF` ile başka bir branch veya commit seçilebilir.

## NVIDIA Vision

Uyumlu NVIDIA sürücüsü ve Docker için NVIDIA Container Toolkit hazırsa aynı komuta `--gpu` ekle. Vision için CUDA 12.6 PyTorch imajı derlenir.

```bash
sudo ./docker/up.sh --gpu /path/to/EuRoC/MH01
```

## Gerçek Tello ile GCS

İnternet bağlantısı varken GCS imajını hazırla:

```bash
sudo ./docker/up.sh --tello --build-only
```

Tello Wi-Fi ağına bağlandıktan sonra yerel imajı aç:

```bash
sudo ./docker/up.sh --tello --offline
```

Canlı GCS, Linux host ağını kullanır ve `http://127.0.0.1:8081` adresinde açılır. Bu başlangıç yalnızca GCS servisini açar. EuRoC demosu ayrı Compose projesinde çalışabilir.

## Ekip paketleri hazır olduğunda

- `--bridge` ile kamera kaynağı olarak GCS köprüsünü seç. `PAWN_BRIDGE_SOURCE`, `PAWN_BRIDGE_PACKAGE`, `PAWN_BRIDGE_LAUNCH` ve kamera kalibrasyon YAML'ı gerekir. GCS adresi bridge container'ında `PAWN_GCS_URL` olarak bulunur.
- `--autopilot` ile otonom kontrol servisini aç. `PAWN_AUTOPILOT_SOURCE` ve `PAWN_AUTOPILOT_LAUNCH` gerekir.
- Kaynak değerleri, ilgili ROS paketini ve kaynak bağımlılıklarını içeren yerel dizinler veya sabitlenmiş Git build context'leri olabilir. Köprü ve autopilot launch dosyaları `drone_id` argümanını kabul edip robot node'larını ilgili namespace altında başlatır.

Canlı ROS akışı için `--tello --bridge` seçeneklerini birlikte kullan. Seçilen imajları internet varken `--build-only` ile hazırla, sonra aynı seçenekleri `--offline` ile çalıştır. Canlı modda köprü, GCS'ye host ağından `http://127.0.0.1:8081` üzerinden erişir. ROS servisleri varsayılan olarak domain 42 kullanır.

Paketlerin tamamının kurulu olduğu bir ROS workspace'te master launch şöyle çalışır:

```bash
ros2 launch pawn_bringup bringup.launch.py \
  settings_path:=/path/to/camera.yaml \
  bridge_package:="$PAWN_BRIDGE_PACKAGE" bridge_launch:="$PAWN_BRIDGE_LAUNCH" \
  autopilot_launch:="$PAWN_AUTOPILOT_LAUNCH"
```

Compose her ROS container'ında aynı launch dosyasını ilgili `role` ile çağırır. Gerçek Tello görüntüsünün ROS'a ve ROS çıktılarının GCS ekranına aktarımı, ekip köprüsü ve GCS arayüzüyle uçtan uca doğrulanmalıdır.
