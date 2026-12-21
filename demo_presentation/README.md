# PAWN SLAM demo

Tello'nun kamera görüntüsünden çıkarılan 3B haritalar. Hepsi 19 Aralık 2026 kayıtlarından sonradan işlendi, canlı uçuş değildir.

- Uçuş 1: `3_meter_back_and_forth`, 1. uçuş
- Uçuş 2: `3_meter_back_and_forthv2`, 1. uçuş

## Videolar (`videos/`)

| Dosya | Süre | İçerik |
|---|---|---|
| `1_rviz_slam.mp4` | 41 s | Uçuş 1, gerçek hızında: ORB-SLAM3 haritası, kamera görüntüsü. Turuncu yol SLAM, mavi yol telemetri |
| `2_rviz_two_drones.mp4` | 47 s | İki uçuş iki drone gibi aynı anda oynatıldı, haritaları birleşti (aynı drone, ayrı uçuşlar) |
| `3_pointcloud_flight1.mp4` | 16 s | Uçuş 1'in renkli nokta bulutu (181 bin nokta). Kırmızı çizgi uçuş yolu |
| `4_pointcloud_flight2.mp4` | 16 s | Uçuş 2'nin renkli nokta bulutu (132 bin nokta) |
| `5_rviz_slam_screencast.mp4` | 30 s | Uçuş 1'in SLAM'i, RViz'in bütün panelleriyle |

## Nokta bulutları (`pointclouds/`)

`.ply` dosyaları MeshLab veya CloudCompare ile, `.rrd` dosyaları Rerun ile açılır:

```bash
~/.venvs/pawn-viz/bin/rerun pointclouds/flight1.rrd
```

`weak_181738_flight1.ply`: `20261219-181738_tello1` kaydından, zayıf sonuç (5.900 nokta). Sunum için değil.

## Resimler (`images/`)

Her uçuş için: `_pointcloud` (3B görünüm), `_map` (üstten ve yandan), `_depth` (kamera görüntüsü ve derinliği), `_trajectory` (uçuş yolu).

## RViz'de canlı gösterme (`rviz/`)

Bu klasörün içinde, iki ayrı terminalde (ikisinde de önce `source /opt/ros/jazzy/setup.bash`):

```bash
rviz2 -d rviz/demo.rviz
ros2 bag play rviz/bag --loop
```

## Bilinen sınırlar

- Düz duvarlar ve zemin çoğunlukla boş: derinlik piksellerin %12-13'ünde bulunabiliyor.
- Zeminin altındaki noktalar parlak zemindeki yansımalardır.
- Havada iki gerçek drone ile henüz denenmedi.
