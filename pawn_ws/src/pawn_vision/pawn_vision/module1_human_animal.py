"""
MODÜL 1 (v2.2 - Kapsamlı & V2 Kararlılık): İnsan & Hayvan Algılama + Kadraj Sınırı Farkındalığı
===============================================================================================
Geliştirmeler (V2 Blueprint Uyumlu):
1. Kadraj Kenarı Farkındalığı (`check_edge_proximity`):
   - Kişi kameranın alt/üst/yan sınırından kadraja yarım girmişse, bacakların görünmemesini
     "ENKAZ ALTI" olarak yanlış etiketlemez; `KADRAJ_KIRPILMASI_BELIRSIZ` olarak işaretler
     ve Otonom Aktif Algılama (Active Perception) manevrası talep eder.
   - Eğer üst gövde dik ve net ise `AYAKTA` olarak sınıflandırır.
2. Sadece Baş/Omuz Görünümünde En-Boy Oranı Düzeltmesi:
   - Sadece baş ve omuz göründüğünde kutu doğal olarak yatay/geniştir (`aspect_ratio > 1.12`).
     Kalça/bacak görünmeden ve gövde açısı yatay olmadan kişiye hatalı `YERDE_YATIYOR_KRITIK`
     alarmı verilmesi engellendi.
3. Çoklu Model Çapraz Doğrulama (Pose + Det):
   - Kedi/köpeklerin, çamaşırlığın, koltukların veya yatak yastıklarının düşük güvenli
     1-3 eklemli sahte insan iskeleti üretmesi %100 engellendi.
"""

import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Tuple

import cv2
import numpy as np
import torch
from ultralytics import YOLO

try:
    from pawn_vision.weights_locator import find_weight, weight_search_dirs
except ImportError:  # modül klasöründen bağımsız çalıştırma
    from weights_locator import find_weight, weight_search_dirs

ANIMAL_CLASS_IDS = {
    14: "Kus (Bird)",
    15: "Kedi (Cat)",
    16: "Kopek (Dog)",
}

FALLEN_MODEL_NAME = "person_fallen_yolo11s.pt"
FALLEN_CLS_UPRIGHT = 0  # insan
FALLEN_CLS_LYING = 1  # yerde_yatan_insan

SKELETON_EDGES = [
    (5, 6),
    (5, 11),
    (6, 12),
    (11, 12),
    (5, 7),
    (7, 9),
    (6, 8),
    (8, 10),
    (11, 13),
    (13, 15),
    (12, 14),
    (14, 16),
]


def get_best_device() -> str:
    override = os.environ.get("PAWN_VISION_DEVICE", "").strip().lower()
    if override and override != "auto":
        return override
    if torch.backends.mps.is_available():
        return "mps"
    if torch.cuda.is_available():
        return "cuda"
    return "cpu"


def resolve_weights_dir(preferred_dir: str = "weights") -> Path:
    """Modellerin weights/ veya models/ klasöründe olup olmadığını dinamik çözer."""
    p = Path(preferred_dir)
    if (p / "yolo11s.pt").exists() or (p / "yolo11n.pt").exists():
        return p
    for c in weight_search_dirs():
        if (c / "yolo11s.pt").exists() or (c / "yolo11n.pt").exists():
            return c
    candidates = [
        Path(__file__).resolve().parent.parent / "weights",
        Path(__file__).resolve().parent.parent / "models",
        Path(__file__).resolve().parent / "weights",
        Path("weights"),
        Path("models"),
        Path.home() / "Desktop/Machine Learning/models",
    ]
    for c in candidates:
        if (c / "yolo11s.pt").exists() or (c / "yolo11n.pt").exists():
            return c
    return p


class HumanAnimalSARDetector:
    def __init__(self, models_dir: str = "weights") -> None:
        self.models_dir = resolve_weights_dir(models_dir)
        self.models_dir.mkdir(parents=True, exist_ok=True)
        self.device = get_best_device()

        det_path = (
            self.models_dir / "yolo11s.pt"
            if (self.models_dir / "yolo11s.pt").exists()
            else self.models_dir / "yolo11n.pt"
        )
        pose_path = (
            self.models_dir / "yolo11s-pose.pt"
            if (self.models_dir / "yolo11s-pose.pt").exists()
            else self.models_dir / "yolo11n-pose.pt"
        )
        print(
            f"[BİLGİ] Modül 1 v3 (İnsan/Hayvan & İç Mekan SAR) donanımı: {self.device.upper()} | "
            f"Modeller: {det_path.name} + {pose_path.name}"
        )
        if not det_path.exists():
            raise FileNotFoundError(f"Det modeli bulunamadı: {det_path}")
        if not pose_path.exists():
            raise FileNotFoundError(f"Pose modeli bulunamadı: {pose_path}")

        self.det_model = YOLO(str(det_path))
        self.pose_model = YOLO(str(pose_path))

        # İsteğe bağlı: iç mekân için eğitilmiş insan / yerde yatan insan dedektörü.
        # Yoksa modül eski (yalnızca poz kurallı) davranışla çalışır.
        fallen_path = find_weight(FALLEN_MODEL_NAME) or (self.models_dir / FALLEN_MODEL_NAME)
        self.fallen_model = YOLO(str(fallen_path)) if Path(fallen_path).exists() else None
        print(
            f"[BİLGİ] Modül 1 yerde-yatan dedektörü: "
            f"{Path(fallen_path).name if self.fallen_model else 'YOK (yalnızca poz kuralları)'}"
        )

    @staticmethod
    def check_edge_proximity(
        bbox_xyxy: List[float], img_w: int = 1280, img_h: int = 720
    ) -> Dict[str, Any]:
        """
        Tespit kutusunun kamera kadraj sınırlarına (alt, üst, sol, sağ) çarpıp
        çarpmadığını kontrol eder. Kadraj sınırından kırpılan kişilerde eksik
        eklemler "enkaz altı" değil, "kadraj dışı kırpılma" olarak değerlendirilir.
        """
        x1, y1, x2, y2 = bbox_xyxy
        truncated_edges: List[str] = []
        if y2 >= img_h * 0.90:
            truncated_edges.append("bottom")
        if y1 <= img_h * 0.05:
            truncated_edges.append("top")
        if x1 <= img_w * 0.04:
            truncated_edges.append("left")
        if x2 >= img_w * 0.96:
            truncated_edges.append("right")

        return {
            "is_edge_truncated": len(truncated_edges) > 0,
            "truncated_edges": truncated_edges,
            "touches_bottom": "bottom" in truncated_edges,
            "touches_top": "top" in truncated_edges,
            "touches_side": ("left" in truncated_edges) or ("right" in truncated_edges),
        }

    @staticmethod
    def _analyze_human_posture(
        bbox_xyxy: List[float],
        keypoints_xy: np.ndarray,
        keypoints_conf: np.ndarray,
        img_h: int = 720,
        img_w: int = 1280,
    ) -> Tuple[str, str, float, List[str]]:
        """
        17 eklem noktasını, kutu oranlarını ve kadraj sınırlarını inceleyerek
        detaylı SAR durumu döndürür:
        (durum_kodu, ekran_etiketi, gövde_açısı, görünür_vücut_bölgeleri)
        """
        x1, y1, x2, y2 = bbox_xyxy
        width = max(1.0, x2 - x1)
        height = max(1.0, y2 - y1)
        aspect_ratio = width / height

        edge_info = HumanAnimalSARDetector.check_edge_proximity(bbox_xyxy, img_w, img_h)
        is_edge_truncated = edge_info["is_edge_truncated"]

        vis = keypoints_conf > 0.38
        vis_count = int(np.sum(vis))

        head_vis = bool(np.any(vis[0:5]))
        shoulders_vis = bool(vis[5] or vis[6])
        arms_vis = bool(np.any(vis[7:11]))
        hips_vis = bool(vis[11] or vis[12])
        knees_vis = bool(vis[13] or vis[14])
        ankles_vis = bool(vis[15] or vis[16])
        legs_vis = knees_vis or ankles_vis

        visible_parts: List[str] = []
        if head_vis:
            visible_parts.append("bas")
        if shoulders_vis:
            visible_parts.append("omuz")
        if arms_vis:
            visible_parts.append("kol")
        if hips_vis:
            visible_parts.append("kalca")
        if legs_vis:
            visible_parts.append("bacak")

        is_upright_head_shoulders = False
        if head_vis and shoulders_vis:
            h_pts = [keypoints_xy[i] for i in range(5) if vis[i]]
            s_pts = [keypoints_xy[i] for i in (5, 6) if vis[i]]
            h_c = np.mean(h_pts, axis=0)
            s_c = np.mean(s_pts, axis=0)
            if (s_c[1] - h_c[1]) > abs(float(s_c[0] - h_c[0])) * 0.70:
                is_upright_head_shoulders = True

        torso_angle_deg = -1.0
        torso_len = 0.0
        leg_len = 0.0

        if shoulders_vis and hips_vis:
            sh_pts = [keypoints_xy[i] for i in (5, 6) if vis[i]]
            hip_pts = [keypoints_xy[i] for i in (11, 12) if vis[i]]
            sh_center = np.mean(sh_pts, axis=0)
            hip_center = np.mean(hip_pts, axis=0)

            dx = abs(float(hip_center[0] - sh_center[0]))
            dy = abs(float(hip_center[1] - sh_center[1]))
            torso_angle_deg = math.degrees(math.atan2(dy, max(1e-4, dx)))
            torso_len = math.hypot(dx, dy)

            if ankles_vis:
                ank_pts = [keypoints_xy[i] for i in (15, 16) if vis[i]]
                ank_center = np.mean(ank_pts, axis=0)
                leg_len = float(
                    math.hypot(ank_center[0] - hip_center[0], ank_center[1] - hip_center[1])
                )

        # 1. Yerde Yatan / Düşmüş:
        # Sadece omuz+kalça vektörü gerçekten yatay olduğunda VEYA alt gövde/kalça görünürken
        # kutu yatay uzandığında tetiklenir. (Sadece baş+omuz görünürken kutu doğal olarak geniştir!)
        is_truly_horizontal_body = (0.0 <= torso_angle_deg < 46.0) or (
            aspect_ratio > 1.25
            and (hips_vis or legs_vis)
            and not is_upright_head_shoulders
            and not is_edge_truncated
        )
        if is_truly_horizontal_body:
            return (
                "YERDE_YATIYOR_KRITIK",
                "INSAN: YERDE YATIYOR / DUSMUS (KRITIK)",
                torso_angle_deg,
                visible_parts,
            )

        # 2. Kadraj Sınırından Kırpılma Kontrolü (Edge-Proximity Awareness):
        # Bacaklar görünmüyorsa veya az eklem varsa AMA kutu kadraj sınırına çarpıyorsa:
        if not legs_vis or vis_count < 6:
            if is_edge_truncated:
                # Eğer üst gövde dik ve netse (ör. kameraya yakın ayakta duran kişi alt kenardan kesilmişse)
                if is_upright_head_shoulders and (
                    hips_vis
                    or torso_angle_deg >= 55.0
                    or (edge_info["touches_bottom"] and height >= img_h * 0.38 and bool(vis[5] and vis[6]))
                ):
                    return (
                        "AYAKTA",
                        "INSAN: AYAKTA (NORMAL)",
                        torso_angle_deg,
                        visible_parts,
                    )
                # Kadraj kenarında kısmi görünüm -> Enkaz altı DEĞİL, Aktif Algılama ile teyit gerekli!
                return (
                    "KADRAJ_KIRPILMASI_BELIRSIZ",
                    "INSAN: KISMI GORUNUM (KADRAJ SINIRI - TEYIT GEREKLI)",
                    torso_angle_deg,
                    visible_parts,
                )

            # Kutu kadrajın güvenli iç alanında (0.05*H < y < 0.90*H) ve alt vücut kapalıysa -> Gerçek Enkaz Altı!
            if head_vis or shoulders_vis:
                return (
                    "ENKAZ_ALTI_KISMI_GORUNUM",
                    "INSAN: ENKAZ ALTI (UST GOVDE GORUNUYOR)",
                    torso_angle_deg,
                    visible_parts,
                )
            return (
                "ENKAZ_ALTI_KISMI_GORUNUM",
                "INSAN: ENKAZ ALTI / KISMI UZUV TESPITI",
                torso_angle_deg,
                visible_parts,
            )

        # 3. Çömelmiş / Oturuyor (Gövde dik ama bacak mesafesi gövdeye göre çok kısa/katlanmış)
        if torso_len > 15.0 and 0.0 < leg_len < torso_len * 0.72 and aspect_ratio > 0.55:
            return (
                "OTURUYOR_COMELMIS",
                "INSAN: COMELMIS / OTURUYOR (YARDIM BEKLIYOR)",
                torso_angle_deg,
                visible_parts,
            )

        # 4. Ayakta (Normal)
        return (
            "AYAKTA",
            "INSAN: AYAKTA (NORMAL)",
            torso_angle_deg,
            visible_parts,
        )

    @staticmethod
    def _status_color(status_code: str) -> Tuple[int, int, int]:
        if status_code == "YERDE_YATIYOR_KRITIK":
            return (0, 0, 255)
        if status_code in ("ENKAZ_ALTI_KISMI_GORUNUM", "OTURUYOR_COMELMIS"):
            return (0, 140, 255)
        if status_code in ("KADRAJ_KIRPILMASI_BELIRSIZ", "KISMI_GORUNUM_ENGEL_ARKASI"):
            return (0, 215, 255)
        return (0, 200, 0)

    @staticmethod
    def _is_head_upright(keypoints_xy: np.ndarray, keypoints_conf: np.ndarray) -> bool:
        """Baş, omuzların belirgin biçimde üstünde mi (dik duran/oturan üst gövde)?"""
        vis = keypoints_conf > 0.38
        h_pts = [keypoints_xy[i] for i in range(5) if vis[i]]
        s_pts = [keypoints_xy[i] for i in (5, 6) if vis[i]]
        if not h_pts or not s_pts:
            return False
        h_c = np.mean(h_pts, axis=0)
        s_c = np.mean(s_pts, axis=0)
        return bool((s_c[1] - h_c[1]) > abs(float(s_c[0] - h_c[0])) * 0.70)

    @staticmethod
    def _furniture_occludes_lower_body(
        person_box: List[float], furniture_boxes: List[List[float]]
    ) -> bool:
        """Kişinin görünen alt kenarı bir masa/sandalye/ekran vb. ile kesişiyor mu?
        (Masa arkasında oturan kişinin bacakları mobilyanın arkasında kalır.)"""
        x1, y1, x2, y2 = person_box
        pw = max(1.0, x2 - x1)
        ph = max(1.0, y2 - y1)
        for fx1, fy1, fx2, fy2 in furniture_boxes:
            x_overlap = max(0.0, min(x2, fx2) - max(x1, fx1))
            if x_overlap < 0.30 * pw:
                continue
            if fy1 <= y2 + 0.15 * ph and fy2 >= y2 - 0.25 * ph and fy1 > y1 + 0.15 * ph:
                return True
        return False

    def _refine_victim_status(
        self,
        bbox: List[float],
        status_code: str,
        label_text: str,
        fallen_dets: List[Tuple[List[float], float, int]],
        furniture_boxes: List[List[float]],
        head_upright: bool,
        img_w: int,
        img_h: int,
    ) -> Tuple[str, str]:
        """Poz kurallarının verdiği durumu iç mekân modeli ve mobilya bağlamıyla düzeltir.

        - İç mekân modeli kişiyi yüksek güvenle "yerde yatan" görürse -> YERDE_YATIYOR_KRITIK.
        - Poz kuralı "yerde" dese de model kişiyi güvenle "insan (dik)" görürse -> OTURUYOR_COMELMIS.
        - "Enkaz altı" kritik kararı, alt gövdeyi bir mobilya kapatıyorsa ya da model kişiyi dik
          bir insan olarak görüp baş dik duruyorsa veya modelin kutusu kişiyle büyük ölçüde
          örtüşüyorsa (masa arkasında oturan / sırtı dönük kişi) KISMI_GORUNUM_ENGEL_ARKASI'na düşürülür.
          Bu durum aktif algılamada yine yörünge (orbit) teyit manevrası ister.
        """
        best, best_iou = None, 0.35
        for fd in fallen_dets:
            ov = self._compute_iou(bbox, fd[0])
            if ov > best_iou:
                best, best_iou = fd, ov
        # Üst kenardan kesilmiş kutularda (kameraya çok yakın, masada oturan kişinin gövdesi)
        # model geniş kutuyu "yerde yatan" sanıyor; bu durumda modelin "yerde" kararı kullanılmaz.
        lying_trustworthy = not self.check_edge_proximity(bbox, img_w, img_h)["touches_top"]
        if (
            best is not None
            and best[2] == FALLEN_CLS_LYING
            and best[1] >= 0.45
            and lying_trustworthy
        ):
            return "YERDE_YATIYOR_KRITIK", "INSAN: YERDE YATIYOR / DUSMUS (KRITIK)"
        model_upright = best is not None and best[2] == FALLEN_CLS_UPRIGHT and best[1] >= 0.55

        if status_code == "YERDE_YATIYOR_KRITIK" and model_upright:
            return "OTURUYOR_COMELMIS", "INSAN: COMELMIS / OTURUYOR (YARDIM BEKLIYOR)"
        if status_code == "ENKAZ_ALTI_KISMI_GORUNUM" and (
            self._furniture_occludes_lower_body(bbox, furniture_boxes)
            or (model_upright and (head_upright or best_iou >= 0.60))
        ):
            return (
                "KISMI_GORUNUM_ENGEL_ARKASI",
                "INSAN: KISMI GORUNUM (MASA/ENGEL ARKASI - TEYIT)",
            )
        return status_code, label_text

    @staticmethod
    def _compute_iou(boxA: List[float], boxB: List[float]) -> float:
        xA = max(boxA[0], boxB[0])
        yA = max(boxA[1], boxB[1])
        xB = min(boxA[2], boxB[2])
        yB = min(boxA[3], boxB[3])
        inter = max(0.0, xB - xA) * max(0.0, yB - yA)
        areaA = max(1.0, (boxA[2] - boxA[0]) * (boxA[3] - boxA[1]))
        areaB = max(1.0, (boxB[2] - boxB[0]) * (boxB[3] - boxB[1]))
        return inter / float(areaA + areaB - inter)

    @staticmethod
    def _box_inside_ratio(inner: List[float], outer: List[float]) -> float:
        xA = max(inner[0], outer[0])
        yA = max(inner[1], outer[1])
        xB = min(inner[2], outer[2])
        yB = min(inner[3], outer[3])
        inter = max(0.0, xB - xA) * max(0.0, yB - yA)
        inner_area = max(1.0, (inner[2] - inner[0]) * (inner[3] - inner[1]))
        return inter / inner_area

    def _run_rotated_pose_pass(
        self,
        frame: np.ndarray,
        conf_threshold: float = 0.45,
        imgsz: int | None = None,
    ) -> List[Tuple[List[float], float, np.ndarray, np.ndarray]]:
        """
        Tam yatay (90° yerde yatan) insanları yakalamak için görüntüyü 90° döndürüp tarar.
        Başın sol veya sağda olma ihtimaline karşı önce CCW, bulunamazsa CW yönünü kontrol eder;
        mobilya/yastık/halıların insan sanılmasını önlemek için hem üst hem alt gövde eklemlerini şart koşar.
        """
        img_h, img_w = frame.shape[:2]
        recovered: List[Tuple[List[float], float, np.ndarray, np.ndarray]] = []
        pred_kw: Dict[str, Any] = {"conf": conf_threshold, "device": self.device, "verbose": False}
        if imgsz is not None and imgsz > 0:
            pred_kw["imgsz"] = imgsz

        for rot_flag in (cv2.ROTATE_90_COUNTERCLOCKWISE, cv2.ROTATE_90_CLOCKWISE):
            rot_img = cv2.rotate(frame, rot_flag)
            res = self.pose_model.predict(source=rot_img, **pred_kw)[0]
            if res.boxes is None or len(res.boxes) == 0:
                continue

            boxes_r = res.boxes.xyxy.cpu().numpy()
            confs_r = res.boxes.conf.cpu().numpy()
            kpts_xy_r = res.keypoints.xy.cpu().numpy()
            kpts_conf_r = res.keypoints.conf.cpu().numpy()

            for i in range(len(boxes_r)):
                rx1, ry1, rx2, ry2 = [float(v) for v in boxes_r[i]]
                if rot_flag == cv2.ROTATE_90_COUNTERCLOCKWISE:
                    ox1 = max(0.0, img_w - 1.0 - ry2)
                    oy1 = max(0.0, rx1)
                    ox2 = min(float(img_w), img_w - 1.0 - ry1)
                    oy2 = min(float(img_h), rx2)
                else:
                    ox1 = max(0.0, ry1)
                    oy1 = max(0.0, img_h - 1.0 - rx2)
                    ox2 = min(float(img_w), ry2)
                    oy2 = min(float(img_h), img_h - 1.0 - rx1)

                bw = ox2 - ox1
                bh = oy2 - oy1
                # Sadece gerçekten yatay uzanan ve tüm odayı kaplamayan kutuları kabul et
                if bw <= bh * 1.12 or (bw * bh) > (img_w * img_h * 0.55):
                    continue

                kc = kpts_conf_r[i]
                vis = kc > 0.30
                vis_n = int(np.sum(vis))
                if vis_n < 5:
                    continue
                if float(confs_r[i]) < 0.42 and vis_n < 10:
                    continue
                has_upper = bool(np.any(vis[0:7]))
                has_lower = bool(np.any(vis[11:17]))
                if not (has_upper and has_lower):
                    continue

                eff_conf = float(confs_r[i])
                if vis_n >= 10:
                    eff_conf = max(eff_conf, min(0.72, eff_conf + 0.022 * vis_n))

                orig_kpts_xy = np.zeros_like(kpts_xy_r[i])
                for k in range(len(kpts_xy_r[i])):
                    rkx, rky = float(kpts_xy_r[i][k][0]), float(kpts_xy_r[i][k][1])
                    if rkx == 0.0 and rky == 0.0:
                        continue
                    if rot_flag == cv2.ROTATE_90_COUNTERCLOCKWISE:
                        orig_kpts_xy[k][0] = img_w - 1.0 - rky
                        orig_kpts_xy[k][1] = rkx
                    else:
                        orig_kpts_xy[k][0] = rky
                        orig_kpts_xy[k][1] = img_h - 1.0 - rkx

                recovered.append(
                    ([ox1, oy1, ox2, oy2], eff_conf, orig_kpts_xy, kc)
                )

            if recovered:
                break

        return recovered

    @staticmethod
    def _is_shoe_or_floor_clutter(frame_bgr: np.ndarray, bbox: List[float], conf: float) -> bool:
        """
        Antredeki siyah-beyaz tabanlı spor ayakkabıların düşük güvenle (<0.72) kedi/köpek
        sanılmasını engeller.
        """
        if conf >= 0.74:
            return False
        h_img, w_img = frame_bgr.shape[:2]
        x1, y1 = max(0, int(bbox[0])), max(0, int(bbox[1]))
        x2, y2 = min(w_img, int(bbox[2])), min(h_img, int(bbox[3]))
        crop = frame_bgr[y1:y2, x1:x2]
        if crop.size == 0:
            return True

        # Kadrajın tam sol/sağ kenarına yapışık küçük karartılar
        if (x1 <= 8 or x2 >= w_img - 8) and conf < 0.70:
            hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
            # Siyah gövde + Beyaz taban (yüksek kontrastlı doygunluksuz pikseller)
            very_dark = float(np.count_nonzero(hsv[:, :, 2] < 42)) / crop.size * 3.0
            bright_white = float(
                np.count_nonzero((hsv[:, :, 1] < 38) & (hsv[:, :, 2] > 175))
            ) / (crop.shape[0] * crop.shape[1])
            if very_dark > 0.30 and bright_white > 0.03:
                return True
        return False

    def analyze_image(
        self,
        image_path: str,
        output_dir: str = "outputs",
        conf_threshold: float = 0.32,
        frame_bgr: np.ndarray | None = None,
        save_output: bool = True,
        imgsz: int | None = None,
        fast_stream: bool = False,
    ) -> Dict[str, Any]:
        img_path = Path(image_path)
        if frame_bgr is not None:
            frame = frame_bgr
        else:
            if not img_path.exists():
                raise FileNotFoundError(f"Görüntü bulunamadı: {img_path}")
            frame = cv2.imread(str(img_path))
            if frame is None:
                raise ValueError(f"Görüntü okunamadı: {img_path}")

        img_h, img_w = frame.shape[:2]
        annotated = frame.copy() if save_output else frame
        detections_report: List[Dict[str, Any]] = []
        pred_extra: Dict[str, Any] = {"imgsz": int(imgsz)} if imgsz is not None and imgsz > 0 else {}

        # 1. ADIM: Nesne Tespiti (YOLOv11s-det) ile İnsan, Hayvan ve İç Mekan Eşyalarını Tara
        # (39: şişe, 56: sandalye, 57: koltuk, 58: saksı, 59: yatak, 60: masa, 62: TV, 63: laptop, 66: klavye, 72: buzdolabı, 75: vazo)
        indoor_furniture_ids = {39, 56, 57, 58, 59, 60, 62, 63, 66, 72, 75}
        target_classes = [0, 77] + list(ANIMAL_CLASS_IDS.keys()) + list(indoor_furniture_ids)
        det_results = self.det_model.predict(
            source=frame,
            classes=target_classes,
            conf=conf_threshold,
            device=self.device,
            verbose=False,
            **pred_extra,
        )[0]

        indoor_furniture_boxes: List[List[float]] = []
        chair_table_bed_boxes: List[List[float]] = []
        det_animal_candidates: List[Tuple[List[float], float, int]] = []
        det_person_candidates: List[Tuple[List[float], float]] = []

        if det_results.boxes is not None and len(det_results.boxes) > 0:
            d_boxes = det_results.boxes.xyxy.cpu().numpy()
            d_confs = det_results.boxes.conf.cpu().numpy()
            d_clss = det_results.boxes.cls.cpu().numpy().astype(int)

            for i in range(len(d_boxes)):
                cid = int(d_clss[i])
                fconf = float(d_confs[i])
                fbox = [round(float(v), 1) for v in d_boxes[i]]
                f_area = (fbox[2] - fbox[0]) * (fbox[3] - fbox[1])

                if cid in indoor_furniture_ids and fconf >= 0.40:
                    if f_area < (img_w * img_h * 0.72):
                        indoor_furniture_boxes.append(fbox)
                    if cid in (56, 57, 59, 60):
                        chair_table_bed_boxes.append(fbox)
                elif cid in ANIMAL_CLASS_IDS or (cid == 77 and fconf >= 0.58):
                    det_animal_candidates.append((fbox, fconf, cid))
                elif cid == 0:
                    det_person_candidates.append((fbox, fconf))

        # 1b. ADIM: İç mekân insan / yerde yatan insan dedektörü (varsa)
        fallen_dets: List[Tuple[List[float], float, int]] = []
        if self.fallen_model is not None:
            f_res = self.fallen_model.predict(
                source=frame, conf=0.35, device=self.device, verbose=False, **pred_extra
            )[0]
            if f_res.boxes is not None and len(f_res.boxes) > 0:
                for fb, fc, fk in zip(
                    f_res.boxes.xyxy.cpu().numpy(),
                    f_res.boxes.conf.cpu().numpy(),
                    f_res.boxes.cls.cpu().numpy().astype(int),
                ):
                    fallen_dets.append(([float(v) for v in fb], float(fc), int(fk)))

        # 2. ADIM: Standart (0°) + Rotasyonlu (90°) Pose Tespiti
        pose_results = self.pose_model.predict(
            source=frame, conf=conf_threshold, device=self.device, verbose=False, **pred_extra
        )[0]

        candidates: List[Tuple[List[float], float, np.ndarray, np.ndarray]] = []
        raw_pose_boxes_and_core_kpts: List[Tuple[List[float], int]] = []
        if pose_results.boxes is not None and len(pose_results.boxes) > 0:
            boxes_xyxy = pose_results.boxes.xyxy.cpu().numpy()
            confs = pose_results.boxes.conf.cpu().numpy()
            kpts_xy = pose_results.keypoints.xy.cpu().numpy()
            kpts_conf = pose_results.keypoints.conf.cpu().numpy()
            for i in range(len(boxes_xyxy)):
                b_i = [float(v) for v in boxes_xyxy[i]]
                kc_i = kpts_conf[i]
                # Gövde/baş/kalça/bacak ana eklemleri (bilek/el parmağı hariç: 0..6 ve 11..16)
                core_vis = int(np.sum(kc_i[0:7] > 0.36)) + int(np.sum(kc_i[11:17] > 0.36))
                raw_pose_boxes_and_core_kpts.append((b_i, core_vis))
                candidates.append((b_i, float(confs[i]), kpts_xy[i], kc_i))

        run_rot = (not fast_stream) or (len(candidates) == 0 and len(det_person_candidates) > 0)
        rot_candidates = (
            self._run_rotated_pose_pass(frame, conf_threshold=0.45, imgsz=imgsz)
            if run_rot
            else []
        )
        for rc_box, rc_conf, rc_kxy, rc_kconf in rot_candidates:
            # Eğer rotasyonlu kutu mobilya/yatak/kanepe içindeyse ve det_model insan görmediyse reddet
            confirmed_by_det = any(
                self._compute_iou(rc_box, pb) > 0.30 for pb, _ in det_person_candidates
            )
            inside_bed_sofa = any(
                self._box_inside_ratio(rc_box, fb) > 0.50 for fb in chair_table_bed_boxes
            )
            if inside_bed_sofa and not confirmed_by_det and rc_conf < 0.72:
                continue

            merged = False
            for idx, (cb, cconf, _, _) in enumerate(candidates):
                if self._compute_iou(rc_box, cb) > 0.35:
                    merged = True
                    if rc_conf > cconf:
                        candidates[idx] = (rc_box, rc_conf, rc_kxy, rc_kconf)
                    break
            if not merged:
                candidates.append((rc_box, rc_conf, rc_kxy, rc_kconf))

        pose_human_boxes: List[List[float]] = []

        for bbox, conf, kxy, kconf in candidates:
            bw = bbox[2] - bbox[0]
            bh = bbox[3] - bbox[1]
            # Tüm ekranı kaplayan devasa sahte kutuları (>%62 ekran alanı, düşük güven) ele
            if (bw * bh) > (img_w * img_h * 0.62) and conf < 0.65:
                continue

            # Kedi/Köpek ile çakışma kontrolü: Kedi sandalye üstündeyken Pose modelinin
            # kedi kulaklarını "insan başı/omzu" sanmasını engelle!
            overlaps_animal = any(
                self._compute_iou(bbox, abox) > 0.25 and aconf >= conf * 0.85
                for abox, aconf, _ in det_animal_candidates
            )
            if overlaps_animal:
                continue

            vis_kpts = int(np.sum(kconf > 0.38))
            core_kpts = int(np.sum(kconf[0:7] > 0.38)) + int(np.sum(kconf[11:17] > 0.38))
            edge_info = self.check_edge_proximity(bbox, img_w, img_h)
            # Kameraya çok yakın sokulan tek bir çıplak el/kolun (>%8 ekran alanı, baş/omuz/kalça/bacak yok)
            # 'yerde yatan' veya 'enkaz altı' kazazede sanılmasını engelle!
            if edge_info["is_edge_truncated"] and (bw * bh) > (img_w * img_h * 0.08) and core_kpts < 2:
                continue

            confirmed_by_det = any(
                self._compute_iou(bbox, pb) > 0.30 and pconf >= 0.48
                for pb, pconf in det_person_candidates
            )

            # Çok az eklemli (1-3 eklem) ve nesne dedektörü tarafından doğrulanmayan hayalet iskeletleri ele
            if vis_kpts < 4 and not confirmed_by_det:
                continue
            if conf < 0.52 and vis_kpts < 5 and not confirmed_by_det:
                continue
            if core_kpts == 0 and vis_kpts < 4:
                continue

            status_code, label_text, torso_angle, vis_parts = self._analyze_human_posture(
                bbox, kxy, kconf, img_h, img_w
            )
            status_code, label_text = self._refine_victim_status(
                bbox,
                status_code,
                label_text,
                fallen_dets,
                indoor_furniture_boxes,
                self._is_head_upright(kxy, kconf),
                img_w,
                img_h,
            )
            if status_code == "AYAKTA" and conf < 0.45:
                continue
            if status_code == "KADRAJ_KIRPILMASI_BELIRSIZ" and conf < 0.52 and not confirmed_by_det:
                continue
            # "Enkaz altı" kritik (P1) bir karardır: yalnızca poz iskeletine dayanıyorsa ek kanıt iste.
            # (Askıdaki kıyafet, raf/tezgâh dokusu gibi hayalet iskeletler boş odada alarm üretiyordu.)
            if status_code == "ENKAZ_ALTI_KISMI_GORUNUM":
                det_support = any(
                    self._compute_iou(bbox, pb) > 0.30 and pconf >= 0.40
                    for pb, pconf in det_person_candidates
                )
                if not det_support and conf < 0.60:
                    continue
                if (bw * bh) < (img_w * img_h * 0.004) and conf < 0.70:
                    continue

            pose_human_boxes.append(bbox)

            cx = int((bbox[0] + bbox[2]) / 2)
            cy = int((bbox[1] + bbox[3]) / 2)

            detections_report.append(
                {
                    "category": "human",
                    "class_name": "person",
                    "status": status_code,
                    "description": label_text,
                    "visible_body_parts": vis_parts,
                    "confidence": round(conf, 3),
                    "torso_angle_deg": round(torso_angle, 1) if torso_angle >= 0 else None,
                    "edge_truncation": edge_info,
                    "bbox_xyxy": [round(v, 1) for v in bbox],
                    "slam_pin_2d": {
                        "cx": cx,
                        "cy": cy,
                        "norm_u": round(cx / img_w, 4),
                        "norm_v": round(cy / img_h, 4),
                    },
                }
            )

            if save_output:
                color = self._status_color(status_code)
                self._draw_skeleton(annotated, kxy, kconf)
                self._draw_detection_box(
                    annotated, bbox, f"{label_text} ({conf:.0%})", (cx, cy), color
                )

        # 3. ADIM: Pose modelinin kaçırdığı ama Det modelinin yüksek güvenle bulduğu insanlar
        for bbox, conf in det_person_candidates:
            already_found = any(
                self._compute_iou(bbox, pbox) > 0.30 for pbox in pose_human_boxes
            )
            overlaps_animal = any(
                self._compute_iou(bbox, abox) > 0.25 for abox, _, _ in det_animal_candidates
            )
            bw = max(1.0, bbox[2] - bbox[0])
            bh = max(1.0, bbox[3] - bbox[1])
            if already_found or overlaps_animal or conf < 0.52 or (bw * bh) > (img_w * img_h * 0.58):
                continue

            edge_info = self.check_edge_proximity(bbox, img_w, img_h)
            # Yakın çekim kamera önü el/parmak filtresi: Ekranın >%8'ini kaplayan kenara yapışık büyük bir
            # kutuda Pose modeli hiç baş/omuz/gövde/kalça eklemi bulamadıysa kazazede olarak raporlama!
            best_core = max(
                (ck for pbox, ck in raw_pose_boxes_and_core_kpts if self._compute_iou(bbox, pbox) > 0.25),
                default=0,
            )
            if edge_info["is_edge_truncated"] and (bw * bh) > (img_w * img_h * 0.08) and best_core < 2:
                continue

            cx = int((bbox[0] + bbox[2]) / 2)
            cy = int((bbox[1] + bbox[3]) / 2)

            if edge_info["is_edge_truncated"]:
                status_code = "KADRAJ_KIRPILMASI_BELIRSIZ"
                label_text = "INSAN: KISMI GORUNUM (KADRAJ SINIRI - TEYIT GEREKLI)"
                color = (0, 215, 255)
            elif bw / bh > 1.25:
                status_code = "YERDE_YATIYOR_KRITIK"
                label_text = "INSAN: YERDE YATIYOR (ISKELET KISMI)"
                color = (0, 0, 255)
            else:
                # İskeletsiz, yalnızca nesne modeline dayanan "enkaz altı": çok küçük veya
                # orta güvenli kutular (tezgâh/raf dokusu) kritik alarm üretmesin.
                if conf < 0.62 or (bw * bh) < (img_w * img_h * 0.004):
                    continue
                status_code = "ENKAZ_ALTI_KISMI_GORUNUM"
                label_text = "INSAN: ENKAZ ALTI / KISMI GORUNUM"
                color = (0, 140, 255)

            refined_code, label_text = self._refine_victim_status(
                bbox, status_code, label_text, fallen_dets, indoor_furniture_boxes, False, img_w, img_h
            )
            if refined_code != status_code:
                status_code = refined_code
                color = self._status_color(status_code)

            detections_report.append(
                {
                    "category": "human",
                    "class_name": "person",
                    "status": status_code,
                    "description": label_text,
                    "visible_body_parts": [],
                    "confidence": round(conf, 3),
                    "torso_angle_deg": None,
                    "edge_truncation": edge_info,
                    "bbox_xyxy": [round(v, 1) for v in bbox],
                    "slam_pin_2d": {
                        "cx": cx,
                        "cy": cy,
                        "norm_u": round(cx / img_w, 4),
                        "norm_v": round(cy / img_h, 4),
                    },
                }
            )
            if save_output:
                self._draw_detection_box(
                    annotated, bbox, f"{label_text} ({conf:.0%})", (cx, cy), color
                )

        # 3b. ADIM: Poz ve COCO modellerinin kaçırdığı, iç mekân modelinin yüksek güvenle
        # bulduğu yerde yatan insanlar (ör. yandan/yukarıdan görülen, iskeleti çıkmayan kişi)
        reported_humans = [d["bbox_xyxy"] for d in detections_report if d["category"] == "human"]
        for fbox, fconf, fcls in fallen_dets:
            # Tek başına (poz/COCO desteği olmadan) kritik alarm: yüksek güven, kadraj içinde tam
            # görünen ve yakın çekim olmayan kutu şartı (dama tahtası, sandalyedeki mont vb. elenir).
            if fcls != FALLEN_CLS_LYING or fconf < 0.88:
                continue
            if self.check_edge_proximity(fbox, img_w, img_h)["touches_top"]:
                continue
            if (fbox[2] - fbox[0]) * (fbox[3] - fbox[1]) > 0.35 * img_w * img_h:
                continue
            if any(self._compute_iou(fbox, hb) > 0.30 for hb in reported_humans):
                continue
            if any(self._compute_iou(fbox, abox) > 0.25 for abox, _, _ in det_animal_candidates):
                continue
            reported_humans.append(fbox)
            cx = int((fbox[0] + fbox[2]) / 2)
            cy = int((fbox[1] + fbox[3]) / 2)
            label_text = "INSAN: YERDE YATIYOR / DUSMUS (KRITIK)"
            detections_report.append(
                {
                    "category": "human",
                    "class_name": "person",
                    "status": "YERDE_YATIYOR_KRITIK",
                    "description": label_text,
                    "visible_body_parts": [],
                    "confidence": round(fconf, 3),
                    "torso_angle_deg": None,
                    "edge_truncation": self.check_edge_proximity(fbox, img_w, img_h),
                    "bbox_xyxy": [round(v, 1) for v in fbox],
                    "slam_pin_2d": {
                        "cx": cx,
                        "cy": cy,
                        "norm_u": round(cx / img_w, 4),
                        "norm_v": round(cy / img_h, 4),
                    },
                }
            )
            if save_output:
                self._draw_detection_box(
                    annotated, fbox, f"{label_text} ({fconf:.0%})", (cx, cy), (0, 0, 255)
                )

        # 4. ADIM: Hayvan Tespitleri (Kedi, Köpek, Kuş)
        for bbox, conf, cls_id in det_animal_candidates:
            overlaps_chair = any(
                self._compute_iou(bbox, ctb) > 0.15 for ctb in chair_table_bed_boxes
            )
            # Sandalye ayağı veya kenardaki spor ayakkabı filtresi
            if overlaps_chair and conf < 0.62:
                continue
            if cls_id in ANIMAL_CLASS_IDS and conf < 0.54:
                continue
            if self._is_shoe_or_floor_clutter(frame, bbox, conf):
                continue

            animal_name = ANIMAL_CLASS_IDS.get(cls_id, "Kopek (Dog)")
            label_text = f"HAYVAN: {animal_name}"
            color = (255, 180, 0)
            cx = int((bbox[0] + bbox[2]) / 2)
            cy = int((bbox[1] + bbox[3]) / 2)

            detections_report.append(
                {
                    "category": "animal",
                    "class_name": animal_name,
                    "status": "HAYVAN_TESPIT_EDILDI",
                    "description": label_text,
                    "confidence": round(conf, 3),
                    "bbox_xyxy": [round(v, 1) for v in bbox],
                    "slam_pin_2d": {
                        "cx": cx,
                        "cy": cy,
                        "norm_u": round(cx / img_w, 4),
                        "norm_v": round(cy / img_h, 4),
                    },
                }
            )
            if save_output:
                self._draw_detection_box(
                    annotated, bbox, f"{label_text} ({conf:.0%})", (cx, cy), color
                )

        out_dir = Path(output_dir)
        out_img_path = out_dir / f"sar_analyzed_{img_path.name}"
        out_json_path = out_dir / f"sar_report_{img_path.stem}.json"

        full_report = {
            "source_image": str(img_path),
            "annotated_image": str(out_img_path),
            "image_resolution": {"width": img_w, "height": img_h},
            "total_detections": len(detections_report),
            "detections": detections_report,
            "indoor_furniture_boxes": indoor_furniture_boxes,
        }
        if save_output:
            out_dir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out_img_path), annotated)
            with open(out_json_path, "w", encoding="utf-8") as f:
                json.dump(full_report, f, ensure_ascii=False, indent=2)

        return full_report

    @staticmethod
    def _draw_skeleton(
        img: np.ndarray, kpts_xy: np.ndarray, kpts_conf: np.ndarray
    ) -> None:
        for i, j in SKELETON_EDGES:
            if kpts_conf[i] > 0.38 and kpts_conf[j] > 0.38:
                pt1 = (int(kpts_xy[i][0]), int(kpts_xy[i][1]))
                pt2 = (int(kpts_xy[j][0]), int(kpts_xy[j][1]))
                cv2.line(img, pt1, pt2, (255, 255, 0), 2, cv2.LINE_AA)

        for idx in range(len(kpts_xy)):
            if kpts_conf[idx] > 0.38:
                pt = (int(kpts_xy[idx][0]), int(kpts_xy[idx][1]))
                cv2.circle(img, pt, 4, (0, 255, 255), -1, cv2.LINE_AA)

    @staticmethod
    def _draw_detection_box(
        img: np.ndarray,
        bbox: List[float],
        label: str,
        center_pt: Tuple[int, int],
        color: Tuple[int, int, int],
    ) -> None:
        x1, y1, x2, y2 = [int(v) for v in bbox]
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)

        cx, cy = center_pt
        cv2.drawMarker(
            img, (cx, cy), color, markerType=cv2.MARKER_CROSS, markerSize=18, thickness=2
        )
        cv2.putText(
            img,
            f"PIN({cx},{cy})",
            (cx + 8, cy - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            1,
            cv2.LINE_AA,
        )

        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.54
        thickness = 2
        (tw, th), _ = cv2.getTextSize(label, font, font_scale, thickness)
        top_y = max(th + 10, y1)
        cv2.rectangle(
            img, (x1, top_y - th - 10), (x1 + tw + 12, top_y), color, -1
        )
        cv2.putText(
            img,
            label,
            (x1 + 6, top_y - 6),
            font,
            font_scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )


if __name__ == "__main__":
    import sys

    detector = HumanAnimalSARDetector()
    for target in sys.argv[1:]:
        print(f"\n[ANALİZ EDİLİYOR] -> {target}")
        report = detector.analyze_image(target)
        print(json.dumps(report, ensure_ascii=False, indent=2))
