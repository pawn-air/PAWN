"""
SAR VİDEO İŞLEME VE CANLI AKIŞ MOTORU (Video & Live Stream Pipeline)
===================================================================
Bu script, DJI Tello dronundan gelen canlı kamera akışını (RTSP/UDP/ROS 2),
web kamerasını veya kaydedilmiş MP4/MOV video dosyalarını işler:

Temel Özellikler:
  1. Aktif-Modül Zaman Paylaşımlı Görev Dağıtıcı (Active-Only Frame Multiplexing):
     - Yalnızca etkinleştirilmiş (`enabled_modules`) modülleri sırayla çalıştırır;
       devre dışı bırakılan modüller ne belleğe yüklenir ne de kare sırası harcar.
  2. Yapılandırılabilir Çıkarım Çözünürlüğü (`infer_width`, varsayılan `640`):
     - 960x720 Tello karelerini çıkarım öncesi `infer_width` genişliğine (ör. 640x480
       veya 480x360) küçültür, YOLO `imgsz` boyutunu buna göre sınırlar ve tespit
       kutularını / SLAM pinlerini tam çözünürlüklü HUD karesine geri ölçekler.
  3. Gerçek Zamanlı Risk & Triyaj HUD Paneli + FPS / Gecikme Telemetrisi:
     - Üst ve alt panelde anlık INSARAG/AFAD Triyaj Kodu, Risk Skoru,
       Güvenlik Skoru, Giriş İzni, FPS ve çıkarım gecikmesi (ms) gösterilir.
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

# Proje kök dizinini ve paket klasörünü import yoluna ekle
current_dir = Path(__file__).resolve().parent
if str(current_dir) not in sys.path:
    sys.path.insert(0, str(current_dir))

from indoor_risk_assessment import IndoorSARRiskAssessmentEngine
from module1_human_animal import HumanAnimalSARDetector, get_best_device
from module2_fire_smoke import FireSmokeSARDetector
from module3_hazard_signs import HazardSignSARDetector
from module4_structural_crack import StructuralCrackSARDetector
from temporal_tracker import TemporalTracker

try:
    from pawn_vision.ros_helpers import DETECTION_CATEGORIES, resolve_enabled_modules
except ImportError:
    from ros_helpers import DETECTION_CATEGORIES, resolve_enabled_modules

_CATEGORY_TO_MOD_LABEL = {
    "human_animal": "mod1",
    "fire_smoke": "mod2",
    "hazard_signs": "mod3",
    "structural": "mod4",
}


class SARVideoPipeline:
    def __init__(
        self,
        mode: str = "multiplexed",
        infer_width: int = 640,
        enabled_modules: Optional[Sequence[str] | str] = None,
        fast_stream: bool = True,
    ) -> None:
        """
        mode:
          - 'multiplexed': Canlı yayın için etkin modülleri sırayla çalıştırır.
          - 'synchronous': Her karede tüm etkin modülleri çalıştırır.
        infer_width:
          - > 0 ise giriş karesi genişliği bu değeri aşıyorsa çıkarım için küçültülür (ör. 640 -> 640x480).
          - <= 0 ise giriş karesinin ham çözünürlüğünde (ör. 960x720) çıkarım yapılır.
        enabled_modules:
          - Etkin modül listesi veya virgüllü dizge ('human_animal,fire_smoke' vb.). None ise 4 modül de açıktır.
        """
        self.mode = mode if mode in ("multiplexed", "synchronous") else "multiplexed"
        self.infer_width = max(0, int(infer_width))
        self.fast_stream = bool(fast_stream)
        self.device = get_best_device()
        self.enabled_modules: Tuple[str, ...] = resolve_enabled_modules(enabled_modules)

        print("=" * 72)
        print(
            f"[SAR VİDEO MOTORU V2] Başlatılıyor... Mod: {self.mode.upper()} | "
            f"Device: {self.device.upper()} | infer_width: {self.infer_width or 'NATIVE'} | "
            f"Modüller: {', '.join(self.enabled_modules) or 'NONE'}"
        )
        print("=" * 72)

        self.mod1_human: Optional[HumanAnimalSARDetector] = None
        self.mod2_fire: Optional[FireSmokeSARDetector] = None
        self.mod3_hazard: Optional[HazardSignSARDetector] = None
        self.mod4_crack: Optional[StructuralCrackSARDetector] = None

        self.risk_engine = IndoorSARRiskAssessmentEngine()
        self.tracker = TemporalTracker(fast_confirm=self.fast_stream)

        # Tespit Önbelleği (Temporal Trust Gate onaylı tespitler)
        self.cache: Dict[str, List[Dict[str, Any]]] = {
            cat: [] for cat in DETECTION_CATEGORIES
        }
        self._last_furniture_boxes: List[List[float]] = []
        self._last_crack_mask: Optional[np.ndarray] = None
        self._mux_cursor: int = 0
        self._ema_fps: float = 0.0
        self._ema_infer_ms: float = 0.0

        # Yalnızca başlangıçta etkin olan modülleri yükle ve ısıt (Lazy-load)
        for cat in self.enabled_modules:
            self._ensure_module_loaded(cat)

        print("[SAR VİDEO MOTORU] Etkin modeller hazır!\n")

    def _warmup_size(self) -> int:
        if self.infer_width > 0:
            return max(32, min(640, int(math.ceil(self.infer_width / 32.0) * 32)))
        return 320

    def _ensure_module_loaded(self, category_key: str) -> None:
        w_sz = self._warmup_size()
        dummy = np.zeros((w_sz, w_sz, 3), dtype=np.uint8)

        if category_key == "human_animal" and self.mod1_human is None:
            self.mod1_human = HumanAnimalSARDetector()
            self.mod1_human.pose_model.predict(
                dummy, imgsz=w_sz, device=self.mod1_human.device, verbose=False
            )
            self.mod1_human.det_model.predict(
                dummy, imgsz=w_sz, device=self.mod1_human.device, verbose=False
            )
        elif category_key == "fire_smoke" and self.mod2_fire is None:
            self.mod2_fire = FireSmokeSARDetector()
            self.mod2_fire.model.predict(
                dummy, imgsz=w_sz, device=self.mod2_fire.device, verbose=False
            )
        elif category_key == "hazard_signs" and self.mod3_hazard is None:
            self.mod3_hazard = HazardSignSARDetector()
            self.mod3_hazard.model.predict(
                dummy, imgsz=w_sz, device=self.mod3_hazard.device, verbose=False
            )
        elif category_key == "structural" and self.mod4_crack is None:
            self.mod4_crack = StructuralCrackSARDetector()
            self.mod4_crack.crack_model.predict(
                dummy, imgsz=w_sz, device=self.mod4_crack.device, verbose=False
            )
            if self.mod4_crack.heavy_model is not None:
                self.mod4_crack.heavy_model.predict(
                    dummy, imgsz=w_sz, device=self.mod4_crack.device, verbose=False
                )

    def set_infer_width(self, infer_width: int) -> None:
        """Çıkarım genişliğini çalışma anında günceller (0 = tam çözünürlük)."""
        self.infer_width = max(0, int(infer_width))

    def set_mode(self, mode: str) -> None:
        if mode in ("multiplexed", "synchronous"):
            self.mode = mode

    def set_enabled_modules(
        self,
        modules_spec: Optional[Sequence[str] | str] = None,
        *,
        enable_human_animal: bool = True,
        enable_fire_smoke: bool = True,
        enable_hazard_signs: bool = True,
        enable_structural: bool = True,
    ) -> Tuple[str, ...]:
        """Etkin modül kümesini çalışma anında günceller; kapatılan modüllerin önbelleğini temizler."""
        new_enabled = resolve_enabled_modules(
            modules_spec,
            enable_human_animal=enable_human_animal,
            enable_fire_smoke=enable_fire_smoke,
            enable_hazard_signs=enable_hazard_signs,
            enable_structural=enable_structural,
        )
        for cat in new_enabled:
            self._ensure_module_loaded(cat)

        for cat in DETECTION_CATEGORIES:
            if cat not in new_enabled:
                self.cache[cat] = []
                self.tracker.clear_category(cat)
                if cat == "human_animal":
                    self._last_furniture_boxes = []
                elif cat == "structural":
                    self._last_crack_mask = None
                elif cat == "fire_smoke" and self.mod2_fire is not None:
                    self.mod2_fire.reset_temporal_state()

        self.enabled_modules = new_enabled
        return self.enabled_modules

    def _prepare_inference_frame(
        self, frame: np.ndarray
    ) -> Tuple[np.ndarray, int, int, Optional[int]]:
        """
        Giriş karesini `self.infer_width` değerine göre küçültür ve uygun YOLO `imgsz`
        (32'nin katı) değerini hesaplar.
        """
        h_img, w_img = frame.shape[:2]
        if self.infer_width > 0 and w_img > self.infer_width:
            scale = float(self.infer_width) / float(w_img)
            w_inf = int(self.infer_width)
            h_inf = max(32, int(round(h_img * scale)))
            infer_frame = cv2.resize(frame, (w_inf, h_inf), interpolation=cv2.INTER_AREA)
        else:
            infer_frame = frame
            w_inf, h_inf = w_img, h_img

        if self.infer_width > 0:
            target = min(max(w_inf, h_inf), max(32, self.infer_width))
            yolo_imgsz: Optional[int] = max(32, int(math.ceil(target / 32.0) * 32))
        else:
            yolo_imgsz = None
        return infer_frame, w_inf, h_inf, yolo_imgsz

    @staticmethod
    def _rescale_boxes(
        boxes: List[List[float]], sx: float, sy: float, w_img: int, h_img: int
    ) -> List[List[float]]:
        if abs(sx - 1.0) < 1e-6 and abs(sy - 1.0) < 1e-6:
            return boxes
        scaled: List[List[float]] = []
        for b in boxes:
            if len(b) != 4:
                continue
            scaled.append(
                [
                    round(max(0.0, min(float(w_img), float(b[0]) * sx)), 1),
                    round(max(0.0, min(float(h_img), float(b[1]) * sy)), 1),
                    round(max(0.0, min(float(w_img), float(b[2]) * sx)), 1),
                    round(max(0.0, min(float(h_img), float(b[3]) * sy)), 1),
                ]
            )
        return scaled

    @classmethod
    def _rescale_detections_to_native(
        cls,
        detections: List[Dict[str, Any]],
        w_inf: int,
        h_inf: int,
        w_img: int,
        h_img: int,
    ) -> List[Dict[str, Any]]:
        """Küçültülmüş karedeki tespit koordinatlarını tam çözünürlüklü HUD karesine ölçekler."""
        if (w_inf, h_inf) == (w_img, h_img):
            return detections
        sx = float(w_img) / max(1.0, float(w_inf))
        sy = float(h_img) / max(1.0, float(h_inf))

        scaled_list: List[Dict[str, Any]] = []
        for det in detections:
            d = dict(det)
            raw_box = d.get("bbox_xyxy")
            if raw_box is not None and len(raw_box) == 4:
                sbox = [
                    round(max(0.0, min(float(w_img), float(raw_box[0]) * sx)), 1),
                    round(max(0.0, min(float(h_img), float(raw_box[1]) * sy)), 1),
                    round(max(0.0, min(float(w_img), float(raw_box[2]) * sx)), 1),
                    round(max(0.0, min(float(h_img), float(raw_box[3]) * sy)), 1),
                ]
                d["bbox_xyxy"] = sbox
            else:
                sbox = [0.0, 0.0, 0.0, 0.0]

            pin = d.get("slam_pin_2d")
            if isinstance(pin, dict):
                cx = int(round(float(pin.get("cx", (sbox[0] + sbox[2]) * 0.5)) * sx))
                cy = int(round(float(pin.get("cy", (sbox[1] + sbox[3]) * 0.5)) * sy))
            else:
                cx = int(round((sbox[0] + sbox[2]) * 0.5))
                cy = int(round((sbox[1] + sbox[3]) * 0.5))
            cx = max(0, min(w_img, cx))
            cy = max(0, min(h_img, cy))
            d["slam_pin_2d"] = {
                "cx": cx,
                "cy": cy,
                "norm_u": round(cx / max(1.0, float(w_img)), 4),
                "norm_v": round(cy / max(1.0, float(h_img)), 4),
            }
            scaled_list.append(d)
        return scaled_list

    @staticmethod
    def _box_overlap_ratio(boxA: List[float], boxB: List[float]) -> float:
        xA = max(boxA[0], boxB[0])
        yA = max(boxA[1], boxB[1])
        xB = min(boxA[2], boxB[2])
        yB = min(boxA[3], boxB[3])
        inter = max(0.0, xB - xA) * max(0.0, yB - yA)
        min_area = min(
            max(1.0, (boxA[2] - boxA[0]) * (boxA[3] - boxA[1])),
            max(1.0, (boxB[2] - boxB[0]) * (boxB[3] - boxB[1])),
        )
        return inter / min_area

    @staticmethod
    def _box_inside_ratio(inner_box: List[float], outer_box: List[float]) -> float:
        xA = max(inner_box[0], outer_box[0])
        yA = max(inner_box[1], outer_box[1])
        xB = min(inner_box[2], outer_box[2])
        yB = min(inner_box[3], outer_box[3])
        inter = max(0.0, xB - xA) * max(0.0, yB - yA)
        inner_area = max(1.0, (inner_box[2] - inner_box[0]) * (inner_box[3] - inner_box[1]))
        return inter / inner_area

    def _filter_hazard_signs(self, raw_signs: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        human_and_furn = [d["bbox_xyxy"] for d in self.cache["human_animal"]] + self._last_furniture_boxes
        filtered = []
        for s_det in raw_signs:
            sb = s_det["bbox_xyxy"]
            inside_obj = any(self._box_inside_ratio(sb, ob) > 0.35 for ob in human_and_furn)
            if not (inside_obj and s_det.get("confidence", 0.5) < 0.80):
                filtered.append(s_det)
        return filtered

    def _filter_fire_smoke(self, raw_fire: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        filtered = []
        for f_det in raw_fire:
            fb = f_det["bbox_xyxy"]
            is_sign = any(
                self._box_overlap_ratio(fb, h_det["bbox_xyxy"]) > 0.25
                for h_det in self.cache["hazard_signs"]
            )
            if not is_sign:
                filtered.append(f_det)
        return filtered

    def _filter_structural_cracks(self, raw_cracks: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        padded_human_animal = [
            [d["bbox_xyxy"][0] - 45.0, d["bbox_xyxy"][1] - 45.0, d["bbox_xyxy"][2] + 45.0, d["bbox_xyxy"][3] + 45.0]
            for d in self.cache["human_animal"]
        ]
        fg_boxes = (
            padded_human_animal
            + [d["bbox_xyxy"] for d in self.cache["fire_smoke"]]
            + [d["bbox_xyxy"] for d in self.cache["hazard_signs"]]
        )
        valid = []
        for c_det in raw_cracks:
            cb = c_det["bbox_xyxy"]
            inside_fg = any(self._box_inside_ratio(cb, fgb) > 0.25 for fgb in fg_boxes)
            # Mobilya kutusu içinde yalnızca ince çatlaklar elenir; ağır hasar tespitleri korunur
            is_linear_crack = c_det.get("class_name") == "crack"
            inside_furn = is_linear_crack and any(
                self._box_inside_ratio(cb, fb) > 0.35 for fb in self._last_furniture_boxes
            )
            if inside_fg or (inside_furn and c_det.get("confidence", 0.5) < 0.85):
                continue
            valid.append(c_det)
        return valid

    def _run_single_category(
        self,
        category_key: str,
        infer_frame: np.ndarray,
        w_inf: int,
        h_inf: int,
        w_img: int,
        h_img: int,
        yolo_imgsz: Optional[int],
        frame_idx: int,
    ) -> None:
        self._ensure_module_loaded(category_key)
        sx = float(w_img) / max(1.0, float(w_inf))
        sy = float(h_img) / max(1.0, float(h_inf))

        if category_key == "human_animal" and self.mod1_human is not None:
            rep1 = self.mod1_human.analyze_image(
                "",
                frame_bgr=infer_frame,
                save_output=False,
                imgsz=yolo_imgsz,
                fast_stream=self.fast_stream,
            )
            self._last_furniture_boxes = self._rescale_boxes(
                rep1.get("indoor_furniture_boxes", []), sx, sy, w_img, h_img
            )
            dets1 = self._rescale_detections_to_native(
                rep1.get("detections", []), w_inf, h_inf, w_img, h_img
            )
            self.cache["human_animal"] = self.tracker.update_category(
                "human_animal", dets1, frame_idx, w_img, h_img
            )

        elif category_key == "fire_smoke" and self.mod2_fire is not None:
            rep2 = self.mod2_fire.analyze_image(
                "",
                frame_bgr=infer_frame,
                save_output=False,
                is_video_stream=True,
                imgsz=yolo_imgsz,
            )
            dets2 = self._rescale_detections_to_native(
                rep2.get("detections", []), w_inf, h_inf, w_img, h_img
            )
            filtered_fire = self._filter_fire_smoke(dets2)
            self.cache["fire_smoke"] = self.tracker.update_category(
                "fire_smoke", filtered_fire, frame_idx, w_img, h_img
            )

        elif category_key == "hazard_signs" and self.mod3_hazard is not None:
            rep3 = self.mod3_hazard.analyze_image(
                "",
                frame_bgr=infer_frame,
                save_output=False,
                imgsz=yolo_imgsz,
            )
            dets3 = self._rescale_detections_to_native(
                rep3.get("detections", []), w_inf, h_inf, w_img, h_img
            )
            filtered_signs = self._filter_hazard_signs(dets3)
            self.cache["hazard_signs"] = self.tracker.update_category(
                "hazard_signs", filtered_signs, frame_idx, w_img, h_img
            )

        elif category_key == "structural" and self.mod4_crack is not None:
            rep4 = self.mod4_crack.analyze_image(
                "",
                frame_bgr=infer_frame,
                save_output=False,
                imgsz=yolo_imgsz,
                fast_stream=self.fast_stream,
            )
            dets4 = self._rescale_detections_to_native(
                rep4.get("detections", []), w_inf, h_inf, w_img, h_img
            )
            valid_cracks = self._filter_structural_cracks(dets4)
            self.cache["structural"] = self.tracker.update_category(
                "structural", valid_cracks, frame_idx, w_img, h_img
            )
            self._last_crack_mask = rep4.get("_mask_only_array")

    def process_frame(
        self,
        frame: np.ndarray,
        frame_idx: int,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        """
        Tek bir video karesini işler, TemporalTracker Trust Gate süzgecinden geçirir,
        HUD çizimlerini yapar ve anlık risk + Active Perception + performans raporunu döner.
        """
        h_img, w_img = frame.shape[:2]
        t0 = time.perf_counter()

        infer_frame, w_inf, h_inf, yolo_imgsz = self._prepare_inference_frame(frame)
        enabled = self.enabled_modules

        if not enabled:
            active_mod_label = "none"
        elif self.mode == "synchronous":
            # Senkron modda çapraz modül filtre sırasını koru (human -> signs -> fire -> structural)
            sync_order = ("human_animal", "hazard_signs", "fire_smoke", "structural")
            for cat in sync_order:
                if cat in enabled:
                    self._run_single_category(
                        cat, infer_frame, w_inf, h_inf, w_img, h_img, yolo_imgsz, frame_idx
                    )
            active_mod_label = "all"
        else:
            # Yalnızca etkin modüller arasında zaman paylaşımlı (multiplexed) dönüşüm
            active_cat = enabled[self._mux_cursor % len(enabled)]
            self._mux_cursor += 1
            self._run_single_category(
                active_cat, infer_frame, w_inf, h_inf, w_img, h_img, yolo_imgsz, frame_idx
            )
            active_mod_label = _CATEGORY_TO_MOD_LABEL.get(active_cat, active_cat)

        # 5. Risk Assessment Motoru (Yalnızca Trust Gate barajını geçmiş onaylı tespitlerle çalışır)
        risk_assessment = self.risk_engine.evaluate_room_risk(
            human_animal_dets=self.cache["human_animal"],
            fire_smoke_dets=self.cache["fire_smoke"],
            hazard_sign_dets=self.cache["hazard_signs"],
            structural_dets=self.cache["structural"],
        )

        # 6. Aktif Algılama (Active Perception / Next-Best-View Manevra Hedefleri)
        active_goals = self.tracker.generate_active_inspection_goals(w_img, h_img)

        canvas = frame.copy()

        # Çatlak pikselleri önbellekten bindir (farklı çıkarım çözünürlüğünde ROI yaması ölçeklenir)
        if self._last_crack_mask is not None and self.cache["structural"]:
            mh, mw = self._last_crack_mask.shape[:2]
            for det in self.cache["structural"]:
                if det.get("class_name") != "crack":
                    continue
                bx = [int(v) for v in det["bbox_xyxy"]]
                x1, y1 = max(0, bx[0]), max(0, bx[1])
                x2, y2 = min(w_img, bx[2]), min(h_img, bx[3])
                if x2 <= x1 or y2 <= y1:
                    continue
                if (mh, mw) == (h_img, w_img):
                    canvas[y1:y2, x1:x2] = self._last_crack_mask[y1:y2, x1:x2]
                else:
                    mx1 = max(0, min(mw - 1, int(round(x1 * mw / float(w_img)))))
                    my1 = max(0, min(mh - 1, int(round(y1 * mh / float(h_img)))))
                    mx2 = max(mx1 + 1, min(mw, int(round(x2 * mw / float(w_img)))))
                    my2 = max(my1 + 1, min(mh, int(round(y2 * mh / float(h_img)))))
                    patch = self._last_crack_mask[my1:my2, mx1:mx2]
                    if patch.size > 0:
                        canvas[y1:y2, x1:x2] = cv2.resize(
                            patch, (x2 - x1, y2 - y1), interpolation=cv2.INTER_LINEAR
                        )

        # Tespit kutularını, SLAM pinlerini ve Trust Score (Güven Puanı) değerlerini çiz
        for det in self.cache["structural"]:
            sev = det.get("severity_score_100", 50.0)
            col = (0, 0, 255) if sev >= 52.0 else (0, 140, 255) if sev >= 28.0 else (0, 215, 255)
            pin = det.get(
                "slam_pin_2d",
                {
                    "cx": int((det["bbox_xyxy"][0] + det["bbox_xyxy"][2]) / 2),
                    "cy": int((det["bbox_xyxy"][1] + det["bbox_xyxy"][3]) / 2),
                },
            )
            trust = det.get("trust_score", det.get("confidence", 0.85))
            tid = det.get("track_id", 0)
            lbl = f"[ID:{tid} T:{trust:.0%}] {det.get('description', 'HASAR')}"
            self._draw_hud_box(canvas, det["bbox_xyxy"], lbl, (pin["cx"], pin["cy"]), col)

        for det in self.cache["human_animal"]:
            st = det.get("status", "NORMAL")
            col = (
                (0, 0, 255)
                if st == "YERDE_YATIYOR_KRITIK"
                else (0, 140, 255)
                if st == "ENKAZ_ALTI_KISMI_GORUNUM"
                else (0, 215, 255)
                if st == "KADRAJ_KIRPILMASI_BELIRSIZ"
                else (255, 180, 0)
                if det.get("category") == "animal"
                else (0, 200, 0)
            )
            pin = det.get(
                "slam_pin_2d",
                {
                    "cx": int((det["bbox_xyxy"][0] + det["bbox_xyxy"][2]) / 2),
                    "cy": int((det["bbox_xyxy"][1] + det["bbox_xyxy"][3]) / 2),
                },
            )
            trust = det.get("trust_score", det.get("confidence", 0.9))
            tid = det.get("track_id", 0)
            lbl = f"[ID:{tid} T:{trust:.0%}] {det.get('description', 'INSAN')}"
            self._draw_hud_box(canvas, det["bbox_xyxy"], lbl, (pin["cx"], pin["cy"]), col)

        for det in self.cache["fire_smoke"]:
            col = (0, 20, 255) if "fire" in det.get("class_name", "") else (130, 130, 130)
            pin = det.get(
                "slam_pin_2d",
                {
                    "cx": int((det["bbox_xyxy"][0] + det["bbox_xyxy"][2]) / 2),
                    "cy": int((det["bbox_xyxy"][1] + det["bbox_xyxy"][3]) / 2),
                },
            )
            trust = det.get("trust_score", det.get("confidence", 0.85))
            tid = det.get("track_id", 0)
            lbl = f"[ID:{tid} T:{trust:.0%}] {det.get('description', 'YANGIN')}"
            self._draw_hud_box(canvas, det["bbox_xyxy"], lbl, (pin["cx"], pin["cy"]), col)

        for det in self.cache["hazard_signs"]:
            pin = det.get(
                "slam_pin_2d",
                {
                    "cx": int((det["bbox_xyxy"][0] + det["bbox_xyxy"][2]) / 2),
                    "cy": int((det["bbox_xyxy"][1] + det["bbox_xyxy"][3]) / 2),
                },
            )
            trust = det.get("trust_score", det.get("confidence", 0.88))
            tid = det.get("track_id", 0)
            lbl = f"[ID:{tid} T:{trust:.0%}] {det.get('description', 'LEVHA')}"
            self._draw_hud_box(canvas, det["bbox_xyxy"], lbl, (pin["cx"], pin["cy"]), (180, 0, 255))

        # Risk & Triyaj HUD Panelleri
        self.risk_engine.draw_risk_assessment_hud(canvas, risk_assessment)

        # Aktif Algılama (Active Perception) Manevra Komutu HUD Bandı
        if active_goals:
            g0 = active_goals[0]
            ap_banner = f"ACTIVE PERCEPTION [{g0['action']}]: {g0['reason']}"
            cv2.rectangle(canvas, (10, 58), (min(w_img - 10, 980), 88), (20, 95, 185), -1)
            cv2.putText(
                canvas,
                ap_banner[:112],
                (18, 78),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        # Telemetri Bilgisi (EMA FPS, Çıkarım Süresi ve Çözünürlük)
        elapsed_sec = max(1e-5, time.perf_counter() - t0)
        infer_ms = elapsed_sec * 1000.0
        inst_fps = 1.0 / elapsed_sec
        if self._ema_infer_ms <= 0.0:
            self._ema_infer_ms = infer_ms
            self._ema_fps = inst_fps
        else:
            self._ema_infer_ms = 0.25 * infer_ms + 0.75 * self._ema_infer_ms
            self._ema_fps = 1000.0 / max(1e-3, self._ema_infer_ms)

        hud_perf_txt = (
            f"{active_mod_label.upper()} ({w_inf}x{h_inf}) | "
            f"{self._ema_fps:.1f} FPS ({self._ema_infer_ms:.0f}ms)"
        )
        (ptw, _), _ = cv2.getTextSize(hud_perf_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 2)
        cv2.putText(
            canvas,
            hud_perf_txt,
            (max(12, w_img - ptw - 16), 44),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

        all_dets = (
            self.cache["human_animal"]
            + self.cache["fire_smoke"]
            + self.cache["hazard_signs"]
            + self.cache["structural"]
        )

        frame_report = {
            "frame_idx": frame_idx,
            "fps": round(self._ema_fps, 1),
            "instant_fps": round(inst_fps, 1),
            "inference_ms": round(infer_ms, 2),
            "avg_inference_ms": round(self._ema_infer_ms, 2),
            "infer_width": self.infer_width,
            "infer_resolution": f"{w_inf}x{h_inf}",
            "enabled_modules": list(enabled),
            "device": self.device,
            "active_module": active_mod_label,
            "risk_assessment": {k: v for k, v in risk_assessment.items() if not k.startswith("_")},
            "active_detections_count": len(all_dets),
            "active_inspection_goals": active_goals,
        }

        return canvas, frame_report

    def run_synthetic_benchmark(
        self,
        num_frames: int = 80,
        frame_width: int = 960,
        frame_height: int = 720,
    ) -> Dict[str, Any]:
        """
        Kamera veya video dosyası gerekmeksizin 960x720 Tello kareleri üzerinde
        çıkarım FPS ve gecikme (mean / p50 / p95 ms) ölçümü yapar.
        """
        rng = np.random.default_rng(42)
        base = rng.integers(55, 195, size=(frame_height, frame_width, 3), dtype=np.uint8)
        base = cv2.GaussianBlur(base, (7, 7), 1.5)
        cv2.rectangle(base, (80, 120), (360, 620), (140, 145, 150), -1)
        cv2.line(base, (420, 140), (620, 480), (25, 25, 25), 3)

        latencies_ms: List[float] = []
        t_start = time.perf_counter()
        for idx in range(max(1, int(num_frames))):
            # Optik akış ve önbellek gerçekçiliği için kareyi hafif kaydır
            frame = np.roll(base, shift=(idx % 5) * 2, axis=1)
            t_f0 = time.perf_counter()
            self.process_frame(frame, idx)
            latencies_ms.append((time.perf_counter() - t_f0) * 1000.0)
        total_elapsed = time.perf_counter() - t_start

        arr = np.array(latencies_ms, dtype=np.float64)
        mean_ms = float(np.mean(arr))
        p50_ms = float(np.percentile(arr, 50))
        p95_ms = float(np.percentile(arr, 95))
        avg_fps = len(latencies_ms) / max(1e-6, total_elapsed)

        summary = {
            "benchmark_type": "synthetic_tello_stream",
            "device": self.device,
            "mode": self.mode,
            "input_resolution": f"{frame_width}x{frame_height}",
            "infer_width": self.infer_width,
            "enabled_modules": list(self.enabled_modules),
            "processed_frames": len(latencies_ms),
            "elapsed_seconds": round(total_elapsed, 3),
            "average_fps": round(avg_fps, 1),
            "mean_inference_ms": round(mean_ms, 2),
            "p50_inference_ms": round(p50_ms, 2),
            "p95_inference_ms": round(p95_ms, 2),
            "min_inference_ms": round(float(np.min(arr)), 2),
            "max_inference_ms": round(float(np.max(arr)), 2),
        }
        print("\n" + "=" * 72)
        print("[PAWN VISION BENCHMARK SONUCU]")
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        print("=" * 72)
        return summary

    def run_video(
        self,
        source: str | int,
        output_path: Optional[str] = "outputs/SAR_VIDEO_OUTPUT.mp4",
        max_frames: Optional[int] = None,
        display: bool = False,
    ) -> Dict[str, Any]:
        """
        Bir video dosyasını veya web kamerasını baştan sona işler ve sonuç videosunu kaydeder.
        """
        cap = cv2.VideoCapture(source)
        if not cap.isOpened():
            raise RuntimeError(f"Video kaynağı açılamadı: {source}")

        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        input_fps = cap.get(cv2.CAP_PROP_FPS)
        if input_fps <= 0 or math.isnan(input_fps):
            input_fps = 30.0
        total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

        print(
            f"[VİDEO BİLGİSİ] Kaynak: {source} | Boyut: {w}x{h} | "
            f"Giriş FPS: {input_fps:.1f} | Toplam Kare: {total_frames}"
        )

        writer = None
        if output_path:
            out_p = Path(output_path)
            out_p.parent.mkdir(parents=True, exist_ok=True)
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(str(out_p), fourcc, min(30.0, input_fps), (w, h))

        frame_count = 0
        t_start = time.perf_counter()
        latencies_ms: List[float] = []

        try:
            while True:
                ret, frame = cap.read()
                if not ret:
                    break

                annotated_frame, report = self.process_frame(frame, frame_count)
                latencies_ms.append(float(report["inference_ms"]))

                if writer is not None:
                    writer.write(annotated_frame)

                if display:
                    cv2.imshow("DJI Tello SAR Master Perception Stream", annotated_frame)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        print("[BİLGİ] Kullanıcı 'q' tuşuna basarak durdurdu.")
                        break

                frame_count += 1
                if frame_count % 30 == 0:
                    recent_ms = float(np.mean(latencies_ms[-30:]))
                    avg_fps = 1000.0 / max(1e-3, recent_ms)
                    risk = report["risk_assessment"]["overall_risk_score_100"]
                    code = report["risk_assessment"]["triage_code"]
                    print(
                        f"  -> Kare {frame_count:04d} | Hız: {avg_fps:.1f} FPS ({recent_ms:.1f} ms) | "
                        f"Risk: {risk:.0f}/100 | Triyaj: {code}"
                    )

                if max_frames and frame_count >= max_frames:
                    print(f"[BİLGİ] Maksimum kare sınırına ulaşıldı: {max_frames}")
                    break

        finally:
            cap.release()
            if writer is not None:
                writer.release()
            if display:
                cv2.destroyAllWindows()

        total_elapsed = time.perf_counter() - t_start
        overall_avg_fps = frame_count / max(1e-5, total_elapsed)
        arr = np.array(latencies_ms, dtype=np.float64) if latencies_ms else np.zeros(1)

        print("\n" + "=" * 72)
        print("VİDEO İŞLEME TAMAMLANDI!")
        print(f"  Toplam İşlenen Kare : {frame_count}")
        print(f"  Toplam Süre         : {total_elapsed:.2f} saniye")
        print(f"  Ortalama Akış Hızı  : {overall_avg_fps:.1f} FPS")
        print(f"  Çıkarım Gecikmesi   : Ort {float(np.mean(arr)):.1f} ms | P95 {float(np.percentile(arr, 95)):.1f} ms")
        if output_path and Path(output_path).exists():
            print(
                f"  Kayıt Edilen Video  : {Path(output_path).resolve()} "
                f"({os.path.getsize(output_path)/1e6:.2f} MB)"
            )
        print("=" * 72)

        return {
            "source": str(source),
            "device": self.device,
            "mode": self.mode,
            "input_resolution": f"{w}x{h}",
            "infer_width": self.infer_width,
            "enabled_modules": list(self.enabled_modules),
            "output_video": str(output_path) if output_path else None,
            "processed_frames": frame_count,
            "elapsed_seconds": round(total_elapsed, 2),
            "average_fps": round(overall_avg_fps, 1),
            "mean_inference_ms": round(float(np.mean(arr)), 2),
            "p50_inference_ms": round(float(np.percentile(arr, 50)), 2),
            "p95_inference_ms": round(float(np.percentile(arr, 95)), 2),
        }

    @staticmethod
    def _draw_hud_box(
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
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.46
        thickness = 2
        (tw, th), _ = cv2.getTextSize(label, font, font_scale, thickness)
        top_y = max(th + 64, y1)
        cv2.rectangle(img, (x1, top_y - th - 10), (x1 + tw + 12, top_y), color, -1)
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


def main(argv: Optional[Sequence[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="SAR Canlı Video, Dosya İşleme ve Performans Ölçümü")
    parser.add_argument(
        "--source",
        type=str,
        default="0",
        help="Video dosyası yolu, kamera ID (ör: 0) veya 'synthetic'",
    )
    parser.add_argument(
        "--output",
        type=str,
        default="outputs/SAR_VIDEO_OUTPUT.mp4",
        help="Çıktı video dosyası yolu (boş bırakılırsa kaydetmez)",
    )
    parser.add_argument(
        "--mode",
        type=str,
        default="multiplexed",
        choices=["multiplexed", "synchronous"],
        help="İşleme modu",
    )
    parser.add_argument(
        "--infer_width",
        type=int,
        default=640,
        help="Çıkarım genişliği (ör: 640, 480, 416; 0 = tam çözünürlük)",
    )
    parser.add_argument(
        "--modules",
        type=str,
        default="all",
        help="Etkin modüller: 'all' veya virgüllü liste (human_animal,fire_smoke,hazard_signs,structural)",
    )
    parser.add_argument("--max_frames", type=int, default=None, help="Maksimum işlenecek kare sayısı")
    parser.add_argument("--display", action="store_true", help="Canlı pencerede göster")
    parser.add_argument(
        "--benchmark",
        action="store_true",
        help="Video kaydetmeden FPS ve gecikme benchmark modunda çalıştır (kaynak yoksa 960x720 sentetik akış kullanır)",
    )
    parser.add_argument("--json_out", type=str, default="", help="Benchmark/rapor JSON çıktı dosyası")
    args = parser.parse_args(argv)

    pipeline = SARVideoPipeline(
        mode=args.mode,
        infer_width=args.infer_width,
        enabled_modules=args.modules,
    )

    if args.benchmark and (args.source == "synthetic" or (args.source == "0" and not Path(args.source).exists())):
        result = pipeline.run_synthetic_benchmark(num_frames=args.max_frames or 80)
    else:
        src: str | int = int(args.source) if args.source.isdigit() else args.source
        out_video = None if (args.benchmark or not args.output) else args.output
        result = pipeline.run_video(
            source=src,
            output_path=out_video,
            max_frames=args.max_frames,
            display=args.display,
        )

    if args.json_out:
        out_json = Path(args.json_out)
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
