"""Camera-side human and hand detectors using MediaPipe."""
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from vision_person.fusion import CameraDetection, clamp01

# Upper-body & torso landmark indices in MediaPipe Pose (nose, eyes, ears, shoulders, elbows, hips, knees)
_BODY_LANDMARKS = (0, 2, 5, 7, 8, 11, 12, 13, 14, 23, 24, 25, 26)


@dataclass(frozen=True)
class HandDetection:
    """Normalized [0..1] hand box + 21 landmarks in the un-mirrored camera image."""
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    landmarks: List[Tuple[float, float]]
    label: str
    conf: float
    probs: Dict[str, float]
    is_largest: bool


class CameraPersonDetector:
    """Detects people in un-mirrored BGR frames and returns normalized CameraDetection boxes."""

    def __init__(
        self,
        enable_pose: bool = True,
        enable_face: bool = True,
        detect_width: int = 480,
        min_conf: float = 0.55,
        face_expand_ratio: float = 2.4,
    ):
        self.enable_pose = bool(enable_pose)
        self.enable_face = bool(enable_face)
        self.detect_width = max(160, int(detect_width))
        self.min_conf = float(min_conf)
        self.face_expand_ratio = max(1.0, float(face_expand_ratio))

        import mediapipe as mp  # lazy import so pure fusion tests need no mediapipe

        self._pose = (
            mp.solutions.pose.Pose(
                static_image_mode=False,
                model_complexity=0,
                min_detection_confidence=self.min_conf,
                min_tracking_confidence=0.5,
            )
            if self.enable_pose
            else None
        )
        self._face = (
            mp.solutions.face_detection.FaceDetection(
                model_selection=1,
                min_detection_confidence=self.min_conf,
            )
            if self.enable_face
            else None
        )

    def detect(self, frame_bgr: np.ndarray) -> List[CameraDetection]:
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        h, w = frame_bgr.shape[:2]
        if w > self.detect_width:
            scale = float(self.detect_width) / float(w)
            small = cv2.resize(frame_bgr, (self.detect_width, max(1, int(round(h * scale)))))
        else:
            small = frame_bgr
        rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)

        detections: List[CameraDetection] = []

        if self._pose is not None:
            res = self._pose.process(rgb)
            if res.pose_landmarks:
                lms = res.pose_landmarks.landmark
                vis = [lms[i] for i in _BODY_LANDMARKS if lms[i].visibility >= 0.45]
                if len(vis) >= 3:
                    xs = [clamp01(p.x) for p in vis]
                    ys = [clamp01(p.y) for p in vis]
                    span_x = max(xs) - min(xs)
                    pad_x = max(0.03, 0.12 * span_x)
                    mean_vis = sum(p.visibility for p in vis) / float(len(vis))
                    if mean_vis >= self.min_conf:
                        detections.append(
                            CameraDetection(
                                x_min=clamp01(min(xs) - pad_x),
                                y_min=clamp01(min(ys)),
                                x_max=clamp01(max(xs) + pad_x),
                                y_max=clamp01(max(ys)),
                                conf=min(1.0, mean_vis),
                                source="pose",
                            )
                        )

        if self._face is not None:
            fres = self._face.process(rgb)
            if fres.detections:
                for det in fres.detections:
                    score = float(det.score[0]) if det.score else 0.0
                    if score < self.min_conf:
                        continue
                    box = det.location_data.relative_bounding_box
                    bw = max(0.01, float(box.width))
                    bh = max(0.01, float(box.height))
                    cx = float(box.xmin) + 0.5 * bw
                    exp_w = bw * self.face_expand_ratio
                    detections.append(
                        CameraDetection(
                            x_min=clamp01(cx - 0.5 * exp_w),
                            y_min=clamp01(float(box.ymin)),
                            x_max=clamp01(cx + 0.5 * exp_w),
                            y_max=clamp01(min(1.0, float(box.ymin) + bh * 3.0)),
                            conf=score,
                            source="face",
                        )
                    )

        return detections

    def close(self) -> None:
        if self._pose is not None:
            self._pose.close()
        if self._face is not None:
            self._face.close()


class CameraHandDetector:
    """Detects hands and classifies Batu / Gunting / Kertas matching vision_hand."""

    def __init__(
        self,
        model_path: str,
        detect_width: int = 480,
        mirror: bool = True,
        max_hands: int = 2,
        min_det_conf: float = 0.7,
        min_trk_conf: float = 0.5,
    ):
        import mediapipe as mp
        from vision_hand.classifier import HandClassifier, normalize_landmarks, pick_largest

        self._normalize = normalize_landmarks
        self._pick_largest = pick_largest
        self._classifier = HandClassifier(model_path) if model_path else None
        self.detect_width = max(160, int(detect_width))
        self.mirror = bool(mirror)
        self.connections: Tuple[Tuple[int, int], ...] = tuple(mp.solutions.hands.HAND_CONNECTIONS)
        self._hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=max(1, int(max_hands)),
            min_detection_confidence=float(min_det_conf),
            min_tracking_confidence=float(min_trk_conf),
        )

    def detect(self, frame_bgr: np.ndarray) -> List[HandDetection]:
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        h, w = frame_bgr.shape[:2]
        if w > self.detect_width:
            scale = float(self.detect_width) / float(w)
            small = cv2.resize(frame_bgr, (self.detect_width, max(1, int(round(h * scale)))))
        else:
            small = frame_bgr
        if self.mirror:
            small = cv2.flip(small, 1)
        res = self._hands.process(cv2.cvtColor(small, cv2.COLOR_BGR2RGB))
        if not res.multi_hand_landmarks:
            return []

        boxes = [
            (
                max(p.y for p in hl.landmark) - min(p.y for p in hl.landmark),
                max(p.x for p in hl.landmark) - min(p.x for p in hl.landmark),
            )
            for hl in res.multi_hand_landmarks
        ]
        largest_idx = self._pick_largest(boxes)

        out: List[HandDetection] = []
        for idx, hl in enumerate(res.multi_hand_landmarks):
            pts_model = [(float(p.x), float(p.y)) for p in hl.landmark]
            if self._classifier is not None:
                label, conf, probs = self._classifier.predict(self._normalize(pts_model))
            else:
                label, conf, probs = "Hand", 1.0, {}

            pts_img = [(clamp01(1.0 - x if self.mirror else x), clamp01(y)) for x, y in pts_model]
            xs = [x for x, _ in pts_img]
            ys = [y for _, y in pts_img]
            pad_x = max(0.015, 0.08 * (max(xs) - min(xs)))
            pad_y = max(0.015, 0.08 * (max(ys) - min(ys)))
            out.append(
                HandDetection(
                    x_min=clamp01(min(xs) - pad_x),
                    y_min=clamp01(min(ys) - pad_y),
                    x_max=clamp01(max(xs) + pad_x),
                    y_max=clamp01(max(ys) + pad_y),
                    landmarks=pts_img,
                    label=label,
                    conf=float(conf),
                    probs=probs,
                    is_largest=(idx == largest_idx),
                )
            )
        return out

    def close(self) -> None:
        if self._hands is not None:
            self._hands.close()
