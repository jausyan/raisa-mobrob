from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class FaceBox:
    """Normalized face bounding box in [0.0, 1.0] image coordinates."""

    cx: float
    cy: float
    w: float
    h: float

    @property
    def area(self) -> float:
        return max(0.0, self.w) * max(0.0, self.h)


def _iou(a: FaceBox, b: FaceBox) -> float:
    ax0, ay0 = a.cx - a.w * 0.5, a.cy - a.h * 0.5
    ax1, ay1 = a.cx + a.w * 0.5, a.cy + a.h * 0.5
    bx0, by0 = b.cx - b.w * 0.5, b.cy - b.h * 0.5
    bx1, by1 = b.cx + b.w * 0.5, b.cy + b.h * 0.5

    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    union = a.area + b.area - inter
    return inter / union if union > 0.0 else 0.0


class FaceLockTracker:
    """Locks onto the largest face and tracks it without jumping to other faces."""

    def __init__(
        self,
        max_jump: float = 0.28,
        min_iou: float = 0.15,
        stale_sec: float = 0.25,
        lock_hold_sec: float = 0.8,
        ema_alpha: float = 0.6,
    ) -> None:
        self.max_jump = max_jump
        self.min_iou = min_iou
        self.stale_sec = stale_sec
        self.lock_hold_sec = lock_hold_sec
        self.ema_alpha = ema_alpha
        self._locked: Optional[FaceBox] = None
        self._last_seen: float = 0.0

    def update(self, boxes: list[FaceBox], now: float) -> Optional[FaceBox]:
        if self._locked is None:
            if not boxes:
                return None
            self._locked = max(boxes, key=lambda b: b.area)
            self._last_seen = now
            return self._locked

        locked = self._locked
        ref_w = max(locked.w, 1e-4)
        candidates: list[tuple[float, FaceBox]] = []
        for b in boxes:
            dist = math.hypot(b.cx - locked.cx, b.cy - locked.cy)
            scale = b.w / ref_w
            if (dist <= self.max_jump or _iou(b, locked) >= self.min_iou) and 0.35 <= scale <= 2.8:
                candidates.append((dist, b))

        if candidates:
            _, best = min(candidates, key=lambda item: item[0])
            a = self.ema_alpha
            self._locked = FaceBox(
                cx=a * best.cx + (1.0 - a) * locked.cx,
                cy=a * best.cy + (1.0 - a) * locked.cy,
                w=a * best.w + (1.0 - a) * locked.w,
                h=a * best.h + (1.0 - a) * locked.h,
            )
            self._last_seen = now
            return self._locked

        elapsed = now - self._last_seen
        if elapsed <= self.stale_sec:
            return self._locked
        if elapsed <= self.lock_hold_sec:
            # Keep target reserved briefly so a short occlusion won't hijack lock.
            return None

        self._locked = None
        if boxes:
            self._locked = max(boxes, key=lambda b: b.area)
            self._last_seen = now
            return self._locked
        return None
