from dataclasses import dataclass
import math
from typing import Optional


def hand_bearing_rad(x: float, hfov_deg: float = 70.0, mirrored: bool = True) -> float:
    """Convert normalized horizontal image coordinate x in [0, 1] to robot bearing (rad, + = left).

    /opt/raisa/vision/service.py mirrors frames horizontally (selfie view), so x > 0.5
    corresponds to the robot's left side (+yaw in ROS).
    """
    x_clamped = max(0.0, min(1.0, float(x)))
    dx = (x_clamped - 0.5) if mirrored else (0.5 - x_clamped)
    half_fov = math.radians(max(1.0, min(170.0, float(hfov_deg)))) * 0.5
    focal = 0.5 / math.tan(half_fov)
    return math.atan2(dx, focal)


@dataclass(frozen=True)
class GestureReading:
    """Stabilized gesture snapshot ready for ROS publishing."""

    gesture: str
    raw_gesture: str
    present: bool
    stable: bool
    x: float
    y: float
    hold_s: float


class GestureStabilizer:
    """Debounce and flicker-tolerant filter for discrete hand gesture streams."""

    def __init__(
        self,
        hold_s: float = 0.5,
        gap_tolerance_s: float = 0.35,
        ema_alpha: float = 0.6,
    ) -> None:
        self._hold_s = max(0.0, float(hold_s))
        self._gap_s = max(0.0, float(gap_tolerance_s))
        self._alpha = max(0.05, min(1.0, float(ema_alpha)))
        self._cand: Optional[str] = None
        self._cand_start: float = 0.0
        self._last_seen: float = 0.0
        self._x: float = 0.5
        self._y: float = 0.5

    def update(
        self,
        present: bool,
        gesture: Optional[str],
        x: float,
        y: float,
        now: float,
    ) -> GestureReading:
        raw = str(gesture).strip() if (present and gesture) else ""
        nx = max(0.0, min(1.0, float(x)))
        ny = max(0.0, min(1.0, float(y)))

        if raw:
            if raw == self._cand:
                self._last_seen = now
                self._x += self._alpha * (nx - self._x)
                self._y += self._alpha * (ny - self._y)
            else:
                self._cand = raw
                self._cand_start = now
                self._last_seen = now
                self._x = nx
                self._y = ny
        elif self._cand is not None:
            if (now - self._last_seen) > self._gap_s:
                self._cand = None
                self._cand_start = 0.0

        hold_elapsed = max(0.0, now - self._cand_start) if self._cand else 0.0
        stable = bool(self._cand and hold_elapsed >= self._hold_s)
        return GestureReading(
            gesture=self._cand or "",
            raw_gesture=raw,
            present=bool(present),
            stable=stable,
            x=self._x if self._cand else 0.5,
            y=self._y if self._cand else 0.5,
            hold_s=hold_elapsed,
        )

