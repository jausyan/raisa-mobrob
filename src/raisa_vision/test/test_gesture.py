import math
import numpy as np

from raisa_vision.gesture_filter import GestureStabilizer, hand_bearing_rad
from raisa_vision.gst_streamer import annotate_hand_frame


def test_hand_bearing_mirrored_and_unmirrored() -> None:
    assert abs(hand_bearing_rad(0.5, hfov_deg=70.0, mirrored=True)) < 1e-9
    # Mirrored (service.py): x > 0.5 means person is on robot's left -> positive ROS bearing.
    assert hand_bearing_rad(0.8, hfov_deg=70.0, mirrored=True) > 0.0
    assert hand_bearing_rad(0.2, hfov_deg=70.0, mirrored=True) < 0.0
    # Unmirrored: x < 0.5 means robot's left -> positive ROS bearing.
    assert hand_bearing_rad(0.2, hfov_deg=70.0, mirrored=False) > 0.0
    assert abs(hand_bearing_rad(1.0, hfov_deg=70.0, mirrored=True) - math.radians(35.0)) < 1e-6


def test_gesture_stabilizer_hold_and_flicker_tolerance() -> None:
    st = GestureStabilizer(hold_s=0.5, gap_tolerance_s=0.35, ema_alpha=1.0)

    r = st.update(True, "open_palm", 0.60, 0.40, now=1.0)
    assert r.gesture == "open_palm" and not r.stable

    # Brief 1-frame dropout (0.2 s <= 0.35 s) must NOT reset the hold timer.
    r = st.update(False, None, 0.50, 0.50, now=1.2)
    assert r.gesture == "open_palm" and not r.stable

    r = st.update(True, "open_palm", 0.65, 0.42, now=1.6)
    assert r.gesture == "open_palm" and r.stable
    assert abs(r.x - 0.65) < 1e-6

    # Short flicker while already stable keeps the lock.
    r = st.update(True, None, 0.70, 0.45, now=1.8)
    assert r.gesture == "open_palm" and r.stable

    # After gap_tolerance_s expires, gesture clears.
    r = st.update(False, None, 0.50, 0.50, now=2.1)
    assert r.gesture == "" and not r.stable


def test_gesture_stabilizer_switch_resets_hold() -> None:
    st = GestureStabilizer(hold_s=0.5, gap_tolerance_s=0.35, ema_alpha=1.0)
    st.update(True, "point", 0.6, 0.5, now=1.0)
    st.update(True, "point", 0.6, 0.5, now=1.6)
    r = st.update(True, "victory", 0.6, 0.5, now=1.7)
    assert r.gesture == "victory" and not r.stable
    r = st.update(True, "victory", 0.6, 0.5, now=2.25)
    assert r.gesture == "victory" and r.stable


def test_annotate_hand_frame() -> None:
    blank = np.zeros((540, 960, 3), dtype=np.uint8)
    out_none = annotate_hand_frame(blank, None, 0.5, 0.5, "", "", False, 0.0, 0.0)
    assert out_none.shape == blank.shape and int(out_none.sum()) > 0

    box = {"x": 0.4, "y": 0.2, "w": 0.2, "h": 0.3}
    out_hand = annotate_hand_frame(blank, box, 0.5, 0.35, "open_palm", "open_palm", True, 0.7, 0.1)
    assert out_hand.shape == blank.shape and int(out_hand.sum()) > int(out_none.sum())

