"""Hand class from MediaPipe landmarks: the same 42 features as handpose/inference_simple.py (wrist-relative x,y, scaled to |max| = 1)
and the same RandomForest (hand_model.pkl). No ROS and no MediaPipe in here, so it is unit-tested with the model's own dataset."""
import os
import pickle
from typing import List, Sequence, Tuple

DEFAULT_CLASS_NAMES = ['Batu', 'Gunting', 'Kertas']      # class id 0, 1, 2


def normalize_landmarks(points: Sequence[Tuple[float, float]]) -> List[float]:
    """points = 21 (x, y) landmarks. Same maths as inference_simple.normalize_landmarks."""
    if len(points) != 21:
        raise ValueError('need 21 landmarks, got %d' % len(points))
    bx, by = points[0]
    flat = []
    for x, y in points:
        flat.append(x - bx)
        flat.append(y - by)
    m = max(abs(v) for v in flat)
    if m == 0:
        return [0.0] * 42
    return [v / m for v in flat]


def pick_largest(boxes: Sequence[Tuple[float, float]]) -> int:
    """index of the biggest hand, boxes = [(height, width), ...] as fractions of the frame (-1 for no hand).
    With several hands in view (a hand resting at the side, a raised palm) the raised palm is the one held up to the robot, which is the biggest."""
    best, area = -1, -1.0
    for i, (h, w) in enumerate(boxes):
        if h * w > area:
            best, area = i, h * w
    return best


class HandClassifier:
    def __init__(self, model_path: str, class_names: Sequence[str] = DEFAULT_CLASS_NAMES):
        path = os.path.expanduser(model_path)
        if path.endswith('.npz'):             # numpy export of the forest (script/export_hand_model.py): no scikit-learn needed
            from vision_hand.forest import NumpyForest
            self.model = NumpyForest.load(path)
        else:
            with open(path, 'rb') as f:
                self.model = pickle.load(f)   # the user's own scikit-learn model; only sklearn / numpy classes are in it
        self.class_names = list(class_names)
        classes = [int(c) for c in self.model.classes_]
        if max(classes) >= len(self.class_names):
            raise ValueError('model has class id %d but only %d class names are given' % (max(classes), len(self.class_names)))
        self._classes = classes

    def predict(self, features: Sequence[float]):
        """-> (label, confidence, {label: probability})"""
        proba = self.model.predict_proba([list(features)])[0]
        probs = {self.class_names[c]: float(p) for c, p in zip(self._classes, proba)}
        label = max(probs, key=probs.get)
        return label, probs[label], probs
