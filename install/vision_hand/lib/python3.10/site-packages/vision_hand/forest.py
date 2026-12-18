"""The RandomForest of hand_model.pkl as plain numpy arrays (no scikit-learn needed, e.g. on the robot).
script/export_hand_model.py writes the .npz from the pickle; predict_proba here gives the same numbers as scikit-learn
(mean of the per-tree class fractions; a sample goes left when x[feature] <= threshold, x as float32 like scikit-learn)."""
import numpy as np


class NumpyForest:
    def __init__(self, classes, roots, left, right, feature, threshold, value):
        self.classes_ = np.asarray(classes)
        self.roots, self.left, self.right = roots, left, right
        self.feature, self.threshold = feature, threshold
        s = value.sum(axis=1, keepdims=True)
        self.proba = value / np.where(s == 0, 1.0, s)       # class fractions per node
        self.n_features_in_ = int(feature.max()) + 1

    @classmethod
    def load(cls, path):
        d = np.load(path)
        return cls(d['classes'], d['roots'], d['left'], d['right'], d['feature'], d['threshold'], d['value'])

    def predict_proba(self, X):
        X = np.asarray(X, dtype=np.float32)
        out = np.zeros((X.shape[0], len(self.classes_)))
        for i, x in enumerate(X):
            for root in self.roots:
                n = root
                while self.left[n] != -1:
                    n = self.left[n] if x[self.feature[n]] <= self.threshold[n] else self.right[n]
                out[i] += self.proba[n]
            out[i] /= len(self.roots)
        return out

    def predict(self, X):
        return self.classes_[np.argmax(self.predict_proba(X), axis=1)]
