#!/usr/bin/env python3
"""PC: turn hand_model.pkl (scikit-learn RandomForest) into a numpy .npz that needs no scikit-learn (for the robot).
   python3 script/export_hand_model.py [hand_model.pkl] [hand_model.npz]      (run it with the handpose venv python)
It checks the result against scikit-learn on the model's own dataset before it writes anything."""
import csv
import os
import pickle
import sys

import numpy as np

H = os.path.expanduser('~/Documents/project/handpose')
src = sys.argv[1] if len(sys.argv) > 1 else H + '/hand_model.pkl'
dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'hand_model.npz')
model = pickle.load(open(src, 'rb'))
roots, left, right, feat, thr, val = [], [], [], [], [], []
off = 0
for est in model.estimators_:
    t = est.tree_
    roots.append(off)
    left.append(np.where(t.children_left < 0, -1, t.children_left + off))
    right.append(np.where(t.children_right < 0, -1, t.children_right + off))
    feat.append(t.feature); thr.append(t.threshold); val.append(t.value[:, 0, :])
    off += t.node_count
arr = dict(classes=model.classes_, roots=np.array(roots), left=np.concatenate(left).astype(np.int32), right=np.concatenate(right).astype(np.int32),
           feature=np.concatenate(feat).astype(np.int32), threshold=np.concatenate(thr).astype(np.float64), value=np.concatenate(val).astype(np.float64))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'vision_hand'))
from vision_hand.forest import NumpyForest  # noqa: E402
nf = NumpyForest(**arr)
rows = list(csv.reader(open(H + '/dataset.csv')))
X = np.array([[float(v) for v in r[1:]] for r in rows])
a, b = model.predict_proba(X), nf.predict_proba(X)
err = float(np.abs(a - b).max())
print('rows %d, max |sklearn - numpy| probability difference: %.2e, same class on %d/%d' % (len(X), err, int((a.argmax(1) == b.argmax(1)).sum()), len(X)))
if err > 1e-6:
    sys.exit('numpy forest does not match scikit-learn: nothing written')
os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
np.savez_compressed(dst, **arr)
print('wrote', os.path.abspath(dst), '%d KB' % (os.path.getsize(dst) // 1024))
