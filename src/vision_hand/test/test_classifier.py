import csv
import os

import pytest

from vision_hand.classifier import HandClassifier, normalize_landmarks

MODEL = os.path.expanduser('~/Documents/project/handpose/hand_model.pkl')
DATA = os.path.expanduser('~/Documents/project/handpose/dataset.csv')
have_model = os.path.exists(MODEL) and os.path.exists(DATA)


def test_normalize_matches_the_inference_script():
    pts = [(0.5 + 0.01 * i, 0.6 - 0.02 * i) for i in range(21)]
    f = normalize_landmarks(pts)
    assert len(f) == 42 and f[0] == 0.0 and f[1] == 0.0          # the wrist is the origin
    assert max(abs(v) for v in f) == pytest.approx(1.0)           # scaled so the largest |value| is 1


def test_normalize_degenerate_and_wrong_size():
    assert normalize_landmarks([(0.3, 0.3)] * 21) == [0.0] * 42
    with pytest.raises(ValueError):
        normalize_landmarks([(0.0, 0.0)] * 20)


@pytest.mark.skipif(not have_model, reason='hand_model.pkl / dataset.csv not on this machine')
def test_model_classifies_its_dataset_and_kertas_is_class_2():
    clf = HandClassifier(MODEL)
    rows = list(csv.reader(open(DATA)))
    seen = {}
    for r in rows[::10]:
        label, conf, probs = clf.predict([float(v) for v in r[1:]])
        want = ['Batu', 'Gunting', 'Kertas'][int(float(r[0]))]
        seen.setdefault(want, []).append(label == want)
        assert 0.3 <= conf <= 1.0 and abs(sum(probs.values()) - 1.0) < 1e-6
    for want, ok in seen.items():
        assert sum(ok) / len(ok) > 0.95, want
    assert set(seen) == {'Batu', 'Gunting', 'Kertas'}


@pytest.mark.skipif(not have_model, reason='no model')
def test_class_name_count_is_checked():
    with pytest.raises(ValueError):
        HandClassifier(MODEL, ['Batu', 'Gunting'])


@pytest.mark.skipif(not have_model, reason='no model')
def test_numpy_export_gives_the_same_answers_as_the_pickle(tmp_path):
    import subprocess, sys
    out = tmp_path / 'm.npz'
    script = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'script', 'export_hand_model.py')
    r = subprocess.run([sys.executable, script, MODEL, str(out)], capture_output=True, text=True)
    if 'sklearn' in r.stderr or 'No module' in r.stderr:
        pytest.skip('scikit-learn not installed here')
    assert r.returncode == 0, r.stderr
    a, b = HandClassifier(MODEL), HandClassifier(str(out))
    for row in list(csv.reader(open(DATA)))[::25]:
        f = [float(v) for v in row[1:]]
        la, ca, _ = a.predict(f)
        lb, cb, _ = b.predict(f)
        assert la == lb and abs(ca - cb) < 1e-6


def test_pick_largest_hand_takes_the_raised_palm():
    from vision_hand.classifier import pick_largest
    assert pick_largest([]) == -1
    assert pick_largest([(0.09, 0.07), (0.15, 0.12)]) == 1          # a small hand at the side and the raised palm
    assert pick_largest([(0.2, 0.15)]) == 0
