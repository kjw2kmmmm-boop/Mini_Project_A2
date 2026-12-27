"""Team USB detector's highest-confidence-per-class selection.

Keep all RC detections for the existing ambiguity gate; select only the best
valid projected point per kind for diagnostic topics.
"""
from math import isfinite


def ranked_indices(confidences):
    return sorted((i for i, c in enumerate(confidences) if isfinite(float(c))),
                  key=lambda i: -float(confidences[i]))


def claim_kind(kind, picked):
    if kind not in ('rc', 'dummy') or kind in picked:
        return False
    picked.add(kind)
    return True
