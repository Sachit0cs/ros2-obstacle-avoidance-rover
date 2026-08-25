"""Shared lidar preprocessing.

Everything (expert, recorder, trainer, policy) goes through scan_to_features so
the network always sees identically-shaped, identically-scaled input. If you
change the lidar in the URDF, only RANGE_MAX needs to follow - BINS stays put.
"""
import numpy as np

BINS = 32          # network input width
RANGE_MAX = 6.0    # metres; must match <range><max> in the URDF


def scan_to_features(ranges, range_max=RANGE_MAX, bins=BINS):
    """LaserScan.ranges -> (bins,) float32 in [0, 1], 1.0 = clear.

    Min-pools each angular sector, so a single close return dominates its bin.
    That is the conservative choice for collision avoidance: we never average
    an obstacle away.
    """
    r = np.asarray(ranges, dtype=np.float32)

    # lidar reports inf (nothing hit) and occasionally nan - both mean "clear"
    r = np.nan_to_num(r, nan=range_max, posinf=range_max, neginf=0.0)
    r = np.clip(r, 0.0, range_max)

    # fold the (possibly odd-length) scan into exactly `bins` sectors
    n = len(r)
    if n == 0:
        return np.ones(bins, dtype=np.float32)
    idx = np.linspace(0, n, bins + 1).astype(int)
    out = np.empty(bins, dtype=np.float32)
    for i in range(bins):
        lo, hi = idx[i], max(idx[i] + 1, idx[i + 1])
        out[i] = r[lo:hi].min()

    return (out / range_max).astype(np.float32)


def sector_mins(feat):
    """Split normalised features into (right, front_right, front, front_left, left).

    The scan spans -135..+135 deg, index 0 = rightmost. Returns the minimum
    normalised distance in each of five sectors.
    """
    b = len(feat)
    e = np.linspace(0, b, 6).astype(int)
    return tuple(feat[e[i]:e[i + 1]].min() for i in range(5))
