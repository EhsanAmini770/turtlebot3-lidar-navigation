import numpy as np
from typing import Iterable, List


def systematic_resample(weights: Iterable[float]) -> List[int]:
    """
    Systematic (SUS) resampling. Returns sampled indices.
    """
    w = np.asarray(list(weights), dtype=np.float64)
    n = len(w)
    if n == 0:
        return []

    s = w.sum()
    if s == 0:
        w[:] = 1.0 / n
    else:
        w = w / s

    cdf = np.cumsum(w)
    u0 = np.random.uniform(0, 1 / n)
    step = 1 / n

    idxs: List[int] = []
    i = 0
    for j in range(n):
        u = u0 + j * step
        while i < n - 1 and u > cdf[i]:
            i += 1
        idxs.append(i)
    return idxs


__all__ = ['systematic_resample']
