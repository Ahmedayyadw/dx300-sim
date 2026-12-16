"""Cumulative signed mechanical channels for the L25 clay replay."""

import numpy as np
from scipy.integrate import cumulative_trapezoid


def ledger(t, power):
    if not np.all(np.diff(t) > 0) or not np.isfinite(power).all():
        raise ValueError("Invalid series")
    supply = np.maximum(power, 0).sum(axis=1)
    returned = np.maximum(-power, 0).sum(axis=1)
    return cumulative_trapezoid(
        np.column_stack((supply, returned, np.minimum(supply, returned))), t, axis=0, initial=0
    )
