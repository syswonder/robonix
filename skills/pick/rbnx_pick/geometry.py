"""Validation for numeric task policy fields."""
import numpy as np


def finite_vector(value, size, name):
    raw = np.asarray(value, dtype=object)
    if any(
        isinstance(item, (bool, np.bool_))
        or not isinstance(item, (int, float, np.integer, np.floating))
        for item in raw.flat
    ):
        raise ValueError(f"{name} must contain {size} finite numbers")
    array = np.asarray(value, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f"{name} must contain {size} finite numbers")
    return array
