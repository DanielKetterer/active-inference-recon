"""Exact area of a disk intersected with axis-aligned rectangles (N3).

The camera footprint is a disk; search sub-cells are squares. The fraction
of a sub-cell the footprint covers is the probability that a target placed
uniformly in it is seen. Exactness matters because the attribution is an
expectation of this area over the position belief: a quadrature-of-points
area is a step function of position and spoils that expectation.

A(x, y) = area of {u^2 + v^2 <= r^2, u <= x, v <= y}, in closed form from
S(u) = (u sqrt(r^2 - u^2) + r^2 asin(u / r)) / 2 (the antiderivative of the
half-chord), then inclusion-exclusion over the rectangle's corners.
"""

import numpy as np


def _S(u, r):
    u = np.clip(u, -r, r)
    return 0.5 * (u * np.sqrt(np.maximum(r * r - u * u, 0.0)) + r * r * np.arcsin(u / r))


def quadrant_area(x, y, r):
    """Area of the disk (center 0, radius r) with u <= x and v <= y."""
    x = np.clip(np.asarray(x, float), -r, r)
    y = np.clip(np.asarray(y, float), -r, r)
    a = np.sqrt(np.maximum(r * r - y * y, 0.0))      # |u| <= a is where the chord exceeds |y|
    pos = y >= 0
    # [-r, -a]: full chord if y >= 0, nothing if y < 0
    x1 = np.minimum(x, -a)
    i1 = np.where(pos, 2.0 * (_S(x1, r) - _S(-r, r)), 0.0)
    # [-a, a]: chord from -h to y, i.e. y + h
    x2 = np.minimum(x, a)
    i2 = np.where(x > -a, y * (x2 + a) + _S(x2, r) - _S(-a, r), 0.0)
    # [a, r]: full chord if y >= 0
    i3 = np.where(pos & (x > a), 2.0 * (_S(x, r) - _S(a, r)), 0.0)
    return i1 + i2 + i3


def disk_rect_area(cx, cy, r, x0, y0, x1, y1):
    """Area of the disk (center (cx, cy), radius r) inside [x0, x1] x [y0, y1].
    Broadcasts over all arguments."""
    X0, X1 = np.asarray(x0) - cx, np.asarray(x1) - cx
    Y0, Y1 = np.asarray(y0) - cy, np.asarray(y1) - cy
    return (quadrant_area(X1, Y1, r) - quadrant_area(X0, Y1, r)
            - quadrant_area(X1, Y0, r) + quadrant_area(X0, Y0, r))
