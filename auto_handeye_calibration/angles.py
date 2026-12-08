# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Angle wrap-around helpers (pure, no ROS).

Joint space
-----------
* ``revolute`` joints report an absolute (possibly multi-turn) angle, so the real
  travel between two values is the plain difference.  If the limits span more
  than 360 deg (e.g. CRX J3 +-270, J4 +-190, J6 +-225) several equivalent values
  (``q + 2*pi*k``) reach the same pose; ``closest_equivalent`` picks the one that
  is inside the limits and closest to a reference configuration, so a goal never
  asks for a needless full turn and never for a value the joint cannot reach in
  one continuous move.
* ``continuous`` joints have no limits; travel is the wrapped difference.

Cartesian side
--------------
Orientation maths is done with rotation matrices / quaternions only; Euler-like
numbers are only shown to people and are wrapped to (-180, 180] with ``wrap_deg``.
"""
from __future__ import annotations

import math
from typing import Optional

TWO_PI = 2.0 * math.pi


def wrap_pi(a: float) -> float:
    """Wrap to (-pi, pi]."""
    r = math.remainder(a, TWO_PI)  # [-pi, pi]
    return math.pi if r <= -math.pi else r


def wrap_deg(a: float) -> float:
    """Wrap degrees to (-180, 180]."""
    r = math.remainder(a, 360.0)
    return 180.0 if r <= -180.0 else r


def _limits_known(lower: Optional[float], upper: Optional[float]) -> bool:
    return lower is not None and upper is not None and not (math.isnan(lower) or math.isnan(upper))


def closest_equivalent(
    value: float,
    ref: float,
    lower: Optional[float] = None,
    upper: Optional[float] = None,
    continuous: bool = False,
    eps: float = 1e-9,
) -> float:
    """Return ``value + 2*pi*k`` closest to ``ref`` (and within [lower, upper] for revolute joints).

    * continuous joints: no limits -> nearest equivalent to ``ref``.
    * revolute with unknown limits (``None`` or NaN): returned unchanged (no assumption possible).
    * revolute with known limits: nearest equivalent inside the limits; if none is
      inside, the value is returned unchanged (the caller's limit/jump check rejects it).
      An infinite limit means "unlimited on that side".
    * non-finite ``value`` (NaN / inf) or NaN ``ref``: returned unchanged (never raises, never
      hangs); a NaN value then fails the caller's ``lo <= v <= hi`` limit check.

    ``k`` is computed directly (O(1)), so huge or infinite limits cost nothing.  Ties
    (``ref`` exactly half-way between two candidates) go to the smaller ``k``.
    """
    if not math.isfinite(value) or math.isnan(ref):
        return value
    if continuous:
        if math.isinf(ref):
            return value
        return ref + wrap_pi(value - ref)
    if not _limits_known(lower, upper):
        return value
    # Allowed k range; None = unbounded on that side.
    k_lo = None if lower == -math.inf else math.ceil((lower - eps - value) / TWO_PI) if lower != math.inf else None
    k_hi = None if upper == math.inf else math.floor((upper + eps - value) / TWO_PI) if upper != -math.inf else None
    if lower == math.inf or upper == -math.inf or (k_lo is not None and k_hi is not None and k_lo > k_hi):
        return value  # no equivalent inside the limits

    def clamp(k: int) -> int:
        if k_lo is not None and k < k_lo:
            k = k_lo
        if k_hi is not None and k > k_hi:
            k = k_hi
        return k

    if math.isinf(ref):  # unlimited toward ref -> undefined; otherwise the limit nearest ref
        side_k = k_hi if ref > 0 else k_lo
        return value if side_k is None else value + side_k * TWO_PI
    # |value + 2*pi*k - ref| is convex in k: the best k is floor or ceil of t, clamped.
    t = (ref - value) / TWO_PI
    best = None
    for k in sorted({clamp(math.floor(t)), clamp(math.ceil(t))}):
        c = value + k * TWO_PI
        if best is None or abs(c - ref) < abs(best - ref):
            best = c
    return best


def joint_travel(a: float, b: float, continuous: bool = False) -> float:
    """Signed travel from b to a: wrapped for continuous joints, plain for revolute/prismatic."""
    d = a - b
    return wrap_pi(d) if continuous else d
