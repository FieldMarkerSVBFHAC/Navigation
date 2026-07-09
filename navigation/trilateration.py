"""2D position from UWB anchor ranges - no numpy dependency.

Your field has 2 fixed anchors + 1 mobile tag on the rover, not 3 fixed
anchors - that's bilateration, not trilateration, and it's fundamentally
ambiguous: 2 circles intersect at up to 2 points, mirrored across the line
through the anchors. bilaterate() below resolves the ambiguity with a
configurable assumption (which side of the anchor baseline the field is
on) - get that assumption wrong and every position will be mirror-flipped.

trilaterate() (exact, unambiguous) is kept for if/when a 3rd fixed anchor
is added - strongly recommended over relying on the side assumption.
"""
import math


def bilaterate(
    anchors: list[tuple[float, float]],
    ranges: list[float],
    prefer_positive_side: bool = True,
) -> tuple[float, float] | None:
    """anchors/ranges: exactly 2 each. Returns one of the (up to) 2 intersection
    points, choosing the one on the +side (prefer_positive_side=True) or -side
    of the line from anchor 1 to anchor 2 (left-hand normal, i.e. rotate the
    anchor1->anchor2 vector +90 degrees to get the "positive side" direction).
    Returns None if the circles don't intersect (ranges inconsistent with the
    anchor spacing) or the anchors are coincident.
    """
    if len(anchors) != 2 or len(ranges) != 2:
        raise ValueError("bilaterate() needs exactly 2 anchors and 2 ranges")

    (x1, y1), (x2, y2) = anchors
    r1, r2 = ranges

    dx, dy = x2 - x1, y2 - y1
    d = math.hypot(dx, dy)
    if d < 1e-9:
        return None  # anchors coincide

    # Standard circle-circle intersection.
    a = (r1**2 - r2**2 + d**2) / (2 * d)
    h_sq = r1**2 - a**2
    if h_sq < 0:
        return None  # circles don't intersect - ranges inconsistent with anchor spacing
    h = math.sqrt(h_sq)

    # Point on the baseline at distance `a` from anchor 1.
    xm = x1 + a * dx / d
    ym = y1 + a * dy / d

    # The two candidate points are offset perpendicular to the baseline.
    offset_x = -h * dy / d
    offset_y = h * dx / d

    positive = (xm + offset_x, ym + offset_y)
    negative = (xm - offset_x, ym - offset_y)

    return positive if prefer_positive_side else negative


def trilaterate(anchors: list[tuple[float, float]], ranges: list[float]) -> tuple[float, float] | None:
    """anchors/ranges: exactly 3 each, matched by index. Unambiguous, unlike
    bilaterate(). Returns (x, y) or None if singular (anchors collinear)."""
    if len(anchors) != 3 or len(ranges) != 3:
        raise ValueError("trilaterate() needs exactly 3 anchors and 3 ranges")

    (x1, y1), (x2, y2), (x3, y3) = anchors
    d1, d2, d3 = ranges

    # Linearize by subtracting the circle equation for anchor 1 from anchors 2 and 3:
    # 2(x2-x1)x + 2(y2-y1)y = d1^2 - d2^2 + x2^2 - x1^2 + y2^2 - y1^2   (and same for 3)
    a11 = 2 * (x2 - x1)
    a12 = 2 * (y2 - y1)
    b1 = d1**2 - d2**2 + x2**2 - x1**2 + y2**2 - y1**2

    a21 = 2 * (x3 - x1)
    a22 = 2 * (y3 - y1)
    b2 = d1**2 - d3**2 + x3**2 - x1**2 + y3**2 - y1**2

    det = a11 * a22 - a12 * a21
    if abs(det) < 1e-9:
        return None  # anchors are collinear (or duplicated) - no unique solution

    x = (b1 * a22 - b2 * a12) / det
    y = (a11 * b2 - a21 * b1) / det
    return (x, y)
