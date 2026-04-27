"""Shared low-level geometry helpers used across example modules."""

from discopygal.bindings import Point_2, Segment_2
from discopygal.bindings import Ker


Line_2 = Ker.Line_2  # Missing in discopygal bindings init.
EPSILON = 1e-10


def point_on_segment(segment: Segment_2, point: Point_2) -> bool:
    """Return whether a collinear point lies within a segment's bounds.

    Args:
        segment: Segment whose axis-aligned bounding box is tested.
        point: Point assumed to lie on the segment's supporting line.

    Returns:
        ``True`` if ``point`` falls between the segment endpoints in both x
        and y coordinates, with ``EPSILON`` tolerance. Otherwise returns
        ``False``.

    Note:
        This helper does not test collinearity. Callers are expected to ensure
        that ``point`` lies on the supporting line before using it.
    """
    source = segment.source()
    target = segment.target()

    x_between = (
        min(source.x(), target.x()) - EPSILON
        <= point.x()
        <= max(source.x(), target.x()) + EPSILON
    )
    y_between = (
        min(source.y(), target.y()) - EPSILON
        <= point.y()
        <= max(source.y(), target.y()) + EPSILON
    )

    return x_between and y_between
