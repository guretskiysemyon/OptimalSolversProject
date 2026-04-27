# `disc_geometry_utils`

Utilities for circle-based geometry used by the motion-planning examples.

This module provides helpers for point classification, intersections, tangent construction, corridor reasoning, arc checks, and a few higher-level predicates that are reused by the disc-based planners.

## Overview

Use `disc_geometry_utils.py` when the geometric model is based on discs or circles instead of polygons.

Most functions operate on CGAL-backed objects from `discopygal.bindings`, especially:

- `Point_2`
- `Vector_2`
- `Segment_2`
- `Line_2`
- `FT`

## Assumptions

- Circle membership tests are usually strict unless the function name says otherwise.
- Some helpers use exact kernel predicates, while some analytic constructions use floating-point formulas.
- Several intersection helpers return pairs such as `(None, None)`, `(p, None)`, or `(p1, p2)` to represent zero, one, or two intersection points.

## Common Operations

Use `in_circle` and `on_circle` to classify a point relative to a circle.

Use `intersect_line_circle`, `intersect_segment_circle`, and `intersect_s_circles` when you need explicit geometric intersection points.

Use `all_tangent_points`, `upper_tangent`, `lower_tangent`, or `tangent_with_direction` when planning around a circular obstacle.

Use `on_arc_by_angles` or `arc_length` when working with directed motion along a circle boundary.

## API Reference

### `circle_side(point, radius, center)`

Classifies a point relative to a circle.

Returns:

- `-1` if the point is strictly inside
- `0` if the point is on the boundary
- `1` if the point is outside

### `in_circle(point, radius, center)`

Checks whether a point lies strictly inside a circle.

Returns `True` only for strict interior points. Boundary points return `False`.

### `on_circle(point, radius, center)`

Checks whether a point lies on the circle boundary.

This is useful before arc and tangent computations that assume the point already belongs to the circle.

### `in_circle_corr(point, radius, center1, center2)`

Checks whether a point lies strictly inside the radius corridor around the segment from `center1` to `center2`.

This corridor is the set of points whose distance from the segment is smaller than `radius`.

### `intersect_line_circle(line, center, radius)`

Computes the intersection of a line and a circle.

Returns:

- `(None, None)` if there is no intersection
- `(p, None)` if the line is tangent
- `(p1, p2)` if the line crosses the circle in two points

### `intersect_segment_circle(segment, center, radius)`

Computes the intersection of a segment and a circle.

This function first intersects the supporting line with the circle and then keeps only the points that lie on the segment.

### `intersect_s_circles(c0, c1, x_axis, radius)`

Computes the intersection points of two circles with the same radius.

The midpoint between the centers is used together with a perpendicular offset to recover the intersection points.

### `all_tangent_points(point, center, radius, ordered=False, x_axis=None)`

Returns all tangent points from a query point to a circle.

Returns:

- `(None, None)` if the point is inside the circle
- `(point, None)` if the point is already on the circle
- `(t1, t2)` if two tangents exist

When `ordered=True`, the function returns the upper tangent first and the lower tangent second.

### `upper_tangent(point, center, r, x_axis=None)`

Returns the upper tangent point from a query point to the circle.

This is a convenience wrapper around `all_tangent_points(..., ordered=True, ...)`.

### `lower_tangent(point, center, r, x_axis=None)`

Returns the lower tangent point from a query point to the circle.

### `s_corridor_side_segments(P, Q, s)`

Builds the two side segments of the corridor around `PQ`.

The result is a pair of segments parallel to `Segment_2(P, Q)` and shifted by distance `s` on opposite sides.

### `on_arc_by_angles(center, radius, start, end, point, clockwise)`

Checks whether a point lies on the directed arc from `start` to `end`.

Set `clockwise=True` to test the clockwise arc. Otherwise the counterclockwise arc is used.

### `arc_length(center, radius, start, end, clockwise)`

Computes the length of the directed arc from `start` to `end`.

### `orient_line_up(p, T, n_up)`

Builds an oriented line through `p` and `T` so that `n_up` lies on its positive side.

This is mainly used by higher-level planning predicates.

### `dominates(q_dominated, p_dominates, center1, center2, r, x_axis)`

Checks the module's domination relation between two points with respect to two circles.

This helper is used by higher-level motion-planning logic and depends on the upper tangent constructions.

## Example

```python
from discopygal.bindings import FT, Point_2
from disc_geometry_utils import in_circle, upper_tangent

center = Point_2(0, 0)
query = Point_2(5, 0)
radius = FT(2)

inside = in_circle(query, radius, center)
tangent = upper_tangent(query, center, radius)
```
