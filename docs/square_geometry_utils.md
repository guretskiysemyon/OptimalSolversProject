# `square_geometry_utils`

Utilities for axis-aligned square geometry used by the motion-planning examples.

This module provides helpers for square membership tests, square intersections, corridor checks, boundary traversal, and point-ordering rules used by the square-based planners.

## Overview

Use `square_geometry_utils.py` when robot footprints or forbidden regions are represented as axis-aligned squares.

Most functions operate on CGAL-backed objects from `discopygal.bindings`, especially:

- `Point_2`
- `Vector_2`
- `Segment_2`
- `Polygon_2`
- `FT`

## Assumptions

- Squares are represented by a center point and a half-side length called `radius`.
- The module assumes the squares are axis aligned.
- Some routines use exact line arithmetic, while others rely on direct coordinate comparisons.

## Common Operations

Use `in_square`, `on_square_boundary`, and `is_corner_of_square` to classify points relative to a square.

Use `create_square`, `intersect_square_area`, and `intersect_square_segment_exact` when you need explicit square geometry constructions or intersections.

Use `in_square_corr` or `in_square_corr_2` to test whether a point-square belongs to the corridor induced by two centers.

Use `closest_traverse_point`, `vertices_on_way`, and `upper_tangent_square` when planning motion around a square obstacle.

## API Reference

### `is_axis_alignes_square(square)`

Checks whether a polygon is an axis-aligned square.

The function verifies that the polygon has four equal edges and that those edges are split between horizontal and vertical directions.

### `point_in_polygon(polygon, point)`

Checks whether a point lies strictly inside a polygon.

Points on the boundary are treated as outside.

### `in_square(p, center, radius)`

Checks whether a point lies strictly inside an axis-aligned square.

This is a strict test. Boundary points are not considered inside.

### `on_square_boundary(point, center, radius)`

Checks whether a point lies on the boundary of the square centered at `center`.

### `is_corner_of_square(point, center, radius)`

Checks whether a point is one of the four square vertices.

### `create_square(center, radius)`

Builds the square polygon centered at `center`.

The output polygon uses the module's standard vertex ordering for later edge and traversal operations.

### `intersect_square_area(c0, c1, radius)`

Computes the overlap of two equal axis-aligned squares.

Returns:

- `[]` for no overlap
- one point for a single touching point
- two points for a shared segment
- four points for a rectangular overlap region

### `intersect_lines_exact(line1, line2)`

Computes the exact intersection point of two lines.

Returns `None` when the lines are parallel.

### `intersect_segments_exact(segment1, segment2)`

Computes the exact intersection point of two segments when it exists.

This helper first intersects the supporting lines and then checks whether the result lies on both segments.

### `intersect_square_segment_exact(center, radius, seg)`

Computes the boundary intersection of a square and a segment using exact arithmetic.

This is useful when a path exits a square obstacle and a stable exact intersection point is needed.

### `in_square_corr(point, radius, center1, center2)`

Checks whether the open square centered at `point` participates in the corridor induced by `center1` and `center2`.

This version uses interval clipping on the center segment.

### `in_square_corr_2(point, radius, center1, center2)`

Alternative corridor test using a constructed square polygon and diagonal intersections.

This is a second implementation of the same idea and can be useful for cross-checking behavior.

### `closest_traverse_point(point, center, radius, CW=False)`

Returns the closest square vertex reachable from a query point in the selected traversal direction.

Returns `None` when the point lies strictly inside the square.

### `upper_tangent_square(point, center, radius, n_up=None)`

Chooses the higher traversal contact point from a query point to a square.

The function compares the clockwise and counterclockwise traversal candidates and keeps the upper one.

### `vertices_on_way(center_avoid, radius, start, target, CW=False)`

Builds the list of boundary vertices visited while moving from `start` to `target` around a square obstacle.

This helper is useful for constructing piecewise-linear detours around the square boundary.

### `upper_intersect_square_point(c0, c1, r, n_up=None)`

Chooses the upper point from the intersection shape of two equal squares.

This helper is mainly used when the square overlap has multiple candidate points and one must be selected relative to an "up" direction.

### `top_vertex(center, radius, n_up=None)`

Returns the top square vertex with respect to the given up direction.

### `is_right(p1, p2, p3)`

Checks whether `p1` lies strictly to the right of the directed ray `p2 -> p3`.

### `is_left(p1, p2, p3)`

Checks whether `p1` lies strictly to the left of the directed ray `p2 -> p3`.

## Example

```python
from discopygal.bindings import FT, Point_2
from square_geometry_utils import create_square, in_square, top_vertex

center = Point_2(0, 0)
radius = FT(2)
query = Point_2(1, 1)

square = create_square(center, radius)
inside = in_square(query, center, radius)
top = top_vertex(center, radius)
```
