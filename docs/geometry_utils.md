# `geometry_utils`

Shared geometry helpers used by both disc and square solvers.

Disc-specific helpers live in `disc_geometry_utils.py`.
Square-specific helpers live in `square_geometry_utils.py`.

## Shared Symbols

### `Line_2`

Alias for `Ker.Line_2`.

### `point_on_segment(segment, point)`

Checks whether a collinear point lies inside a segment's bounding box, with a
small tolerance. Callers should only use it after establishing that the point is
on the segment's supporting line.
