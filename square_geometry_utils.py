"""Helpers for square-based geometry predicates and constructions.

The functions in this module operate on axis-aligned squares and provide
intersection, corridor, traversal, and ordering utilities built on top of the
Discopygal/CGAL bindings.
"""

from discopygal.bindings import Ker, FT, Point_2, Segment_2, Vector_2, Circle_2, Result, Polygon_2, CGALPY
from geometry_utils import Line_2, point_on_segment



def is_axis_alignes_square(square: Polygon_2) -> bool:
    """Check whether a polygon is an axis-aligned square.

    Args:
        square: Polygon to validate.

    Returns:
        ``True`` if ``square`` is a ``Polygon_2`` with four equal-length edges,
        two vertical edges, and two horizontal edges. Otherwise returns
        ``False``.
    """
    # We have Polygon_2, so we can call ``.edges()``.
    if not isinstance(square, Polygon_2):
        return False

    # The number of edges is exactly 4.
    edges = list(square.edges())
    if len(edges) != 4:
        return False

    r2 = edges[0].squared_length()

    same_x = 0
    same_y = 0
    # Count the number of edges that are parallel to the x-axis or y-axis.
    
    for e in edges:
        if e.squared_length() != r2:
            return False
        
        if e[0].x() == e[1].x():
            same_x += 1
        
        if e[0].y() == e[1].y():
            same_y += 1
    
    # In a square we have exactly 2 x-aligned edges and 2 y-aligned edges.
    return same_x == 2 and same_y == 2


def point_in_polygon(polygon : Polygon_2, point: Point_2) -> bool:    
    """Check whether a point lies strictly inside a simple polygon.

    Args:
        polygon: Polygon without holes.
        point: Query point.

    Returns:
        ``True`` if ``point`` is inside ``polygon``. Returns ``False`` if the
        point is outside or on the boundary.
    """
    side = polygon.bounded_side(point)
    return side == CGALPY.ON_BOUNDED_SIDE




def in_square(p: Point_2, center: Point_2, radius: FT) -> bool:
    """Check whether a point lies strictly inside an axis-aligned square.

    Args:
        p: Query point.
        center: Center of the square.
        radius: Half side length of the square.

    Returns:
        ``True`` if ``p`` is inside the open square centered at ``center`` with
        half side length ``radius``. Returns ``False`` for points outside or on
        the boundary.
    """
    return (
        center.x() - radius < p.x() < center.x() + radius and
        center.y() - radius < p.y() < center.y() + radius
    )



def in_square_corr(point: Point_2, radius: FT, center1: Point_2, center2: Point_2) -> bool:
    """Check whether a point lies in the open square corridor of two centers.

    The test solves the inequalities
    ``x_left < x0 + t * (x1 - x0) < x_right`` and
    ``y_down < y0 + t * (y1 - y0) < y_up`` for some ``t`` in ``[0, 1]``.

    Args:
        point: Center of the query square.
        radius: Half side length of the query square.
        center1: Start center of the corridor segment.
        center2: End center of the corridor segment.

    Returns:
        ``True`` if the open square centered at ``point`` intersects the open
        segment between ``center1`` and ``center2``. Otherwise returns
        ``False``.
    """
    x_left  = point.x() - radius
    x_right = point.x() + radius
    y_down  = point.y() - radius
    y_up    = point.y() + radius

    dx = center2.x() - center1.x()
    dy = center2.y() - center1.y()

    t_low = FT(0)
    t_high = FT(1)

    def clip(lo, hi, a0, da):
        nonlocal t_low, t_high

        if da == FT(0):
            return lo < a0 and a0 < hi

        t1 = (lo - a0) / da
        t2 = (hi - a0) / da
        if t2 < t1:
            t1, t2 = t2, t1

        if t1 > t_low:
            t_low = t1
        if t2 < t_high:
            t_high = t2
        return True

    if not clip(x_left, x_right, center1.x(), dx):
        return False
    if not clip(y_down, y_up, center1.y(), dy):
        return False

    return t_low < t_high 



def intersect_lines_exact(line1: Line_2, line2: Line_2) -> Point_2 | None:
    """Compute the exact intersection point of two lines.

    Args:
        line1: First input line.
        line2: Second input line.

    Returns:
        The unique intersection point if the lines are not parallel.
        Returns ``None`` when the determinant is zero.
    """
    a1, b1, c1 = line1.a(), line1.b(), line1.c()
    a2, b2, c2 = line2.a(), line2.b(), line2.c()

    den = a1 * b2 - a2 * b1
    if den == FT(0):
        return None

    x_num = b1 * c2 - b2 * c1
    y_num = a2 * c1 - a1 * c2

    return Point_2(x_num / den, y_num / den)


def intersect_segments_exact(segment1: Segment_2, segment2: Segment_2) -> Point_2 | None:
    """Compute the intersection point of two segments using exact arithmetic.

    Args:
        segment1: First segment.
        segment2: Second segment.

    Returns:
        The unique intersection point if the supporting lines intersect and
        the point lies on both segments. Returns ``None`` for degenerate,
        parallel, or non-intersecting segments.
    """
    if segment1.source() == segment1.target() or segment2.source() == segment2.target():
        return None

    line_intersection = intersect_lines_exact(
        segment1.supporting_line(), segment2.supporting_line()
    )
    if line_intersection is None:
        return None

    if not (
        point_on_segment(segment1, line_intersection)
        and point_on_segment(segment2, line_intersection)
    ):
        return None

    return line_intersection





def create_square(center: Point_2 , radius: FT) -> Polygon_2:
    """Create an axis-aligned square polygon in counterclockwise order.

    Args:
        center: Center of the square.
        radius: Half side length of the square.

    Returns:
        A ``Polygon_2`` whose vertices are ordered as left-down, right-down,
        right-top, and left-top.
    """
    vertext_ld = Point_2(center.x() - radius, center.y() - radius)
    vertext_lt = Point_2(center.x() - radius, center.y() + radius)
    vertext_rt = Point_2(center.x() + radius, center.y() + radius)
    vertext_rd = Point_2(center.x() + radius, center.y() - radius)
    
    square = Polygon_2([
        vertext_ld,
        vertext_rd,
        vertext_rt,
        vertext_lt,
    ])

    return square




def intersect_square_area(c0: Point_2 , c1: Point_2, radius: FT) -> list[Point_2]:
    """Return the intersection shape of two axis-aligned squares.

    Args:
        c0: Center of the first square.
        c1: Center of the second square.
        radius: Shared half side length of both squares.

    Returns:
        A list describing the intersection:
        ``[]`` for no intersection, one point for a single touch point, two
        points for a shared segment, or four corner points for a rectangular
        overlap region.
    """
    xl = max(c0.x() - radius, c1.x() - radius)  # Leftmost x-coordinate.
    xr = min(c0.x() + radius, c1.x() + radius)  # rightmost x-coordinate
    yb = max(c0.y() - radius, c1.y() - radius)  # bottom y-coordinate
    yt = min(c0.y() + radius, c1.y() + radius)  # top y-coordinate

    # No intersection.
    if xl > xr or yb > yt:
        return []
    
    # The intersection is a point.
    if xl == xr and yb == yt:
        return [Point_2(xl, yt)]
    
    # Shared segment
    if xr == xl:
        return [Point_2(xr, yb), Point_2(xr, yt)]
    
    if yb == yt:
        return [Point_2(xl, yb), Point_2(xr, yb)]
    
    # Shared interior.
    return [
        Point_2(xl, yb),
        Point_2(xl, yt),
        Point_2(xr, yt),
        Point_2(xr, yb)
    ]



def on_square_boundary(point: Point_2, center: Point_2, radius: FT) -> bool:
    """Check whether a point lies on the boundary of a square.

    Args:
        point: Query point.
        center: Center of the square.
        radius: Half side length of the square.

    Returns:
        ``True`` if ``point`` lies on one of the four boundary edges of the
        square, otherwise ``False``.
    """
    dx = point.x() - center.x()
    dy = point.y() - center.y()
    dx = dx if dx >= FT(0) else -dx
    dy = dy if dy >= FT(0) else -dy
    r = radius

    return (dx == r and dy <= r) or (dy == r and dx <= r)



def is_corner_of_square(point, center, radius) -> bool:
    """Check whether a point is a vertex of an axis-aligned square.

    Args:
        point: Query point.
        center: Center of the square.
        radius: Half side length of the square.

    Returns:
        ``True`` if ``point`` is one of the four square corners, otherwise
        ``False``.
    """
    dx = point.x() - center.x()
    if dx < 0:
        dx = -dx
    dy = point.y() - center.y()
    if dy < 0:
        dy = -dy
    return dx == radius and dy == radius



def upper_of_two_points(p1 : Point_2, p2: Point_2, n_up: Vector_2) -> Point_2:
    """Return the higher of two points with respect to a custom up vector.

    Args:
        p1: First point.
        p2: Second point.
        n_up: Vector that defines the positive up direction.

    Returns:
        The point whose projection along ``n_up`` is larger. If both points are
        tied, returns ``p1``.
    """
    delta = Ker.scalar_product(Vector_2(p1, p2), n_up)
    if delta > 0:
        return p2
    if delta < 0:
        return p1
    return p1  # or p2, tie




def upper_intersect_square_point(c0: Point_2, c1: Point_2, r: FT, n_up: Vector_2 | None = None) -> Point_2 | None:
    """Return the upper point of the intersection of two equal squares.

    Args:
        c0: Center of the first square.
        c1: Center of the second square.
        r: Shared half side length of both squares.
        n_up: Optional vector defining the positive up direction. If omitted,
            the function uses the positive perpendicular to ``Vector_2(c0, c1)``.

    Returns:
        The intersection point that is highest with respect to ``n_up``.
        Returns ``None`` if the squares do not intersect or if the derived up
        vector is degenerate.

    Raises:
        ValueError: If the routine reaches a configuration it does not expect.
    """
    inter_area = intersect_square_area(c0, c1, r)
    
    # If there is no intersection.
    if len(inter_area) == 0:
        return None
    
    # If there is only one intersection.
    if len(inter_area) == 1:
        return inter_area[0]
    
    if n_up is None:
        x_axis = Vector_2(c0, c1)
        n_up = x_axis.perpendicular(Result.POSITIVE)

    if Ker.scalar_product(n_up, n_up) == FT(0):
        return None


    # If there are 2 intersection points, then the squares intersect on a
    # segment. In this case only one point is above ``c0c1``.
    if len(inter_area) == 2:
       return upper_of_two_points(inter_area[0], inter_area[1], n_up)
    

    # We have a box area and want to handle the case where ``c0c1`` is
    # axis-aligned and there are two points above ``c0c1``.
    candidates = []
    for p in inter_area:
        if in_square(p, c0, r) or in_square(p, c1, r):
            continue
        else:
            candidates.append(p)
 
    # Regular case when squares are rotated and the four edges of this area do
    # not coincide with square edges.
    if len(candidates) == 2:
        return upper_of_two_points(candidates[0], candidates[1], n_up)
    
    # We want the corner of ``c0``. It is not possible that ``A0`` is in ``B0``
    # and it must be in ``B1``. The closest point is a corner of ``c0``.
    candidates = []
    for p in inter_area:
        if is_corner_of_square(p, c0, r):
            candidates.append(p) 
    
    if len(candidates) == 2:
        return upper_of_two_points(candidates[0], candidates[1], n_up)
    

    # Something is wrong.
    raise ValueError("Something is wrong in the intersection routine.")





# def intersect_square_segment(center: Point_2, radius: FT, seg: Segment_2) -> Point_2 | None:
#     """Intersect a square boundary with a segment.

#     Args:
#         center: Center of the square.
#         radius: Half side length of the square.
#         seg: Query segment.

#     Returns:
#         The unique intersection point if it exists, otherwise ``None``.

#     Raises:
#         ValueError: If the routine finds two distinct boundary intersections in
#             a configuration where only one is expected.
#     """
#     sq = create_square(center, radius)
    
#     candidate = []
#     for e in sq.edges():
#         inter = intersect_segments(e, seg)
#         if inter is not None:
#             candidate.append(inter)

#     if len(candidate) == 0:
#         return None
    

#     if len(candidate) == 2 and candidate[0] != candidate[1]:
#         raise ValueError("Two intersections between segment and square when the segment source is inside the square.")
    
#     return candidate[0]


def intersect_square_segment_exact(center: Point_2, radius: FT, seg: Segment_2) -> Point_2 | None:
    """Intersect a square boundary with a segment using exact arithmetic.

    Args:
        center: Center of the square.
        radius: Half side length of the square.
        seg: Query segment.

    Returns:
        The unique boundary intersection point if it exists, otherwise
        ``None``.

    Raises:
        ValueError: If the segment intersects the square boundary in two
            distinct points in a configuration where a single exit point is
            expected.
    """
    sq = create_square(center, radius)

    candidate = []
    for e in sq.edges():
        inter = intersect_segments_exact(e, seg)
        if inter is not None:
            candidate.append(inter)

    if len(candidate) == 0:
        return None

    if len(candidate) == 2 and candidate[0] != candidate[1]:
        raise ValueError("Two intersections between segment and square when the segment source is inside the square.")

    return candidate[0]





def in_square_corr_2(point: Point_2, radius: FT, center1: Point_2, center2: Point_2) -> bool:
    """Alternative corridor test using a square polygon and its diagonals.

    Args:
        point: Center of the query square.
        radius: Half side length of the query square.
        center1: First endpoint of the center segment.
        center2: Second endpoint of the center segment.

    Returns:
        ``True`` if the open square centered at ``point`` lies in the corridor
        induced by ``center1`` and ``center2``, otherwise ``False``.
    """
    # Create vertices of the square centered at ``point``.
    vertext_lt = Point_2(point.x() - radius, point.y() + radius)
    vertext_rt = Point_2(point.x() + radius, point.y() + radius)
    vertext_ld = Point_2(point.x() - radius, point.y() - radius)
    vertext_rd = Point_2(point.x() + radius, point.y() - radius)
    
    square = Polygon_2([
        vertext_ld,
        vertext_lt,
        vertext_rt,
        vertext_rd,
    ])


    # If ``center1`` or ``center2`` lies inside, then the point is in the
    # corridor.
    if point_in_polygon(square, center1) or point_in_polygon(square, center2):
        return True


    center_segment = Segment_2(center1, center2)

    # Since the centers do not lie inside, the other case is when the segment
    # connecting the two centers intersects the square of ``point``.
    # Since it intersects the square at two points (entry and exit),
    # it has to intersect with at least one of diagonals.
    # Since the corridor is an open set, we are not interested in boundary
    # intersections.
    inter = intersect_segments_exact(center_segment, Segment_2(vertext_ld, vertext_rt))
    if inter is not None and not square.has_on_boundary(inter):
        return True
    
    inter = intersect_segments_exact(center_segment, Segment_2(vertext_lt, vertext_rd))
    if inter is not None and not square.has_on_boundary(inter):
        return True
    
    return False
    



def vertices_on_way(center_avoid : Point_2, radius: FT, start: Point_2, target: Point_2, CW = False) -> list[Point_2] | None:
    """Return the square vertices visited when traversing around an obstacle.

    Args:
        center_avoid: Center of the square obstacle.
        radius: Half side length of the obstacle square.
        start: Start point of the motion.
        target: Target point of the motion.
        CW: If ``True``, traverse clockwise. Otherwise traverse
            counterclockwise.

    Returns:
        A list of points describing the boundary route from ``start`` to
        ``target``. Returns ``None`` if one of the traversal anchor points
        cannot be defined.
    """

    # Find where to start: the closest point in the given direction that we can
    # reach by a straight segment.
    next_start = closest_traverse_point(start, center_avoid, radius, CW=CW)

    # The point is inside, or something went wrong.
    if next_start is None:
        return None

    
    # Special case when target lies on the boundary.
    # In case we can go straight to the target.
    if next_start == target:
        return [start, target]

    # Now for target point we have to look in opposite directions
    prev_target = closest_traverse_point(target, center_avoid, radius, not CW)
    if not CW:
        step = 1
    else:
        step = -1
    

    # The target is in the square.
    if prev_target is None:
        return None


    sq_avoid = create_square(center_avoid, radius)
    vertices = list(sq_avoid.vertices())

    length = len(vertices)
    res = [start]
    i = 0
    
    # Look for the start point in the vertex list.
    while vertices[i] != next_start:
        i += 1
    
    # Add all points until reaching ``prev_target``.
    while vertices[i] != prev_target:
        res.append(vertices[i])
        i = (i + step) % length
    
    # Add ``prev_target`` and ``target``.
    res.extend([prev_target, target])

    # start -> next_start (closest point) -> ... -> prev_target -> target
    return res
    

# def intersect_segment_ray(segment: Segment_2, ray_start: Point_2, ray_dir: Point_2) -> bool:
#     """Check whether a segment intersects a ray.

#     Args:
#         segment: Query segment.
#         ray_start: Start point of the ray.
#         ray_dir: Second point defining the ray direction.

#     Returns:
#         ``True`` if the segment intersects the ray, otherwise ``False``.
#     """
#     # Check line intersection.
#     inter = intersect_lines(segment.supporting_line(), Line_2(ray_start, ray_dir))
#     if inter is None:
#         return False

#     if not point_on_segment(segment, inter):
#         return False

#     # Check that the point lies on the ray and on the correct side of the line.
#     if Ker.scalar_product(Vector_2(ray_start, ray_dir), Vector_2(ray_start, inter)) < FT(0):
#         return False

#     return True


def intersect_segment_ray_exact(segment: Segment_2, ray_start: Point_2, ray_dir: Point_2) -> bool:
    """Check whether a segment intersects a ray using exact arithmetic.

    Args:
        segment: Query segment.
        ray_start: Ray origin.
        ray_dir: Second point defining the ray direction.

    Returns:
        ``True`` if the segment intersects the ray in the forward direction of
        ``ray_start -> ray_dir``, otherwise ``False``.
    """
    inter = intersect_lines_exact(segment.supporting_line(), Line_2(ray_start, ray_dir))
    if inter is None:
        return False

    if not point_on_segment(segment, inter):
        return False

    if Ker.scalar_product(Vector_2(ray_start, ray_dir), Vector_2(ray_start, inter)) < FT(0):
        return False

    return True
        


def on_square_boundary_build(center: Point_2, radius: FT, point: Point_2) -> bool:
    """Check square-boundary membership using the built-in polygon predicate.

    Args:
        center: Center of the square.
        radius: Half side length of the square.
        point: Query point.

    Returns:
        ``True`` if ``point`` lies on the boundary of the constructed square,
        otherwise ``False``.
    """
    # Check if the point lies on the square using built-in functions.
    square = create_square(center, radius)
    return  square.has_on_boundary(point)
       


def upper_tangent_square(point : Point_2, center: Point_2, radius: FT, n_up: Vector_2 | None = None) -> Point_2 | None:
    """Return the upper tangent-style traverse point to a square.

    Args:
        point: External query point.
        center: Center of the square.
        radius: Half side length of the square.
        n_up: Optional vector defining the positive up direction.

    Returns:
        The higher of the clockwise and counterclockwise traverse points.
        Returns ``None`` if ``point`` lies inside the square.
    """
    # Check the two closest points that we can reach on the square from
    # ``point`` in the two directions.
    t_ccw = closest_traverse_point(point, center, radius,  CW = False)
    t_cw  = closest_traverse_point(point, center, radius, CW = True)

    # If the point lies inside the square.
    if t_ccw is None:
        return None

    # If ``n_up`` is not given or is degenerate, use the standard axis.
    if n_up is None or  Ker.scalar_product(n_up, n_up) == FT(0):
        return t_ccw if t_ccw.y() >= t_cw.y() else t_cw


    return upper_of_two_points(t_ccw, t_cw, n_up)
    


def closest_traverse_point(point: Point_2, center: Point_2, radius: FT, CW = False) -> Point_2 | None:
    """Return the closest square vertex reachable in a chosen direction.

    Args:
        point: Query point.
        center: Center of the square to avoid.
        radius: Half side length of the square to avoid.
        CW: If ``True``, choose the clockwise traversal direction. Otherwise
            choose counterclockwise.

    Returns:
        The closest candidate vertex in the requested direction. Returns
        ``None`` if ``point`` lies strictly inside the square.
    """
    # If the point lies in the square, we cannot traverse on its border.
    if in_square(point, center, radius):
        return None
    
    

    square = create_square(center, radius)
    vertices = list(square.vertices())

    # Which side to take. For CCW we need ``>= 0``.
    if not CW:
        flag = 1
    else:
        flag = -1
    
    
    # For each candidate, check whether all vertices are placed on the same
    # half-plane.
    candidates = []
    for v in vertices:
        vec = Vector_2(point, v)
        pos = False
        neg = False
        for w in vertices:
            if flag * Ker.determinant(vec, Vector_2(point, w)) > 0:
                pos = True
            elif flag * Ker.determinant(vec, Vector_2(point, w)) < 0:
                neg = True
            
        if pos and not neg:
            candidates.append(v)
    

    # If there is only one candidate, return it.
    if len(candidates) == 1:
        return candidates[0]

    # If there are two candidates, they lie on the same line, so choose the
    # closer one.
    return candidates[0] if Ker.compare_distance_to_point(point, candidates[0], candidates[1]) == CGALPY.Result.SMALLER else candidates[1]

    

def top_vertex(center: Point_2, radius: FT, n_up: Vector_2 | None = None) -> Point_2:
    """Return the top corner of a square with respect to a custom up vector.

    Args:
        center: Center of the square.
        radius: Half side length of the square.
        n_up: Optional vector defining the positive up direction.

    Returns:
        The square corner whose projection on ``n_up`` is maximal. If ``n_up``
        is omitted or degenerate, the standard positive y-axis is used.
    """

    # If ``n_up`` is ``None`` or degenerate, use the standard y-axis.
    if n_up is None or Ker.scalar_product(n_up, n_up) == FT(0):
        n_up = Vector_2(Point_2(FT(0), FT(0)), Point_2(FT(0), FT(1)))
    
    corners = [
        Point_2(center.x() + radius, center.y() + radius),
        Point_2(center.x() + radius, center.y() - radius),
        Point_2(center.x() - radius, center.y() + radius),
        Point_2(center.x() - radius, center.y() - radius),
    ]
    return max(corners, key=lambda c: c.x() * n_up.x() + c.y() * n_up.y())




def is_right(p1: Point_2, p2: Point_2, p3: Point_2) -> bool:
    """Check whether a point lies to the right of a directed ray.

    Args:
        p1: Query point.
        p2: Ray origin.
        p3: Second point defining the ray direction.

    Returns:
        ``True`` if ``p1`` lies strictly to the right of the directed ray
        ``p2 -> p3``, otherwise ``False``.
    """
    val = (p2.y() - p1.y()) * (p3.x() - p2.x()) - (p2.x() - p1.x()) * (p3.y() - p2.y())

    return val > 0



def is_left(p1: Point_2, p2: Point_2, p3: Point_2) -> bool:
    """Check whether a point lies to the left of a directed ray.

    Args:
        p1: Query point.
        p2: Ray origin.
        p3: Second point defining the ray direction.

    Returns:
        ``True`` if ``p1`` lies strictly to the left of the directed ray
        ``p2 -> p3``, otherwise ``False``.
    """
    val = (p2.y() - p1.y()) * (p3.x() - p2.x()) - (p2.x() - p1.x()) * (p3.y() - p2.y())

    return val < 0
