"""Helpers for exact and approximate geometry with disc-shaped obstacles.

The routines in this module focus on circle intersections, tangents, corridor
predicates, and arc membership tests built on top of the Discopygal/CGAL
bindings.
"""

from typing import Optional, Tuple

from discopygal.bindings import Ker, FT, Point_2, Segment_2, Vector_2, Result,  CGALPY, Circle_2
import math
from geometry_utils import Line_2, point_on_segment




EPSILON = 1e-10


def get_line_coefs(line: Line_2) -> Tuple[float, float, float]:
    """Return the numeric ``(a, b, c)`` coefficients of a line.

    Args:
        line: Line in implicit form ``ax + by + c = 0``.

    Returns:
        A tuple containing the line coefficients converted to Python floats.
    """
    return line.a().to_double(), line.b().to_double(), line.c().to_double()


def get_point_coors(point: Point_2) -> Tuple[float, float]:
    """Return the numeric ``(x, y)`` coordinates of a point.

    Args:
        point: Point to convert.

    Returns:
        The point coordinates as Python floats.
    """
    return point.x().to_double(), point.y().to_double()


def transpose_line(line: Line_2) -> Line_2:
    """Swap the x and y coefficients of a line.

    Args:
        line: Input line.

    Returns:
        A line whose coefficients are obtained by exchanging the roles of x
        and y in the implicit equation.
    """
    a, b, c = get_line_coefs(line=line)
    return Line_2(b, a, c)


def transpose_point(point: Point_2) -> Point_2:
    """Swap the x and y coordinates of a point.

    Args:
        point: Input point.

    Returns:
        A new point ``(y, x)``.
    """
    x, y = get_point_coors(point=point)
    return Point_2(y, x)


def intersect_lines(line1: Line_2, line2: Line_2) -> Optional[Point_2]:
    """Return the intersection point of two non-parallel lines.

    Args:
        line1: First input line.
        line2: Second input line.

    Returns:
        The unique intersection point, or ``None`` when the lines are
        parallel or numerically indistinguishable within ``EPSILON``.
    """
    a1, b1, c1 = get_line_coefs(line=line1)
    a2, b2, c2 = get_line_coefs(line=line2)

    den = a1 * b2 - a2 * b1
    if abs(den) < EPSILON:
        return None

    x_num = b1 * c2 - b2 * c1
    y_num = a2 * c1 - a1 * c2

    return Point_2(x_num / den, y_num / den)


def intersect_segments(segment1: Segment_2, segment2: Segment_2) -> Optional[Point_2]:
    """Return the unique intersection point of two segments, if it exists.

    Args:
        segment1: First segment.
        segment2: Second segment.

    Returns:
        The shared intersection point when the supporting lines intersect at a
        point that lies on both segments. Returns ``None`` for degenerate,
        parallel, or disjoint segments.
    """
    if segment1.source() == segment1.target() or segment2.source() == segment2.target():
        return None

    line_intersection = intersect_lines(
        line1=segment1.supporting_line(), line2=segment2.supporting_line()
    )
    if not line_intersection:
        return None

    if not (
        point_on_segment(segment1, line_intersection)
        and point_on_segment(segment2, line_intersection)
    ):
        return None

    return line_intersection


def intersect_line_circle(
    line: Line_2, center: Point_2, radius: FT
) -> Tuple[Optional[Point_2], Optional[Point_2]]:
    """Return the intersection points of a line and a circle.

    Args:
        line: Query line.
        center: Circle center.
        radius: Circle radius.

    Returns:
        A pair ``(p1, p2)`` where each entry may be ``None``:
        ``(None, None)`` for no intersection, ``(p, None)`` for tangency,
        and ``(p1, p2)`` for two intersections.

    Note:
        The computation uses floating-point algebra with ``EPSILON``-based
        tolerance, not exact CGAL arithmetic.
    """
    a, b, c = get_line_coefs(line=line)
    if a == 0:
        transposed_line = transpose_line(line=line)
        transposed_center = transpose_point(point=center)
        transpose_inter1, transpose_inter2 = intersect_line_circle(
            line=transposed_line, center=transposed_center, radius=radius
        )
        inter1 = transpose_point(point=transpose_inter1) if transpose_inter1 else None
        inter2 = transpose_point(point=transpose_inter2) if transpose_inter2 else None
        return inter1, inter2

    x, y = get_point_coors(point=center)
    r = radius.to_double()

    a_squared = a * a
    b_squared = b * b
    c_squared = c * c
    x_squared = x * x
    y_squared = y * y
    r_squared = r * r

    a_tag = 1 + b_squared / a_squared
    b_tag = 2 * b * c / a_squared + 2 * x * b / a - 2 * y
    c_tag = c_squared / a_squared + x_squared + y_squared + 2 * x * c / a - r_squared

    D = b_tag * b_tag - 4 * a_tag * c_tag
    if D < -EPSILON:
        return None, None

    sqrt_D = math.sqrt(abs(D))
    y_first = (-b_tag + sqrt_D) / (2 * a_tag)
    x_first = (-c - b * y_first) / a
    inter1 = Point_2(x_first, y_first)
    if abs(D) < EPSILON:
        return inter1, None

    y_second = (-b_tag - sqrt_D) / (2 * a_tag)
    x_second = (-c - b * y_second) / a
    inter2 = Point_2(x_second, y_second)

    return inter1, inter2


def intersect_segment_circle(
    segment: Segment_2, center: Point_2, radius: FT
) -> Tuple[Optional[Point_2], Optional[Point_2]]:
    """Return the intersection points of a segment and a circle.

    Args:
        segment: Query segment.
        center: Circle center.
        radius: Circle radius.

    Returns:
        A pair containing the segment-circle intersection points that lie on
        the segment. Each entry may be ``None``.
    """
    if segment.source() == segment.target():
        return None, None

    inter1, inter2 = intersect_line_circle(
        line=segment.supporting_line(), center=center, radius=radius
    )

    if inter1 is None or not point_on_segment(segment, inter1):
        inter1 = None

    if inter2 is None or not point_on_segment(segment, inter2):
        inter2 = None

    return inter1, inter2


### Circle




def circle_side(point: Point_2, radius: FT, center: Point_2) -> int:
    """Classify a point relative to a circle as inside, on, or outside."""
    d2 = Ker.squared_distance(point, center).to_double()
    r2 = (radius * radius).to_double()
    tol = EPSILON * (d2 + r2 + 1.0)
    if d2 < r2 - tol:
        return -1
    if d2 > r2 + tol:
        return 1
    return 0


def in_circle_corr(point: Point_2, radius: FT, center1: Point_2, center2: Point_2) -> bool:
    """
    Return whether `point` lies strictly inside the radius corridor.

    The corridor is the set of points whose distance from the segment
    `Segment_2(center1, center2)` is smaller than `radius`.

    Args:
        point: Query point.
        radius: Corridor radius.
        center1: First segment endpoint.
        center2: Second segment endpoint.

    Returns:
        True if `point` is strictly inside the corridor, otherwise False.

    Note:
        A point exactly at distance `radius` is considered outside.
    """
    d = Ker.squared_distance(point, Segment_2(center1, center2))
    return d  < FT(radius)* FT(radius)

    

def in_circle(point: Point_2, radius: FT, center: Point_2) -> bool:
    """
    Return whether `point` lies strictly inside a circle.

    Args:
        point: Query point.
        radius: Circle radius.
        center: Circle center.

    Returns:
        True if `point` lies strictly inside the circle, otherwise False.

    Note:
        A point on the boundary is considered outside.
    """

    return circle_side(point, radius, center) == -1


def on_circle(point: Point_2, radius: FT, center: Point_2) -> bool:
    """
    Return whether `point` lies on the boundary of a circle.

    Args:
        point: Query point.
        radius: Circle radius.
        center: Circle center.

    Returns:
        True if `point` lies on the circle boundary, otherwise False.
    """
    return circle_side(point, radius, center) == 0



def intersect_s_circles(c0: Point_2, c1: Point_2, x_axis: Vector_2 | None, radius: FT) -> tuple[Point_2 | None, Point_2 | None]:
    """
    Return the intersection points of two circles with equal radius `radius`
    centered at `c0` and `c1`.

    The function returns a pair `(p1, p2)`:
    - If the circles do not intersect, it returns `(None, None)`.
    - If the circles are tangent, it returns `(p, None)`.
    - Otherwise, it returns the two intersection points.

    Args:
        c0: Center of the first circle.
        c1: Center of the second circle.
        x_axis: Optional reference axis used to order the returned points.
        radius: Common radius of both circles.

    Returns:
        A pair `(p1, p2)` where each entry may be `None`.

    Note:
        If `c0 == c1`, the circles have the same center, so this function
        returns `(None, None)`.
    """
    v = Vector_2(c0, c1)
    d2 = Ker.scalar_product(v, v)

    if d2 == FT(0):
        return None, None  # Same center.

    r2 = radius * radius

    # If the distance between centers is greater than 2*radius, the circles
    # are too far apart to intersect.
    if d2 > FT(4) * r2:
        return None, None

    # The midpoint of the two intersection points lies on the segment c0c1.
    m = c0 + (v / 2)

    # By the Pythagorean theorem:
    # h^2 = r^2 - (d/2)^2 = r^2 - d^2/4,
    # where h is the offset from the midpoint to an intersection point.
    h2 = r2 - d2 / FT(4)
    if h2 < FT(0):
        return None, None

    # Take a perpendicular direction to the line between the centers.
    n = x_axis.perpendicular(Result.POSITIVE)

    # Normalize the perpendicular vector and scale it by h.
    n2 = Ker.scalar_product(n, n)
    if n2 == FT(0):
        return None, None

    scale = math.sqrt(h2.to_double() / n2.to_double())
    offset = scale * n

    p1 = m + offset

    # If h = 0, the circles are tangent and there is only one intersection.
    if h2 == FT(0):
        return p1, None

    p2 = m - offset
    return p1, p2




# def in_s_cone(x_point: Point_2, p_point: Point_2, center: Point_2, s: FT) -> bool:
#     """Return whether `x_point` lies in the s-cone of `p_point`.

#     The cone is defined by the ray from `p_point` toward `center` and by the
#     radius parameter `s`.

#     Args:
#         x_point: Point to test.
#         p_point: Apex point of the cone.
#         center: Point defining the cone direction.
#         s: Cone radius parameter.

#     Returns:
#         True if `x_point` lies in the cone, otherwise False.

#     Note:
#         If `x_point == p_point`, the test reduces to checking whether
#         `p_point` lies strictly inside the circle centered at `center`
#         with radius `s`.
#     """

#     if p_point == x_point:
#         return Ker.squared_distance(p_point, center) < FT(s) * FT(s)

#     u = Vector_2(p_point, center)
#     v = Vector_2(p_point, x_point)

    
#     if Ker.scalar_product(u, v) < FT(0):
#         return False
    
#     cross = Ker.determinant(u, v)
#     return cross * cross <= FT(s) * FT(s) * Ker.scalar_product(v, v)    




def all_tangent_points(point: Point_2, center: Point_2, radius: FT, ordered: bool = False, x_axis: Vector_2 | None = None) -> tuple[Point_2 | None, Point_2 | None]:
    """Return the tangent points from `point` to a circle.

    Args:
        point: Point from which the tangents are constructed.
        center: Circle center.
        radius: Circle radius.
        ordered: If True, return the upper tangent first and the lower
            tangent second.
        x_axis: Optional reference axis used to decide which tangent is
            considered upper when `ordered` is True.

    Returns:
        A pair `(t1, t2)` where:
        - `(None, None)` means `point` lies strictly inside the circle
        - `(point, None)` means `point` lies on the circle
        - `(t1, t2)` means two tangent points exist

    Note:
        When `ordered` is False, the order of the two tangent points is not
        significant.
    """
    side = circle_side(point, radius, center)
    
    if side == -1:
        return None, None
    
    radius = radius.to_double()
    r2 = radius * radius
    
    u  = Vector_2(center, point)                 # point - center
    d2 = Ker.squared_distance(point, center).to_double()     #  |u|^2
    
    d2 = u.squared_length().to_double()     #  |u|^2

                  # point inside circle => no tangents

    # point on circle => one tangent point (P)
    if side == 0:
        return point, None

    u_perp = u.perpendicular(Result.POSITIVE) # (-u.y, u.x)


    u_proj  = (r2 / d2) * u 
    u_perp_proj = (radius * math.sqrt(max(0.0, d2 - r2)) / d2) * u_perp

    T1 = center + u_proj + u_perp_proj
    T2 = center + u_proj - u_perp_proj


    if not ordered:
        return T1, T2
    
    if x_axis is None:
        return (T1, T2) if T1.y() >= T2.y() else (T2, T1)
    
    # since T1 - T2 = 2 * u_perp_proj it is enough understand relation of u_perp_proj to axis.
    det = Ker.determinant(x_axis, u_perp_proj) 
    
    # Can be 0 when P-C perpendicular to x_axis and then T1,T2 are on the same level.
    if det >= 0:
        return T1, T2   # T1 is on the positive/upper side
    return T2, T1       # T2 is on the positive/upper side
    


    
def upper_tangent(point: Point_2, center: Point_2, r: FT, x_axis: Vector_2 | None = None) -> Point_2 | None:
    """Return the upper tangent point from `point` to the circle.

    Args:
        point: Point from which the tangent is constructed.
        center: Circle center.
        r: Circle radius.
        x_axis: Optional reference axis used to define the upper side.

    Returns:
        The upper tangent point, or None if no tangent exists.
    """
    T1, _ = all_tangent_points(point, center, r, True, x_axis)
    return T1


def lower_tangent(point: Point_2, center: Point_2, r: FT, x_axis: Vector_2 | None = None) -> Point_2 | None:
    """Return the lower tangent point from `point` to the circle.

    Args:
        point: Point from which the tangent is constructed.
        center: Circle center.
        r: Circle radius.
        x_axis: Optional reference axis used to define the lower side.

    Returns:
        The lower tangent point, or None if no tangent exists.
    """
    _ , T2 = all_tangent_points(point, center, r, True, x_axis)
    return T2



def s_corridor_side_segments(P: Point_2, Q: Point_2, s: FT) -> tuple[Segment_2 | None, Segment_2 | None]:
    """Return the two side segments of the s-corridor around `PQ`.

    Args:
        P: First endpoint of the center segment.
        Q: Second endpoint of the center segment.
        s: Corridor radius.

    Returns:
        A pair of segments parallel to `Segment_2(P, Q)` and offset by
        distance `s` on opposite sides.

    Note:
        If `P == Q`, the segment is degenerate and the function returns
        `(None, None)`.
    """
    u = Vector_2(P, Q)
    uu = Ker.scalar_product(u, u).to_double()
    if uu == FT(0):
        return None, None  # degenerate (P==Q)

    L = math.sqrt(uu)

    # unit normal to PQ
    nx = -u.y() / L
    ny =  u.x() / L

    dx = s * nx
    dy = s * ny

    Pp = Point_2(P.x() + dx, P.y() + dy)
    Qp = Point_2(Q.x() + dx, Q.y() + dy)
    Pm = Point_2(P.x() - dx, P.y() - dy)
    Qm = Point_2(Q.x() - dx, Q.y() - dy)

    return Segment_2(Pp, Qp), Segment_2(Pm, Qm)



def normal_extreme_point(
        center: Point_2,
        radius: FT,
        x_axis: Vector_2 | None = None,
        up: bool = True
    ) -> Point_2 | None:

    """
    Return one extreme point of a circle in the normal direction.

    The normal direction is taken perpendicular to `x_axis`. If `x_axis` is
    None, the global vertical direction is used.

    Args:
        center: Center of the circle.
        radius: Radius of the circle.
        x_axis: Reference axis whose positive perpendicular direction defines
            the upward side.
        up: If True, return the point on the positive normal side; otherwise
            return the point on the opposite side.

    Returns:
        The requested extreme point on the circle, or None if the reference
        direction is degenerate.
    """
    if x_axis is not None:
        n = x_axis.perpendicular(Result.POSITIVE) # left normal = "above" for direction B0->B1 (-y, x)
    else:
        n = Vector_2(0, 1) # default vertical direction

    nn = Ker.scalar_product(n, n).to_double()
    if nn == 0.0:
        return None  # B0==B1, undefined direction

    coeff = (radius.to_double() / math.sqrt(nn)) #normalization and scaling to radius
    if up:
        return center +  coeff * n # c + r * n/|n|
    return center -  coeff * n



# '''
# Check if point in the specific arc
# '''
# def on_arc(center, start,  end, point):
#     """Always checks the CCW arc from a to b, even if it's > 180°."""
#     va = Vector_2(center, start)
#     vb = Vector_2(center, end)
#     vx = Vector_2(center, point)
#     # det_a_x = Ker.determinant(va, vx)
#     # det_b_x = Ker.determinant(vx, vb)

#     return Ker.determinant(va, vx) >= FT(0) and Ker.determinant(vx, vb) >= FT(0)




def on_arc_test_by_segments(center: Point_2, radius: FT, start: Point_2, end: Point_2, point: Point_2) -> bool:
    """
    Return whether `point` lies on the minor arc from `start` to `end`.

    The arc membership test is then performed by checking whether the segment
    from `center` to `point` intersects the chord from `start` to `end`.
    
    Exceptions are raised if `start` or `end` do not lie on the circle.

    Args:
        center: Center of the circle.
        radius: Circle radius.
        start: Start point of the arc.
        end: End point of the arc.
        point: Point to test.

    Returns:
        True if `point` lies on the minor arc, otherwise False.

    Raises:
        ValueError: If `start` or `end` does not lie on the circle.

    Note:
        This test is intended for the minor arc.
    """
    # `point` must lie on the circle.
    if not on_circle(point, radius, center):
        return False

    # Validate that `start` is on the same circle.
    if not on_circle(start, radius, center):
        raise ValueError("Start point is not on the circle")

    # Validate that `end` is on the same circle.
    if not on_circle(end, radius, center):
        raise ValueError("End point is not on the circle")

    # For a minor arc, the radius segment `center-point` intersects the chord
    # `start-end` if and only if `point` lies on that arc.
    inter = intersect_segments(Segment_2(start, end), Segment_2(center, point))
    return inter is not None



def angle_of(center: Point_2, point: Point_2) -> float:
    """Return the polar angle of `point` around `center` in radians."""
    return math.atan2(point.y().to_double() - center.y().to_double(), point.x().to_double() - center.x().to_double())


def normalize_ccw(from_angle: float, to_angle: float) -> float:
    """Return the counterclockwise sweep from `from_angle` to `to_angle`."""
    return (to_angle - from_angle) % (2 * math.pi)


def on_arc_by_angles(center: Point_2, radius: FT, start: Point_2, end: Point_2, point: Point_2, clockwise: bool) -> bool:
    """Return whether `point` lies on the directed arc from `start` to `end`.

    Args:
        center: Center of the circle.
        radius: Circle radius.
        start: Start point of the arc.
        end: End point of the arc.
        point: Point to test.
        clockwise: If True, use the clockwise arc; otherwise use the
            counterclockwise arc.

    Returns:
        True if `point` lies on the selected arc, otherwise False.
    """
    if not on_circle(point, radius, center):
        return False

    s = angle_of(center, start)
    e = angle_of(center, end)
    p = angle_of(center, point)

    if clockwise:
        sweep_se = normalize_ccw(e, s)
        sweep_sp = normalize_ccw(p, s)
    else:
        sweep_se = normalize_ccw(s, e)
        sweep_sp = normalize_ccw(s, p)
    
    return sweep_sp <= sweep_se + EPSILON





def arc_length(center: Point_2, radius: FT, start: Point_2, end: Point_2, clockwise: bool) -> float:
    """Return the length of the directed arc from `start` to `end`.

    Args:
        center: Center of the circle.
        radius: Circle radius.
        start: Start point of the arc.
        end: End point of the arc.
        clockwise: If True, measure the clockwise arc; otherwise measure the
            counterclockwise arc.

    Returns:
        The arc length.
    """
    s = angle_of(center, start)
    e = angle_of(center, end)

    if clockwise:
        sweep = normalize_ccw(e, s)
    else:
        sweep = normalize_ccw(s, e)
    
    return radius * sweep




def tangent_with_direction(point: Point_2, center: Point_2, radius: FT, CW: bool = False) -> Point_2 | None:
    """Return the tangent point whose tangent direction matches `CW`.

    Args:
        point: Point from which the tangent is constructed.
        center: Circle center.
        radius: Circle radius.
        CW: If True, select the clockwise tangent; otherwise select the
            counterclockwise tangent.

    Returns:
        The tangent point matching the requested direction, or None if no
        tangent exists.
    """
    T1, T2 = all_tangent_points(point, center, radius)

    if T1 is None:
        return None

    if T2 is None:
        return T1
    
    r = T1 - center
    tan = T1 - point

    
    if CW:
        t = Vector_2(r.y(), - r.x())
    else :
        t = Vector_2(-r.y(), r.x())
    
    if Ker.scalar_product(t, tan) > 0:
        return T1
    
    return T2





def is_on_opposite_side(line_vector: Vector_2, source: Point_2, p1: Point_2, p2: Point_2) -> bool:
    """
    Return whether `p1` and `p2` lie on opposite sides of a line.

    Args:
        line_vector: Direction vector of the line.
        source: Point on the line.
        p1: First query point.
        p2: Second query point.

    Returns:
        True if the points lie on opposite sides of the line, otherwise False.
    """
    # Orientation of each point relative to the line.
    det_1 = Ker.determinant(line_vector, Vector_2(source, p1))
    det_2 = Ker.determinant(line_vector, Vector_2(source, p2))

    # Opposite signs => opposite sides.
    return det_1 * det_2 < FT(0)





def orient_line_up(p: Point_2, T: Point_2, n_up: Vector_2) -> Line_2:
    """
    Construct the oriented line through `p` and `T` so that `n_up`
    lies on its positive side.

    Args:
        p: First point on the line.
        T: Second point on the line.
        n_up: Vector indicating the side that should become positive.

    Returns:
        A line oriented so that `n_up` points to its positive side.
    """
    L = Line_2(p, T)

    # Test which side of the line corresponds to the intended "up" direction.
    p_up = p + n_up
    side = L.oriented_side(p_up)

    # Degenerate case: the test point lies exactly on the line,
    # so shift it along the line direction to get a stable side test.
    if side == 0:
        p_up = p + n_up + Vector_2(p, T)
        side = L.oriented_side(p_up)

    # If "up" is on the negative side, reverse the line orientation
    # so that the positive side always matches the upward half-plane.
    if side == -1:
        L = Line_2(T, p)

    return L






def dominates(q_dominated: Point_2, p_dominates: Point_2,
              center1: Point_2, center2: Point_2, r: FT,
              x_axis: Vector_2 | None) -> bool | None:
    """
    Return whether `q_dominated` is dominated by `p_dominates`.

    The test is performed with respect to two radius-`r` circles centered at
    `center1` and `center2`.

    Args:
        q_dominated: Point being tested for domination.
        p_dominates: Reference point that may dominate `q_dominated`.
        center1: Center of the first circle.
        center2: Center of the second circle.
        r: Common radius of the circles.
        x_axis: Reference axis used to define the upward direction.

    Returns:
        None if one of the required upper tangents does not exist;
        otherwise True or False according to the domination test.
    """
    if x_axis is None:
        x_axis = Vector_2(1, 0)

    T0_upper = upper_tangent(p_dominates, center1, r, x_axis)
    if T0_upper is None:
        return None
    
    # If p_dominates is tangent point then we cannot build a line by two point.
    # We use perpendicular vector for this.
    if p_dominates == T0_upper:
        v = Vector_2(p_dominates, center1)
        n_v = v.perpendicular(Result.POSITIVE)
        T0_upper = p_dominates + n_v
    

    T1_upper = upper_tangent(p_dominates, center2, r, x_axis)
    if T1_upper is None:
        return None
    
    if p_dominates == T1_upper:
        v = Vector_2(p_dominates, center2)
        n_v = v.perpendicular(Result.POSITIVE)
        T1_upper = p_dominates + n_v
    
    
    n_up = x_axis.perpendicular(Result.POSITIVE)

    L0 = orient_line_up(p_dominates, T0_upper, n_up)
    L1 = orient_line_up(p_dominates, T1_upper, n_up)

    ok0 = (L0.oriented_side(q_dominated) != 1)
    ok1 = (L1.oriented_side(q_dominated) != 1)
    return ok0 and ok1


   


