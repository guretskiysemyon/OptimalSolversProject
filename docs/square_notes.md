# Notes For The `TwoSquareOptimalSolver`

##### Disclaimer
This note documents the implementation in `TwoSquareOptimalSolver.py`.

As in the disc notes, I prefer to describe the code that actually runs, not just the paper proof in the abstract. The current square solver follows the article closely, but it is organized around a cleaner algorithmic pipeline:

1. validate the instance,
2. solve once for a global counterclockwise orientation and once for a global clockwise orientation,
3. classify the geometry into one of the square cases,
4. compute the pivot point `A_int`,
5. build the actual synchronized decoupled motion with one shared motion builder,
6. keep the shorter candidate.

For the square solver this organization matters even more than for discs, because the local motion primitives are not arcs but polygonal detours around square boundaries, and several geometric choices are encoded through helper predicates rather than through separate case-specific motion constructors.


I keep the paper notation:

- `A0`, `A1` are the start and goal of the first robot in the current orientation.
- `B0`, `B1` are the start and goal of the second robot in the current orientation.
- `r = r_A + r_B` is the sum of the two square radii, where the radius of a square means half of its side length.
- `sq(P)` is the open axis-aligned square centered at `P` with radius `r`.

As in the paper, once one robot is fixed, the other robot can be treated as a point that must avoid the expanded square `sq(B)`. So most of the solver logic is really about shortest point-to-point motion around open axis-aligned squares.


### Legal scene

Before doing any case analysis, the solver verifies that the input satisfies the assumptions under which the paper and the implementation are valid.

```python
def _is_ligall_instance(self) -> None:
    robots = self.scene.robots

    if len(robots) != 2:
        raise ValueError(...)
    if self.scene.obstacles:
        raise NotImplementedError(...)
    if not isinstance(robots[0], RobotPolygon) or not isinstance(robots[1], RobotPolygon):
        raise ValueError(...)
    if not gu.is_axis_alignes_square(robots[0].poly) or not gu.is_axis_alignes_square(robots[1].poly):
        raise ValueError(...)

    r1 = self._get_robot_radius(robots[0])
    r2 = self._get_robot_radius(robots[1])
    if r1 <= 0 or r2 <= 0:
        raise ValueError(...)

    self.r = r1 + r2

    if gu.in_square(B0, A0, self.r):
        raise ValueError(...)
    elif gu.in_square(A1, B1, self.r):
        raise ValueError(...)
```

The assumptions are:

1. There are exactly two robots.
2. There are no obstacles.
3. Both robots are `RobotPolygon` objects.
4. Each polygon is an axis-aligned square.
5. Both radii are positive.
6. The initial placement is feasible.
7. The final placement is feasible.

Important implementation details:

- `gu.is_axis_alignes_square(...)` checks the actual geometry, not just the number of vertices. It requires four equal-length edges, exactly two horizontal edges, and exactly two vertical edges.
- `gu.in_square(...)` is a strict interior test. A point on the boundary of the expanded square is legal.
- Because of that strict convention, touching is allowed but overlap is not.

This boundary convention is used throughout the solver. It affects exact tangent cases, corridor tests, and straight-vs-detour decisions.


### High-level solver flow

The current `_solve` method is the main reason I prefer to document this solver as a pipeline rather than as isolated proofs.

```python
def _solve(self) -> PathCollection:
    self._is_ligall_instance()

    self.CW = False
    case_CCW, zone_CCW, path_CCW = self.case_classifier()
    path_length_CCW = path_CCW.get_paths_length_sum()

    self.CW = True
    case_CW, zone_CW, path_CW = self.case_classifier()
    path_length_CW = path_CW.get_paths_length_sum()

    if path_length_CCW <= path_length_CW:
        self.CW = False
        case, zone, path = case_CCW, zone_CCW, path_CCW
    else:
        self.CW = True
        case, zone, path = case_CW, zone_CW, path_CW

    self.create_arrangement(case, zone)
    return path
```

So the solver does not assume in advance which global rotational orientation is optimal. It explicitly evaluates:

- one candidate where all detours are interpreted in the counterclockwise sense,
- one candidate where they are interpreted in the clockwise sense,
- and then keeps the shorter synchronized motion.

This is especially important for squares. Some geometric branches are orientation-sensitive, and the same case classification can lead to different shortest detours depending on the selected global traversal direction.


### Geometric primitives used by the code

The paper speaks about corridors, tangents, upper support objects, and intermediate pivots. In the code these ideas are implemented through helper functions in `square_geometry_utils.py`.

The most important conventions are:

- `gu.in_square(P, C, r)` means "is `P` strictly inside the open square centered at `C` with radius `r`?"
- `gu.in_square_corr(P, r, C0, C1)` means "does the open square centered at `P` intersect the open segment `C0C1`?"
- Therefore corridor membership is also strict: boundary-only contact is treated as outside the corridor.
- `upper` is not global screen-up. It is defined relative to the local vector `n_up`.
- `n_up` itself is derived from the current orientation:
  - if `self.CW == False`, then `n_up` is the positive perpendicular to `B0 -> B1`,
  - if `self.CW == True`, then `n_up` is the negative perpendicular to `B0 -> B1`.

This orientation-dependent notion of "upper" is used in all square support constructions.

#### Tangents are implemented as traversal anchors

This is one of the main differences from the disc solver.

For discs, an upper tangent is literally a tangent point on a circle.
For squares, support can pass through edges or corners, and the shortest obstacle-skirting path changes discontinuously when the visible support switches from one corner to another.

So the code does not try to encode a single smooth tangent formula. Instead it uses:

```python
def closest_traverse_point(point, center, radius, CW=False) -> Point_2 | None
def upper_tangent_square(point, center, radius, n_up=None) -> Point_2 | None
```

Interpretation:

- `closest_traverse_point(...)` chooses the first square vertex that is reachable on the chosen traversal side.
- `upper_tangent_square(...)` computes the clockwise and counterclockwise candidates and keeps the one that is higher with respect to `n_up`.

So when the solver talks about `p00`, `p01`, `p10`, `p11`, these are really "upper tangent-style traversal anchors" for the current orientation, not smooth circle tangency points.

That viewpoint makes the rest of the algorithm much easier to read:

- the case logic only has to identify the correct pivot `A_int`,
- the local path builder later converts that pivot into the actual shortest polyline around a fixed square.


### Case classifier

The case classifier is based on the same four corridor predicates as in the paper:

```python
A0_corr = gu.in_square_corr(A0, self.r, B0, B1)
A1_corr = gu.in_square_corr(A1, self.r, B0, B1)
B0_corr = gu.in_square_corr(B0, self.r, A0, A1)
B1_corr = gu.in_square_corr(B1, self.r, A0, A1)
```

The current solver returns one of six top-level cases:

- `EASY_A`
- `EASY_B`
- `MULTI_A`
- `MULTI_B`
- `NESTED_A`
- `NESTED_B`

In code:

```python
if not A0_corr and not B1_corr:
    return Case.EASY_A, ...
elif not B0_corr and not A1_corr:
    return Case.EASY_B, ...
elif A0_corr and B0_corr:
    return Case.MULTI_A, ...
elif A1_corr and B1_corr:
    return Case.MULTI_B, ...
elif A0_corr and A1_corr and not B0_corr and not B1_corr:
    return Case.NESTED_A, ...
elif not A0_corr and not A1_corr and B0_corr and B1_corr:
    return Case.NESTED_B, ...
else:
    raise ValueError("Case was not defined.")
```

A useful way to think about these cases:

- `EASY` means one robot can wait while the other goes through without needing the more involved support construction.
- `MULTI` means both initial or both final placements obstruct each other in the relevant corridor sense.
- `NESTED` means one robot's two endpoints both lie in the corridor of the other robot, while the converse does not happen.

The symmetry handling is important:

- `EASY_B` and `NESTED_B` are handled by swapping the robot roles.
- `MULTI_B` is handled by reversing the start/goal orientation of both robots and then temporarily flipping `self.CW` when the final motion is built.

So the code reduces many symmetric proof cases to one direct geometric construction plus a controlled symmetry transform.


### Easy case

The easy case is the simplest one, but it already shows the design philosophy of the current solver.

For `EASY_A`:

```python
path = self.general_motion(first_robot, second_robot, A0)
```

Since `A_int = A0`, the first `A` stage is empty. The effective order is:

1. `B` moves from `B0` to `B1`.
2. `A` moves from `A0` to `A1`.

For `EASY_B`:

```python
path = self.general_motion(second_robot, first_robot, B0)
```

This is the symmetric version:

1. `A` moves from `A0` to `A1`.
2. `B` moves from `B0` to `B1`.

So even the simplest case is built through the same generic `general_motion(...)` routine used everywhere else. The trick is just to pick the pivot equal to the start point of the robot that should wait first.


### Multi case
![Case 2 visualization](images/multi_squares.png)

The multi case is implemented by `multi(A0, A1, B0, B1)`.

```python
def multi(self, A0, A1, B0, B1):
    self.x_axis = Vector_2(B0, B1)
    if self.CW:
        self.n_up = self.x_axis.perpendicular(Result.NEGATIVE)
    else:
        self.n_up = self.x_axis.perpendicular(Result.POSITIVE)

    p00_up = gu.upper_tangent_square(A0, B0, self.r, self.n_up)
    p11_up = gu.upper_tangent_square(A1, B1, self.r, self.n_up)
    top_vertex = gu.top_vertex(B0, self.r, self.n_up)

    ...
```

The three key objects are:

- `p00_up`: the orientation-dependent upper support anchor from `A0` to `sq(B0)`,
- `p11_up`: the orientation-dependent upper support anchor from `A1` to `sq(B1)`,
- `top_vertex`: the highest corner of `sq(B0)` with respect to `n_up`.

These are the objects used to locate the correct pivot `A_int`.

One important algorithmic detail is the order of the zone checks.
The paper defines Zone I by excluding the segment intersections that define Zones II and III.
So the code intentionally checks:

1. Zone 2,
2. Zone 3,
3. Zone 1,
4. Zone 4.

This is not accidental. It mirrors the logical structure of the geometric definition.

#### `MULTI_A` and `MULTI_B`

The direct branch is:

```python
zone, A_int = self.multi(A0, A1, B0, B1)
path = self.general_motion(first_robot, second_robot, A_int)
```

The symmetric branch is:

```python
zone, A_int = self.multi(A1, A0, B1, B0)
self.CW = not self.CW
path = self.general_motion(first_robot, second_robot, A_int)
self.CW = not self.CW
```

This temporary orientation flip in `MULTI_B` is important.
This symmetry is time-reversal symmetry, not robot-swap symmetry, so the global traversal direction has to be reversed when the path is actually built.


#### Multi, Zone 2

Code:

```python
inter = gu.intersect_segments_exact(
    Segment_2(p00_up, top_vertex),
    Segment_2(A1, p11_up),
)
if inter is not None:
    return Zone.ZONE2, inter
```

Meaning:

- follow the support segment on `sq(B0)` from `p00_up` toward the orientation-dependent top corner,
- intersect it with the support segment from `A1` toward `sq(B1)`,
- if they meet, that intersection is `A_int`.

So in Zone 2 the pivot lies on the boundary witness associated with `sq(B0)`, not at `A0` or `A1`.


#### Multi, Zone 3

Code:

```python
inter = gu.intersect_segments_exact(
    Segment_2(A0, p00_up),
    Segment_2(A1, p11_up),
)
if inter is not None:
    return Zone.ZONE3, inter
```

Meaning:

- build the support segment from `A0` to `sq(B0)`,
- build the support segment from `A1` to `sq(B1)`,
- if they intersect, their intersection is `A_int`.

This is the cleanest geometric construction in the multi case: the pivot is exactly where the two support constructions meet.


#### Multi, Zone 1

Code:

```python
if gu.intersect_segment_ray_exact(Segment_2(A1, p11_up), A0, p00_up):
    return Zone.ZONE1, A1
```

Meaning:

- look at the ray starting at `A0` and going through `p00_up`,
- check whether the segment from `A1` to `p11_up` hits that ray,
- if yes, then `A1` itself is the correct pivot.

So Zone 1 is the case where the endpoint already has the correct geometric support relation and no new interior pivot has to be introduced.


#### Multi, Zone 4

Zone 4 is the fallback branch:

```python
inter = gu.upper_intersect_square_point(B0, B1, self.r, self.n_up)
inter_on_segment = inter is not None and point_on_segment(Segment_2(p00_up, top_vertex), inter)
if inter_on_segment:
    return Zone.ZONE4, inter

A0_in_B1 = gu.in_square(A0, B1, self.r)
if not inter_on_segment and not A0_in_B1:
    return Zone.ZONE4, A0

if not inter_on_segment and A0_in_B1:
    inter = gu.intersect_square_segment_exact(B1, self.r, Segment_2(A0, p00_up))
    return Zone.ZONE4, inter
```

So there are three subcases:

1. If the relevant intersection of `sq(B0)` and `sq(B1)` lies on the boundary witness segment `p00_up -> top_vertex`, use that upper intersection point.
2. Otherwise, if `A0` is already outside `sq(B1)`, reuse `A0`.
3. Otherwise, push the pivot forward to the unique intersection between `sq(B1)` and the segment `A0 -> p00_up`.

This matches the structure of the paper, but the current implementation is cleaner than the proof pictures might suggest: once the right `A_int` is chosen, the code does not manually script the entire multi-case path. It hands the pivot to the generic motion builder, and the low-level `step(...)` routine takes care of the actual shortest boundary-skirting polylines.


### Nested case
![Case 2 visualization](images/nested_squares.png)
The nested case is implemented by `nested(first_robot, second_robot)`.

```python
def nested(self, first_robot, second_robot):
    A0 = first_robot.start
    A1 = first_robot.end
    B0 = second_robot.start
    B1 = second_robot.end

    self.x_axis = Vector_2(B0, B1)

    if self.CW:
        self.n_up = self.x_axis.perpendicular(Result.NEGATIVE)
        twisted_test = gu.is_right
        right_side_test = gu.is_left
    else:
        self.n_up = self.x_axis.perpendicular(Result.POSITIVE)
        twisted_test = gu.is_left
        right_side_test = gu.is_right

    p00 = gu.upper_tangent_square(A0, B0, self.r, self.n_up)
    p01 = gu.upper_tangent_square(A0, B1, self.r, self.n_up)
    p10 = gu.upper_tangent_square(A1, B0, self.r, self.n_up)
    p11 = gu.upper_tangent_square(A1, B1, self.r, self.n_up)
```

As in the paper, the main square-specific complication here is the possible twisted support configuration.

#### Twisted test

Code:

```python
if twisted_test(p01, A0, p00) or twisted_test(p11, A1, p10):
    return Zone.TWISTED, None
```

Meaning:

- compare the two support anchors from `A0` to `sq(B0)` and `sq(B1)`,
- compare the two support anchors from `A1` to `sq(B0)` and `sq(B1)`,
- if one of those pairs is twisted relative to the currently selected orientation, then this orientation is not the one to use for the nested construction.

This is one of the main changes in the current solver compared to a proof-oriented reading of the paper:

- the code does not try to salvage the current branch locally,
- it simply marks this branch as `TWISTED`,
- and the top-level `_solve` still evaluates the opposite global orientation separately.

So the algorithmic idea is: "if the nested construction is twisted in this orientation, let the other orientation handle it."


#### Nested, Zone 1

Code:

```python
A1_t00 = right_side_test(A1, A0, p00)
A1_t01 = right_side_test(A1, A0, p01)

if A1_t00 and not A1_t01:
    return Zone.ZONE1, A1
```

Meaning:

- classify `A1` with respect to the two support rays from `A0`,
- if it lies on the Zone 1 side, then `A1` itself is the pivot.

So Zone 1 is the nested analogue of "the endpoint already works as the support pivot."


#### Nested, Zone 2

Code:

```python
elif not A1_t00 and A1_t01:
    return Zone.ZONE2, A0
```

This is the symmetric endpoint case:

- the pivot is `A0`,
- the first `A` stage is empty,
- the middle `B` stage happens while `A` waits at `A0`.


#### Nested, Zone 3

Code:

```python
elif A1_t00 and A1_t01:
    inter = gu.intersect_segments_exact(
        Segment_2(A0, p01),
        Segment_2(A1, p10),
    )
    return Zone.ZONE3, inter
```

Meaning:

- build the cross support segments `A0 -> p01` and `A1 -> p10`,
- if they intersect, that intersection is `A_int`.

This is the "cross-support" nested construction.


#### Nested, Zone 4

Code:

```python
elif not A1_t00 and not A1_t01:
    inter = gu.intersect_segments_exact(
        Segment_2(A0, p00),
        Segment_2(A1, p11),
    )
    return Zone.ZONE4, inter
```

Meaning:

- build the direct support segments `A0 -> p00` and `A1 -> p11`,
- their intersection is `A_int`.

This is the most direct nested intersection construction.


#### Why strict side tests matter

The helpers `gu.is_right(...)` and `gu.is_left(...)` are strict. If a point lies exactly on the supporting line, the predicate returns `False`.

This is a good choice here:

- exact-on-the-line configurations are boundary cases,
- touching is legal in this solver,
- and the code should not force such cases into the wrong open-side branch.

So when a point lies exactly on one of the support lines, it naturally falls into the zone whose pivot construction still makes sense under boundary contact.


#### `NESTED_A` and `NESTED_B`

The direct branch is:

```python
zone, A_int = self.nested(first_robot, second_robot)
path = self.general_motion(first_robot, second_robot, A_int)
```

The symmetric branch is:

```python
zone, A_int = self.nested(second_robot, first_robot)
path = self.general_motion(second_robot, first_robot, A_int)
```

So unlike `MULTI_B`, the nested `B` case is handled by swapping robot roles rather than by reversing time.


### Building the actual motion

Once the classifier has determined the right case and pivot, the rest of the solver becomes uniform.


#### `general_motion`

The full synchronized motion is always built from the same three stages:

```python
step1 = self.step(A0, A_int, B0)
step2 = self.step(B0, B1, A_int)
step3 = self.step(A_int, A1, B1)
```

Interpretation:

1. Move `A` from `A0` to `A_int` while `B` stays at `B0`.
2. Move `B` from `B0` to `B1` while `A` stays at `A_int`.
3. Move `A` from `A_int` to `A1` while `B` stays at `B1`.

Then the code synchronizes the two paths by padding the waiting robot with repeated copies of its current point:

```python
path_A = list(step1)
path_A.extend(PathPoint(A_int) for _ in range(len(step2)))
path_A.extend(step3)

path_B = [PathPoint(B0) for _ in range(len(step1))]
path_B.extend(step2)
path_B.extend(PathPoint(B1) for _ in range(len(step3)))
```

That padding is only a representation choice so both robots have aligned waypoint sequences. It does not mean the waiting robot travels any distance.

This is the key simplification of the current implementation:

- easy, multi, and nested cases all reduce to "find the right pivot,"
- the actual motion construction is completely shared.


#### `step`

The helper `step(start, target, center)` builds the shortest path for one moving square center from `start` to `target` while avoiding the open expanded square centered at `center`.

Code outline:

```python
def step(self, robot_start, robot_target, another_robot):
    if gu.in_square(robot_start, another_robot, self.r) or gu.in_square(robot_target, another_robot, self.r):
        raise ValueError(...)

    if robot_start == robot_target:
        return [PathPoint(robot_start)]

    if not gu.in_square_corr(another_robot, self.r, robot_start, robot_target):
        return [PathPoint(robot_start), PathPoint(robot_target)]

    points = gu.vertices_on_way(another_robot, self.r, robot_start, robot_target, self.CW)
    return [PathPoint(p) for p in points]
```

So there are four situations.

**1. Illegal local step**

If either endpoint lies strictly inside the forbidden square, the step is impossible and the solver raises an error.

This should not happen after correct case analysis. If it does happen, it usually means one of the case assumptions was violated by a numerical or geometric inconsistency.

**2. Trivial step**

If `start == target`, the robot stays where it is.

**3. Straight segment already legal**

If the open segment from `start` to `target` does not enter the open square centered at `another_robot`, the step is just the straight segment.

This includes boundary tangency, because `in_square_corr(...)` is a strict open-corridor test.

**4. Straight segment cuts through the forbidden square**

Then the step must go around the obstacle. For squares, unlike discs, the resulting shortest path is a polyline through boundary anchors and possibly square corners.

That path is computed by:

```python
gu.vertices_on_way(another_robot, self.r, robot_start, robot_target, self.CW)
```


#### How `vertices_on_way(...)` works

This helper is a major part of the current square solver.

The logic is:

1. Choose the first reachable traversal anchor from the start in the selected orientation:
   `closest_traverse_point(start, obstacle, radius, CW)`.
2. Choose the last reachable traversal anchor before the target in the opposite orientation:
   `closest_traverse_point(target, obstacle, radius, not CW)`.
3. Walk along the square vertices in the requested circular order.
4. Return the full polyline
   `start -> ... boundary anchors / corners ... -> target`.

So the zone logic only decides which pivot `A_int` is geometrically correct.
The actual local shortest route around the fixed square is delegated to this generic boundary-traversal primitive.

This is why the current solver can stay relatively compact even though the paper's proof splits into many subcases: once the pivot is fixed, the shortest path around one static square is always built in the same way.



### Arrangement

The arrangement code is only a visualization and debugging layer. After the solver chooses the winning case and zone, `create_arrangement(...)` inserts the corridor boundaries, support segments, witness points, and zone-specific construction objects into a CGAL arrangement so the chosen geometric certificate can be inspected. It does not participate in the path computation itself, and for reading the algorithm it is enough to think of it as a way to display why the solver believed a certain case/zone/pivot was correct.


### Important implementation remarks

1. `in_square(...)` is strict, so touching the expanded square boundary is legal.
2. `in_square_corr(...)` is also strict, so straight-line tangency is treated as collision-free.
3. The solver only supports two axis-aligned square robots in an obstacle-free plane.
4. "Upper" always means upper with respect to the local normal `n_up`, not with respect to the screen y-axis.
5. The multi-case zone checks are intentionally ordered as Zone 2, then Zone 3, then Zone 1, then Zone 4.
6. `MULTI_B` is a time-reversed symmetry of `MULTI_A`, which is why the path builder temporarily flips `self.CW`.
7. `NESTED_B` is handled by swapping robot roles, not by reversing time.
8. `TWISTED` means "this orientation does not certify the nested construction"; the top-level solver still evaluates the opposite orientation.
9. The local shortest-path primitive for squares is polygonal, not circular. That is why the square solver returns ordinary `PathCollection` paths and not arc-annotated paths.
10. Several `ValueError` branches are sanity checks for situations that should be impossible once a case has been correctly certified.


### Short summary

The current `TwoSquareOptimalSolver` follows the paper closely, but the best way to read it is as an algorithmic pipeline:

- validate the square-specific assumptions,
- test both global orientations,
- classify the geometry into easy, multi, or nested,
- recover the correct pivot `A_int`,
- build the same three-stage decoupled motion in every case,
- and let the shared square-detour primitive compute the actual shortest obstacle-skirting polylines.

That is the main picture to keep in mind. The cases decide the pivot. The shared motion builder turns that pivot into the path. The final answer is the shorter of the clockwise and counterclockwise candidates.
