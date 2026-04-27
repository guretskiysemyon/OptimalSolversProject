# Notes For The `TwoDiscsOptimalSolver`

##### Disclaimer
Since this is a study project, some cases may still exhibit unintended behavior, mostly because of numerical issues or imprecision in the circle-geometry computations.
In such situations, I prefer to raise an exception rather than continue with incorrect behavior. This should happen mainly when the observed behavior contradicts
the assumptions of the selected case, for example when no tangent is found even though the point should lie outside the circle.

This file documents the implementation in `TwoDiscsOptimalSolver.py`.



I keep the paper notation:

- `A0`, `A1` are the start and goal of the first robot in the current orientation.
- `B0`, `B1` are the start and goal of the second robot in the current orientation.
- `s = r_A + r_B` is the sum of the robot radii.

The main difference from the older notes is that the current solver is written around the full algorithmic pipeline:

1. validate the instance,
2. solve once for a counterclockwise global rotation and once for a clockwise global rotation,
3. classify the geometry into one of the paper cases,
4. compute an intermediate point `A_int` when needed,
5. build the actual decoupled motion with a shared motion primitive,
6. keep the shorter valid path.

So in this note I put the emphasis on the algorithm and the path construction, and only briefly explain the arrangement code.


### Legal scene

Before anything else the solver checks that the scene satisfies the assumptions under which the paper and the implementation work.

```python
def _is_ligall_instance(self) -> None:
    robots = self.scene.robots

    if len(robots) != 2:
        raise ValueError(...)
    if self.scene.obstacles:
        raise NotImplementedError(...)
    if not isinstance(robots[0], RobotDisc) or not isinstance(robots[1], RobotDisc):
        raise ValueError(...)
    if robots[0].radius <= 0 or robots[1].radius <= 0:
        raise ValueError(...)

    self.s = robots[0].radius + robots[1].radius

    if disc_gu.in_circle(B0, self.s, A0):
        raise ValueError(...)
    elif disc_gu.in_circle(A1, self.s, B1):
        raise ValueError(...)
```

The assumptions are:

1. There are exactly two robots.
2. Both robots are discs.
3. Both radii are positive.
4. The workspace is obstacle-free.
5. The start placement is legal: `A0` and `B0` do not overlap.
6. The final placement is legal: `A1` and `B1` do not overlap.

Important implementation detail:

- `disc_gu.in_circle(...)` is a strict test. A point on the boundary of the circle is considered legal, while a point strictly inside is illegal.

This boundary convention is used consistently throughout the solver. It matters especially for exact tangent cases.


### High-level solver flow

The top-level `_solve` method is one of the main changes compared to the older notes.

```python
def _solve(self) -> PathCollectionWithArc:
    self._is_ligall_instance()

    self.CW = False
    case_CCW, zone_CCW, path_CCW = self.case_classifier()

    self.CW = True
    case_CW, zone_CW, path_CW = self.case_classifier()

    # choose the shorter path
    # optionally build arrangement for the chosen solution
    return chosen_path
```

This means the solver does **not** assume in advance that the optimal motion is clockwise or counterclockwise. It explicitly computes both candidates and compares their total path lengths.

That matches the paper well: for many configurations one orientation is optimal among all net counterclockwise motions, and the other is optimal among all net clockwise motions, and the globally optimal answer is the shorter of the two.


### Geometric primitives used by the code

The paper uses circles, corridors, cones, tangents, and domination. The current code implements these ideas through helper functions in `disc_geometry_utils.py`.

The most important conventions are:

- `s-circ(P)` means the radius-`s` exclusion circle centered at `P`.
- `s-corr(P, Q)` is implemented by `in_circle_corr(point, s, P, Q)`.
- Corridor membership is also strict: points on the boundary are treated as outside.
- "Upper" is not necessarily global up. It is defined relative to a local axis `x_axis`.
- `x_axis` is chosen from `B0 -> B1` for the CCW analysis and from `B1 -> B0` for the CW analysis.

Note that this axis is used only to define the positive `y_axis` direction. The code does not use it to determine relative left/right position. Therefore, to simulate a reflection across the `x_axis`, I simply reverse the direction of `x_axis`. In a full geometric reflection, `x_axis` would remain unchanged and only the direction of `y_axis` would be reversed.

So when the code asks for an "upper tangent", it really means "the tangent on the positive normal side of the chosen orientation".

This is very important. Without this convention, the same formulas would not work for both rotation directions.

### Case classifier

The classifier is driven by the four predicates from the paper:

- `A0 in s-corr(B0, B1)`
- `A1 in s-corr(B0, B1)`
- `B0 in s-corr(A0, A1)`
- `B1 in s-corr(A0, A1)`

In code:

```python
A0_corr = disc_gu.in_circle_corr(A0, self.s, B0, B1)
A1_corr = disc_gu.in_circle_corr(A1, self.s, B0, B1)
B0_corr = disc_gu.in_circle_corr(B0, self.s, A0, A1)
B1_corr = disc_gu.in_circle_corr(B1, self.s, A0, A1)
```

The current implementation returns one of six top-level cases:

- `CASE_1A`
- `CASE_1B`
- `CASE_2A`
- `CASE_2B`
- `CASE_3A`
- `CASE_3B`

The `a` and `b` cases are symmetric versions of each other.
The code avoids duplicating proofs and formulas by reducing everything to the `a` versions through swapping the robot roles or reversing the start/goal orientation.

The classifier logic is:

```python
if not A0_corr and not B1_corr:
    return CASE_1A
elif not A1_corr and not B0_corr:
    return CASE_1B
elif A0_corr and B0_corr:
    return CASE_2A
elif A1_corr and B1_corr:
    return CASE_2B
elif A0_corr and A1_corr and not B0_corr and not B1_corr:
    return CASE_3A
elif B0_corr and B1_corr and not A0_corr and not A1_corr:
    return CASE_3B
else:
    raise ValueError("Undefined case")
```

A useful way to think about it:

- Case 1 means straight translations are possible in the right order.
- Case 2 means one start-goal pair interferes with the other in a mixed way.
- Case 3 means both `A` endpoints lie in the corridor of `B`, while both `B` endpoints stay outside the corridor of `A`, or vice versa by symmetry.

If we fall into the final `else`, that should be treated as "the implementation did not find a valid paper case for this configuration". In normal use, this should be impossible because the case division is complete, so reaching this branch is a strong signal of a numerical issue. In that situation, I choose to stop the run and raise an exception.



### Case 1

Case 1 is the only situation in which the motion is fully straight-line.

For `CASE_1A` the solver does:

```python
path = self.general_motion(first_robot, second_robot, A0)
```

Because `A_int = A0`, the first stage `A0 -> A_int` is empty. So the actual motion is:

1. `B` moves straight from `B0` to `B1`.
2. `A` moves straight from `A0` to `A1`.

For `CASE_1B` the solver calls:

```python
path = self.general_motion(second_robot, first_robot, B0)
```

This is the symmetric version:

1. `A` moves straight from `A0` to `A1`.
2. `B` moves straight from `B0` to `B1`.

So the code still uses the same generic `general_motion(...)` builder even in Case 1. The trick is simply to choose an intermediate point equal to the current start point of the robot that should wait first.

In Case 1, the symmetry between subcases `a'` and `b'` is robot-wise, so we switch the robot roles when we move from case `a'` to case `b'`.

### Case 2

![Case 2 visualization](images/case2disc.png)

Case 2 is where the intermediate point computation becomes important.

The current implementation handles `CASE_2A` directly and reduces `CASE_2B` to it by symmetry.

For `CASE_2A` we call:

```python
zone, A_int = self.case_2_zone(A0, A1, B0, B1)
path = self.general_motion(first_robot, second_robot, A_int)
```

For `CASE_2B` we call:

```python
zone, A_int = self.case_2_zone(A1, A0, B1, B0)
self.CW = not self.CW
path = self.general_motion(first_robot, second_robot, A_int)
self.CW = not self.CW
```

In Case 2, the symmetry is time-wise. We swap the start and goal positions of both robots and run the Case 2 classifier on that reversed instance. Note that robot `A` still moves first to `A_int`, and only then does robot `B` move. However, because this motion is the time-reversed version of case `a'`, we must also reverse its turning direction. That is why the temporary flip of `self.CW` is intentional.

#### Shared setup for Case 2

At the start of `case_2_zone`, the code chooses the orientation axis:

```python
if self.CW:
    self.x_axis = Vector_2(B1, B0)
else:
    self.x_axis = Vector_2(B0, B1)
```

Then it computes two fundamental geometric objects:

```python
uppermost_point_B0 = disc_gu.normal_extreme_point(B0, self.s, self.x_axis, up=True)
ut_A0_B0 = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis)
```

Interpretation:

- `uppermost_point_B0` is the point on `s-circ(B0)` that is highest relative to the current orientation.
- `ut_A0_B0` is the upper tangent point from `A0` to `s-circ(B0)`.

These define the reference arc on `s-circ(B0)` used by Zone 1 and Zone 2.

Why is `uppermost_point_B0 is None` considered an error?

- `normal_extreme_point` can return `None` only when `x_axis` is degenerate.
- Here that would mean `B0 == B1`.
- But if `B0 == B1`, Case 2 cannot hold in a legal scene because `A0 in s-corr(B0, B1)` would reduce to `A0 in s-circ(B0)`, which would violate start legality.

The same style of reasoning explains why a missing upper tangent is treated as an error: inside Case 2, the relevant point should not lie strictly inside the forbidden circle.


#### Case 2, Zone 1

Code:

```python
ut_A1_B0, lt_A1_B0 = disc_gu.all_tangent_points(
    A1, B0, self.s, ordered=True, x_axis=self.x_axis
)

if ut_A1_B0 is not None and disc_gu.on_arc_test_by_segments(
    B0, self.s, ut_A0_B0, uppermost_point_B0, ut_A1_B0
):
    return Zone.ZONE1, A1

if lt_A1_B0 is not None and disc_gu.on_arc_test_by_segments(
    B0, self.s, ut_A0_B0, uppermost_point_B0, lt_A1_B0
):
    return Zone.ZONE1, A1
```

Meaning:

- We test whether **some** tangent from `A1` to `s-circ(B0)` lies on the minor arc from `ut_A0_B0` to `uppermost_point_B0`.
- If yes, then `A1` itself is a valid pivot point, so `A_int = A1`.

This matches the paper's idea for Zone 1: if the endpoint itself already has the correct support geometry, then there is no need to introduce a new pivot different from `A1`.

Why is checking both tangents necessary?

- The zone definition only requires that **one** tangent works.
- So the code must test both the upper and lower tangent from `A1`.

Why is the arc test safe here?

- `on_arc_test_by_segments(...)` is written for the minor arc.
- In this setting the arc from `ut_A0_B0` to the orientation-dependent top point is exactly the intended short arc.
- Boundary cases where the arc degenerates would push us out of strict corridor membership, so they should not occur in a true Case 2 legal configuration.


#### Case 2, Zone 2

Code:

```python
ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis)
inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A1, ut_A1_B1), B0, self.s)

if inter1 is not None and on the reference arc:
    return Zone.ZONE2, inter1
elif inter2 is not None and on the reference arc:
    return Zone.ZONE2, inter2
```

Meaning:

- We shoot the upper tangent segment from `A1` toward `s-circ(B1)`.
- We look for where that segment meets `s-circ(B0)`.
- If one of those intersection points lies on the same reference arc used above, that intersection is the correct intermediate point.

So Zone 2 is the first case where `A_int` is neither `A0` nor `A1`, but a geometrically constructed point on `s-circ(B0)`.

Intuition:

- `A1` is not itself a valid pivot as in Zone 1.
- However, the tangent from `A1` toward `B1` enters the correct support region by first touching `s-circ(B0)`.
- That entry point is exactly the place where the decoupled three-stage motion should switch.


#### Case 2, Zone 3

Code:

```python
inter1 = disc_gu.intersect_segments(
    Segment_2(A0, ut_A0_B0),
    Segment_2(A1, ut_A1_B1),
)
if inter1 is not None:
    return Zone.ZONE3, inter1
```

Meaning:

- Take the upper tangent segment from `A0` to `s-circ(B0)`.
- Take the upper tangent segment from `A1` to `s-circ(B1)`.
- If they intersect, that intersection is `A_int`.

This is a very clean zone geometrically: the pivot is where the two supporting tangent constructions meet.

Why is this checked after Zone 2?

- If the `A1 -> ut_A1_B1` segment already intersects the reference arc on `s-circ(B0)`, then the correct classification is Zone 2.
- Only when that fails do we test whether the two support lines meet directly.


#### Case 2, Zone 4

Zone 4 is the fallback case and the most delicate one.

Code structure:

```python
if not disc_gu.in_circle(A0, self.s, B1):
    A_int = A0
else:
    if disc_gu.in_circle(B1, 2 * self.s, B0) and disc_gu.in_circle(ut_A0_B0, self.s, B1):
        A_int, _ = disc_gu.intersect_s_circles(B0, B1, self.x_axis, self.s)
    else:
        inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A0, ut_A0_B0), B1, self.s)
        A_int = inter1 if inter1 is not None else inter2

domination = disc_gu.dominates(A1, A_int, B0, B1, self.s, self.x_axis)
if domination:
    return Zone.ZONE4, A_int
```

In this zone, the article introduces a more complicated subcase division for the geometric proof, because in some subcases the optimal motion is found in the clockwise direction. Since the implementation already evaluates both directions, I chose to simplify the code and the decision process: it selects a candidate `A_int`, constructs the corresponding motion even when the globally optimal solution may end up being clockwise, and then compares the final clockwise and counterclockwise motions.

For this to work, we must verify that `A_int` does not lie inside `B1`, because robot `B` has to complete its motion while robot `A` waits at `A_int`. In every branch used here, that condition is satisfied.


The logic is:
1. If `A0` is already outside `s-circ(B1)`, then we can reuse `A0` as the pivot candidate.
2. If `A0` lies inside `s-circ(B1)`, then `A_int` must be pushed forward (outside of `B1`).
3. When the two exclusion circles interact in the right way, the code chooses the orientation-dependent upper intersection of `s-circ(B0)` and `s-circ(B1)`.
4. Otherwise it uses the first intersection of the segment `A0 -> ut_A0_B0` with `s-circ(B1)`.
5. Finally, it verifies that `A_int` dominates `A1` with respect to both `B` circles.

The domination test is the real certificate for Zone 4.
Without it, we only have a candidate pivot.
With it, we know that the geometry is correct for the intended three-stage motion.

If domination fails, the code returns `Zone.UNDEFINED, None`.
This is not meant to be a normal output. It means that none of the four Case 2 zone constructions certified the case.


### Case 3

![Case 3 visualization](images/case3disc.png)

Case 3 is conceptually cleaner than Case 2 in the current implementation.

The direct case is:

```python
A0_corr and A1_corr and not B0_corr and not B1_corr
```

The symmetric case is:

```python
B0_corr and B1_corr and not A0_corr and not A1_corr
```

Again, the code solves one orientation directly and the other by swapping the robot roles.

The same `x_axis` convention is used:

```python
if self.CW:
    self.x_axis = Vector_2(B1, B0)
else:
    self.x_axis = Vector_2(B0, B1)
```


#### Case 3, Zone 1

Code:

```python
domination = disc_gu.dominates(A0, A1, B0, B1, self.s, self.x_axis)
if domination:
    return Zone.ZONE1, A1
```

Meaning:

- If `A1` dominates `A0` with respect to the two exclusion circles, then `A1` itself is a valid pivot.
- So `A_int = A1`.

Operationally this means:

1. `A` moves from `A0` to `A1`,
2. `B` moves while `A` waits at `A1`,
3. the final `A_int -> A1` stage is empty.


#### Case 3, Zone 2

Code:

```python
domination = disc_gu.dominates(A1, A0, B0, B1, self.s, self.x_axis)
if domination:
    return Zone.ZONE2, A0
```

This is the symmetric version of Zone 1.

- If `A0` dominates `A1`, then `A0` is already the correct pivot.
- So the first `A` stage is empty, `B` moves in the middle, and then `A` finishes.


#### Case 3, Zone 3

Code:

```python
ut_A0_B1 = disc_gu.upper_tangent(A0, B1, self.s, self.x_axis)
ut_A1_B0 = disc_gu.upper_tangent(A1, B0, self.s, self.x_axis)
interA0p1 = disc_gu.intersect_segments(
    Segment_2(A0, ut_A0_B1),
    Segment_2(A1, ut_A1_B0),
)
if interA0p1 is not None:
    return Zone.ZONE3, interA0p1
```

Meaning:

- Build the cross tangents: `A0` to `B1`, and `A1` to `B0`.
- If those two tangent segments intersect, their intersection is the pivot point.

This is the Case 3 analogue of the tangent-intersection construction in Case 2 Zone 3.


#### Case 3, Zone 4

Code:

```python
ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis)
ut_A0_B0 = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis)
interA0p0 = disc_gu.intersect_segments(
    Segment_2(A0, ut_A0_B0),
    Segment_2(A1, ut_A1_B1),
)
if interA0p0 is not None:
    return Zone.ZONE4, interA0p0
```

Meaning:

- Build the direct tangents: `A0` to `B0`, and `A1` to `B1`.
- If those tangent segments intersect, that intersection is the pivot point.

If none of the four Case 3 zone tests succeed, the function returns `Zone.UNDEFINED, None`.
As in Case 2, that should be read as an exceptional situation, not a normal branch.


### The role of domination

The helper `disc_gu.dominates(q_dominated, p_dominates, B0, B1, s, x_axis)` is central in Case 2 Zone 4 and Case 3 Zones 1-2.

Geometrically, it builds the upper tangents from `p_dominates` to both exclusion circles and orients those tangent lines so that the positive side is the "up" side relative to `x_axis`.

Then it checks whether `q_dominated` lies in the allowed side of both lines.

So when domination returns `True`, the point `p_dominates` can serve as the support pivot in the proof structure used by the paper.

In simpler words:

- the pivot sees both circles in the correct direction,
- the other point lies inside the wedge controlled by those support lines,
- therefore the convex/tangent construction used by the path builder is valid.


### Building the actual motion

Once the case logic has produced the correct `A_int`, the rest of the solver becomes uniform.


#### `general_motion`

The whole motion is built from exactly three steps:

```python
step1 = self.step(A0, A_int, B0)
step2 = self.step(B0, B1, A_int)
step3 = self.step(A_int, A1, B1)
```

Interpretation:

1. Move `A` from `A0` to the pivot `A_int` while `B` stays at `B0`.
2. Move `B` from `B0` to `B1` while `A` stays at `A_int`.
3. Move `A` from `A_int` to `A1` while `B` stays at `B1`.

This is the decoupled motion promised by the paper: only one robot moves at a time.

The code then pads the stationary robot path with repeated copies of its current point so that both paths have matching waypoint counts.

That padding is only a representation detail. It does not mean the stationary robot travels any distance.

This design is very useful because:

- Case 1 becomes a special case with one empty `A` stage.
- Case 2 and Case 3 both reduce to "find the right pivot, then run the same builder".
- The total number of straight and arc primitives stays small, matching the paper's bounded-complexity description.


#### `step`

`step(start, target, center)` builds the shortest path for one robot from `start` to `target` while avoiding the radius-`s` exclusion circle centered at `center`.

It handles the following situations.

**1. Illegal step input**

If the start or target lies strictly inside the exclusion circle, the step is impossible and the function raises:

```python
if disc_gu.in_circle(robot_start, self.s, another_robot) or disc_gu.in_circle(robot_target, self.s, another_robot):
    raise ValueError(...)
```

This should not happen when the case analysis is correct, but it may still occur because of numerical issues in the circle computations.

**2. Trivial step**

If `start == target`, the path is just one stationary point.

**3. Straight segment is already valid**

The code computes the intersection of the straight segment with the exclusion circle:

```python
inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(robot_start, robot_target), another_robot, self.s)
```

If fewer than two intersection points lie on the segment, it returns the straight segment:

```python
if inter1 is None or inter2 is None:
    return [PathPoint(robot_start), PathPoint(robot_target)]
```

This includes tangent contact.
That is correct because the solver allows boundary contact and only forbids entering the interior of the exclusion disc.

**4. The straight segment cuts through the forbidden interior**

Then the step must go around the circle.
The code stores arc metadata:

```python
arc_data = {
    "arc": {
        "cx": another_robot.x().to_double(),
        "cy": another_robot.y().to_double(),
        "clockwise": self.CW,
    }
}
```

and then distinguishes four subcases.

**4a. Start and target are both on the circle**

Return the directed arc from start to target.

**4b. Start is on the circle, target is outside**

Choose the tangent from the target whose direction matches the global rotation, then use:

1. arc from `start` to that tangent point,
2. straight segment to `target`.

**4c. Start is outside, target is on the circle**

Symmetric to the previous case:

1. straight segment to the correct tangent point,
2. directed arc to `target`.

**4d. Start and target are both outside, but the segment crosses the circle**

Use the standard tangent-arc-tangent construction:

1. straight from `start` to the tangent point chosen with direction `self.CW`,
2. arc on the exclusion circle,
3. straight from the second tangent point to `target`.

The helper `tangent_with_direction(...)` is what ensures the tangency agrees with the selected clockwise or counterclockwise global motion.

So the real output of the case analysis is not only the pivot `A_int`. It also fixes the global turning direction, and that direction controls every arc built by `step`.


### Arrangement

The arrangement code is only for visualization and debugging. After the solver chooses the winning case and zone, `create_arrangement(...)` inserts markers, corridor boundaries, tangents, circle-derived witness points, and zone-specific construction segments into a CGAL arrangement. It does **not** participate in the path computation itself. Its role is to expose the geometric certificate that justified the selected case, so it is useful for understanding and debugging the solver, but not part of the optimization logic.

I am aware that this module has additional functionality in `discopygal`, but I thought it would be sufficient for basic visualization.


### Important implementation remarks

1. The corridor test is strict, so a point on the corridor boundary is treated as outside. This affects exact equality cases and can move a configuration from one logical branch to another.
2. The circle interior test is also strict, so tangency is allowed.
3. The code relies on orientation-dependent notions such as "upper tangent" and "uppermost point". Those are relative to `x_axis`, not to the global screen coordinates.
4. Several `ValueError` branches are sanity checks for situations that should be impossible once we are already inside a certified case. They are there to catch hidden bugs or numerical inconsistencies.
5. `CASE_2B` is not just a copy of `CASE_2A`; it needs a temporary reversal of the turning direction while building the actual path.
6. The full solver structure is "classify first, then build". This is cleaner than hard-coding separate motion constructors for every case.


### Short summary

The current implementation follows the paper's idea very closely, but in a more modular way than the older notes suggested:

- the classifier decides which geometric proof pattern applies,
- the zone logic computes the correct pivot point `A_int`,
- `general_motion` converts that pivot into a uniform three-stage decoupled motion,
- `step` turns each stage into a shortest straight-or-arc path around one exclusion circle,
- `_solve` finally compares the clockwise and counterclockwise candidates and returns the shorter one.

That is the main picture to keep in mind when reading the code.
