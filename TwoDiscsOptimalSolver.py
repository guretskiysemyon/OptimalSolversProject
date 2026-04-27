"""Optimal solver for two translating discs in an obstacle-free scene."""

from typing import Any

from discopygal.solvers_infra.Solver import Solver
from PathWithArcs import PathCollectionWithArc, PathWithArcs
from discopygal.solvers_infra import PathPoint, RobotDisc

from discopygal.bindings import Point_2, Segment_2, Arrangement_2, Circle_2, Aos2, Curve_2, Vector_2, Ker, FT
import disc_geometry_utils as disc_gu
from enum import Enum

class Zone(Enum):
    """Geometric zone used by the disc case analysis."""

    UNDEFINED = -1
    ZONE1 = 1
    ZONE2 = 2
    ZONE3 = 3
    ZONE4 = 4

    def __str__(self) -> str:
        return self.name


class Case(Enum):
    """Top-level cases from the two-disc optimal-motion classification."""

    CASE_1A = 1
    CASE_1B = 2
    CASE_2A = 3
    CASE_2B = 4
    CASE_3A = 5
    CASE_3B = 6

    def __str__(self) -> str:
        return self.name


class TwoDiscsOptimalSolver(Solver):
    """Compute a shortest decoupled motion for two disc robots."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.arr: Arrangement_2 | None = None
        self.s: FT | None = None
        self.x_axis: Vector_2 | None = None
        self.CW: bool = False

    def _solve(self) -> PathCollectionWithArc:
        """Evaluate both rotation directions and keep the shorter valid motion."""
        self._is_ligall_instance()

        # The classifier is directional, so we evaluate both orientations and
        # keep the shorter synchronized motion.
        self.CW = False
        case_CCW, zone_CCW, path_CCW = self.case_classifier()
        path_legth_CCW = path_CCW.get_paths_length_sum()
        # path_legth_CCW = 200

        self.CW = True
        case_CW, zone_CW, path_CW = self.case_classifier()
        path_legth_CW = path_CW.get_paths_length_sum()
        # path_legth_CW = 200

        if path_legth_CCW <= path_legth_CW:
            self.CW = False
            case ,zone, path = case_CCW, zone_CCW, path_CCW
            self.log(f"Chosen CCW direction")
            # return path_CCW
        else:
            self.CW = True
            case ,zone, path = case_CW, zone_CW, path_CW
            self.log(f"Chosen CW direction")    
        self.log(f"Case: {case_CW}\nZone: {zone_CW}")
            # return path_CW
        
        try:
            self.create_arrangement(case, zone)
        except Exception as exc:
            self.arr = None
            self.log(f"Debug geometry skipped: {exc}")
        # self.create_geometry(case, zone)
        
        return path

    def case_classifier(self) -> tuple[Case, Zone, PathCollectionWithArc]:
        """
        Classify the current instance according to the paper's case table.

        Only the ``a`` orientation is checked directly. The corresponding ``b``
        case is produced by swapping the robot roles.
        """
        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]

        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end


        # A0 in s-corr(B0,B1)
        A0_corr = disc_gu.in_circle_corr(A0, self.s, B0, B1)
        A1_corr = disc_gu.in_circle_corr(A1, self.s, B0, B1)
        B0_corr = disc_gu.in_circle_corr(B0, self.s, A0, A1)
        B1_corr = disc_gu.in_circle_corr(B1, self.s, A0, A1)

                

        if not A0_corr and not B1_corr:     # 1a
            path = self.general_motion(first_robot, second_robot, A0)
            return Case.CASE_1A, Zone.UNDEFINED, path
        
        elif not A1_corr and not B0_corr:   # 1b
            path = self.general_motion(second_robot, first_robot, B0)
            return Case.CASE_1B, Zone.UNDEFINED, path

        elif A0_corr and B0_corr:   # 2a
            # self.x_axis = Vector_2(B0, B1)
            zone, A_int = self.case_2_zone(A0, A1, B0, B1)  #A0, A1, B0, B1
            if A_int is None:
                path = PathCollectionWithArc()
            else:
                path = self.general_motion(first_robot, second_robot, A_int)        
            return Case.CASE_2A, zone, path

        elif A1_corr and B1_corr:   # 2b
            # self.x_axis = Vector_2(B1, B0)
            zone, A_int = self.case_2_zone(A1, A0, B1, B0) #A0, A1, B0, B1
            if A_int is None:
                path = PathCollectionWithArc()
            else:
                self.CW = not self.CW
                path = self.general_motion(first_robot, second_robot, A_int)        
                self.CW = not self.CW
            return Case.CASE_2B, zone, path
                

        elif A0_corr and A1_corr and not B0_corr and not B1_corr:  # 3a 
            #self.x_axis = Vector_2(B0, B1)
            zone, A_int = self.case_3_zone(first_robot, second_robot)
            if A_int is None:
                path = PathCollectionWithArc()
            else:
                path = self.general_motion(first_robot, second_robot, A_int)   
            return Case.CASE_3A, zone, path
        
        elif B0_corr and B1_corr and not A0_corr and not A1_corr:   # 3b
            #self.x_axis = Vector_2(A0, A1)
            zone, A_int = self.case_3_zone(second_robot, first_robot)
            if A_int is None:
                path = PathCollectionWithArc()
            else:
                path = self.general_motion(second_robot, first_robot, A_int)
            return Case.CASE_3B, zone, path
        else:
            raise ValueError("Undefined case. Something went wrong in case classification.")
        



    def case_2_zone(
        self, A0: Point_2, A1: Point_2, B0: Point_2, B1: Point_2
    ) -> tuple[Zone, Point_2 | None]:
        """Resolve the zone and intermediate point for a Case 2 configuration."""
        if self.CW:
            self.x_axis = Vector_2(B1, B0)
        else:            
            self.x_axis = Vector_2(B0, B1)


        # Zone 1
        uppermost_point_B0 = disc_gu.normal_extreme_point(B0, self.s, self.x_axis, up=True) # 1, 2
        if uppermost_point_B0 is None:
            raise ValueError("Uppermost point is None.")
        
        ut_A0_B0  = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis) # 1, 2 , 3
        if ut_A0_B0 is None:
            raise ValueError("Upper tangent A0 to B0 is None.")


        # Zone 1 
        ut_A1_B0, lt_A1_B0 = disc_gu.all_tangent_points(A1, B0, self.s, ordered=True, x_axis=self.x_axis) # 1

        # If upper is on the arc
        if ut_A1_B0 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, ut_A1_B0):
            return Zone.ZONE1, A1
        # If lowe is on the arc.
        if lt_A1_B0 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, lt_A1_B0):
            return Zone.ZONE1, A1

        
        # Zone 2
        ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis) # 2, 3
        if ut_A1_B1 is None:
            raise ValueError("upper tangent from A1 to B1 is None.")

        inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A1, ut_A1_B1), B0, self.s) # 2

        if inter1 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, inter1):
            return Zone.ZONE2, inter1
        elif inter2 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, inter2):
            return Zone.ZONE2, inter2
        
        # Zone 3
        inter1 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B0), Segment_2(A1,ut_A1_B1))
        if inter1 is not None:
            return Zone.ZONE3, inter1
        


        # Zone 4
        if not disc_gu.in_circle(A0, self.s, B1):
            A_int = A0
        
        else:
            if disc_gu.in_circle(B1, 2 * self.s, B0) and disc_gu.in_circle(ut_A0_B0, self.s, B1):
                A_int, _ = disc_gu.intersect_s_circles(B0, B1, self.x_axis, self.s)
                if A_int is None:
                    raise ValueError("Something wrong. Circles do not intersect.")
            else:
                inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A0, ut_A0_B0), B1, self.s)
                if inter1 is None and inter2 is None:
                    raise ValueError("Something wrong. Tangent of A0 to B0 does not intersect B1 circ when A0 in B1 circ.")
                A_int = inter1 if inter1 is not None else inter2


        domination = disc_gu.dominates(A1, A_int, B0, B1, self.s, self.x_axis)
        if domination is None:
            raise ValueError("Case 2, Zone 4: domination test failed. One of the tangnets is None.")

        if domination:
            return Zone.ZONE4, A_int

        return Zone.UNDEFINED, None


    def case_3_zone(
        self, first_robot: RobotDisc, second_robot: RobotDisc
    ) -> tuple[Zone, Point_2 | None]:
        """Resolve the zone and intermediate point for a Case 3 configuration."""
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        if self.CW:
            self.x_axis = Vector_2(B1, B0)
        else:
            self.x_axis = Vector_2(B0, B1)


        
        # Zone 1
        domination  = disc_gu.dominates(A0, A1, B0 , B1, self.s,  self.x_axis)
        if domination is None:
            raise ValueError("Case 3: domination test failed. One of the tangnets is None.")
        if disc_gu.dominates(A0, A1, B0 , B1, self.s,  self.x_axis):
            return Zone.ZONE1, A1
        
        #Zone 2
        domination  = disc_gu.dominates(A1, A0, B0 , B1, self.s,  self.x_axis)
        if domination is None:
            raise ValueError("Case 3: domination test failed. One of the tangnets is None.")
        if disc_gu.dominates(A1, A0, B0 , B1, self.s,  self.x_axis):
            return Zone.ZONE2, A0
        

        
        # Zone 3
        ut_A0_B1 = disc_gu.upper_tangent(A0, B1, self.s, self.x_axis) # 2, 3, 4
        ut_A1_B0 = disc_gu.upper_tangent(A1, B0, self.s, self.x_axis) # 1, 3, 4
        if ut_A0_B1 is None or ut_A1_B0 is None:
            raise ValueError("A0 or A1 has no tangents to B0 or B1 in case 3.")

        interA0p1 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B1), Segment_2(A1, ut_A1_B0)) # 3
        
        if interA0p1 is not None:
            return Zone.ZONE3, interA0p1
        

        # Zone 4
        ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis) # 1, 3, 4
        ut_A0_B0 = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis) # 2, 3, 4
        if ut_A1_B1 is None or ut_A0_B0 is None:
            raise ValueError("A0 or A1 has no tangents to B0 or B1 in case 3.")


        interA0p0 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B0), Segment_2(A1, ut_A1_B1)) # 4
        
        if interA0p0 is not None:
            return Zone.ZONE4, interA0p0
        
        return Zone.UNDEFINED, None
            
        

            


    def general_motion(
        self, first_robot: RobotDisc, second_robot: RobotDisc, A_int: Point_2
    ) -> PathCollectionWithArc:
        """Build the synchronized three-stage motion once the pivot point is known."""
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        # The motion is always decomposed into:
        # 1. Move robot A to the intermediate point.
        # 2. Move robot B while A waits.
        # 3. Move robot A from the intermediate point to its goal.
        step1 = self.step(A0, A_int, B0)
        step2 = self.step(B0, B1, A_int)
        step3 = self.step(A_int, A1, B1)

        if step1 is None or step2 is None or step3 is None:
            raise ValueError("Sommething went wron in step building process.")

        path_A = list(step1)
        path_A.extend(PathPoint(A_int) for _ in range(len(step2)))
        path_A.extend(step3)

        path_B = [PathPoint(B0) for _ in range(len(step1))]
        path_B.extend(step2)
        path_B.extend(PathPoint(B1) for _ in range(len(step3)))

        return PathCollectionWithArc({
            first_robot: PathWithArcs(path_A),
            second_robot: PathWithArcs(path_B),
        })


    def step(
        self, robot_start: Point_2, robot_target: Point_2, another_robot: Point_2
    ) -> list[PathPoint] | None:
        """Construct a single robot move that stays outside the other robot's disc."""
        if disc_gu.in_circle(robot_start, self.s,  another_robot) or disc_gu.in_circle(robot_target, self.s, another_robot):
            raise ValueError("Start or target is in the circle needed to avoid. No path possible.")
        
        # If source and target are the same, then just return source
        if robot_start == robot_target:
            return [PathPoint(robot_start)]

        # Fine intersection of source->target line with circle. If there is no or one, then straight line.
        inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(robot_start, robot_target), another_robot, self.s)
        
        

        if inter1 is None or inter2 is None:
            return [PathPoint(robot_start), PathPoint(robot_target)]
            
        
        # General data for arc
        arc_data = {
            "arc": {
                "cx": another_robot.x().to_double(),
                "cy": another_robot.y().to_double(),
                # "r": another_robot.radius,
                "clockwise": self.CW
            }}


        # Check edge cases. What if souce or target lie in circle.
        start_on_circ = disc_gu.on_circle(robot_start, self.s, another_robot)
        target_on_circ =  disc_gu.on_circle(robot_target, self.s, another_robot)

        # All 4 combinations.
        if start_on_circ and target_on_circ:
            return [
                PathPoint(robot_start, arc_data),
                PathPoint(robot_target)
                ]
        elif start_on_circ and not target_on_circ:
            # T = gu.tanget_with_direction(robot_target, another_robot, self.s, gu.Rotation.CW)
            T = disc_gu.tangent_with_direction(robot_target, another_robot, self.s, not self.CW)

            if T is not None:
                return[
                PathPoint(robot_start, arc_data),
                PathPoint(T),
                PathPoint(robot_target)
                ]
        elif not start_on_circ and target_on_circ:
            # T = gu.tanget_with_direction(robot_start, another_robot, self.s, gu.Rotation.CCW)
            T = disc_gu.tangent_with_direction(robot_start, another_robot, self.s, self.CW)

            if T is not None:            
             return [
                PathPoint(robot_start),
                PathPoint(T, arc_data),
                PathPoint(robot_target)
                ]
        else:
            # T_start = gu.tanget_with_direction(robot_start, another_robot, self.s, gu.Rotation.CCW)
            # T_end = gu.tanget_with_direction(robot_target, another_robot, self.s, gu.Rotation.CW)
            T_start = disc_gu.tangent_with_direction(robot_start, another_robot, self.s, self.CW)
            T_end = disc_gu.tangent_with_direction(robot_target, another_robot, self.s, not self.CW)
            if T_start is not None and T_end is not None:
                return [
                PathPoint(robot_start),
                PathPoint(T_start, arc_data),
                PathPoint(T_end),
                PathPoint(robot_target)
                ]

    def _is_ligall_instance(self) -> None:
        """Validate the solver assumptions for the current two-disc scene."""
        robots = self.scene.robots
        
        if len(robots) != 2:
            raise ValueError("TwoDiscSolver only supports scenes with exactly 2 robots.")
        if self.scene.obstacles:
            raise NotImplementedError(
            "Doesn't support scene with obstacles."
            )
        
        if not isinstance(robots[0], RobotDisc) or not isinstance(robots[1], RobotDisc):
            raise ValueError("Robot should have disc shape.")

        if robots[0].radius <= 0 or robots[1].radius <= 0:
            raise ValueError("Robot radii must be positive.")

        self.s = robots[0].radius + robots[1].radius
        
        A0 = robots[0].start
        A1 = robots[0].end
        B0 = robots[1].start
        B1 = robots[1].end

        if disc_gu.in_circle(B0, self.s, A0):
            raise ValueError("Wrong instance. Robots start positions must not intersect.")
        elif disc_gu.in_circle(A1, self.s, B1):
            raise ValueError("Wrong instance. Robots end positions must not intersect.")




###### Arrangement 
    
    def get_arrangement(self) -> Arrangement_2 | None:
        """
        Return an arrangement (if applicable).
        Can be overridded by solvers.

        :return: arrangement
        :rtype: :class:`~discopygal.bindings.Arrangement_2`
        """
        return self.arr



    def create_arrangement(self, case: Case, zone: Zone) -> None:
        """Build a CGAL arrangement that visualizes the chosen case construction."""
        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]

        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end
        self.arr = Arrangement_2()

        point_radius = (self.s * self.s) / 10000

        arrangement_elements = []
        arrangement_elements.extend(self.add_point_marker_arr(A0, point_radius)) # A0_p
        arrangement_elements.extend(self.add_point_marker_arr(A1, point_radius)) # A1_p
        arrangement_elements.extend(self.add_point_marker_arr(B0, point_radius)) # B0_p
        arrangement_elements.extend(self.add_point_marker_arr(B1, point_radius)) # B1_p

        
        if case == Case.CASE_1A or case == Case.CASE_1B:
            arrangement_elements.extend(self.case_1_arrangement())
        
        elif case == Case.CASE_2A:
            arrangement_elements.extend(
                self.case_2_arrangement(A0, A1, B0, B1, zone, point_radius)
            )
        
        elif case == Case.CASE_2B:
            arrangement_elements.extend(
                self.case_2_arrangement(A1, A0, B1, B0, zone, point_radius)
            )
        
        elif case == Case.CASE_3A:
            arrangement_elements.extend(
                self.case_3_arrangement(first_robot, second_robot, zone, point_radius)
            )

        elif case == Case.CASE_3B:
            arrangement_elements.extend(
                self.case_3_arrangement(second_robot, first_robot, zone, point_radius)
            )
   
    
        Aos2.insert(self.arr, arrangement_elements)

        for face in self.arr.faces():
            face.set_data(0)
    
    


    def case_1_arrangement(self) -> list[Any]:
        """Create the arrangement primitives for the uncoupled corridor case."""
        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]
        arrangement_elements = []
        arrangement_elements.extend(self.corridor_arrangement( first_robot.start, first_robot.end))
        arrangement_elements.extend(self.corridor_arrangement (second_robot.start, second_robot.end))
        return arrangement_elements



    
    def case_2_arrangement(
        self,
        A0: Point_2,
        A1: Point_2,
        B0: Point_2,
        B1: Point_2,
        zone: Zone,
        point_radius: FT | float,
    ) -> list[Any]:
        """Create arrangement primitives for Case 2 in the selected orientation."""
        if self.CW:
            self.x_axis = Vector_2(B1, B0)
        else:
            self.x_axis = Vector_2(B0, B1)

        
        arrangement_elements = []


        arrangement_elements.extend(self.corridor_arrangement(B0, B1))

        ut_A0_B0 = None
        uppermost_point_B0 = None

        if zone in (Zone.ZONE1, Zone.ZONE2):
            ut_A0_B0  = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis)
            arrangement_elements.extend(self.add_point_marker_arr(ut_A0_B0, point_radius))
            arrangement_elements.extend(self.segment_extension(A0, ut_A0_B0, up=True))

            uppermost_point_B0 = disc_gu.normal_extreme_point(B0, self.s, self.x_axis, up=True)
            arrangement_elements.extend(self.add_point_marker_arr(uppermost_point_B0, point_radius))

        if zone == Zone.ZONE1 and ut_A0_B0 is not None and uppermost_point_B0 is not None:
            ut_A1_B0, lt_A1_B0 = disc_gu.all_tangent_points(A1, B0, self.s, ordered=True, x_axis=self.x_axis) # 1
            # If upper is on the arc
            if ut_A1_B0 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, ut_A1_B0):
                arrangement_elements.extend(self.add_segment_arr(A1, ut_A1_B0))
                arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B0, point_radius))
            # If lower is on the arc.
            elif lt_A1_B0 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, lt_A1_B0):
                arrangement_elements.extend(self.add_segment_arr(A1, lt_A1_B0))
                arrangement_elements.extend(self.add_point_marker_arr(lt_A1_B0, point_radius))
            
        
             # Zone 2
        ut_A1_B1 = None
        if zone in (Zone.ZONE2, Zone.ZONE3):
            ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis) # 2, 3
            arrangement_elements.extend(self.add_segment_arr(A1, ut_A1_B1))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B1, point_radius))
       

        if zone == Zone.ZONE2 and ut_A1_B1 is not None and ut_A0_B0 is not None and uppermost_point_B0 is not None:
            inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A1, ut_A1_B1), B0, self.s) # 2

            if inter1 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, inter1):
                arrangement_elements.extend(self.add_point_marker_arr(inter1, point_radius))
            elif inter2 is not None and disc_gu.on_arc_test_by_segments(B0, self.s, ut_A0_B0, uppermost_point_B0, inter2):
                arrangement_elements.extend(self.add_point_marker_arr(inter2, point_radius))
        
        # Zone 3
        if zone == Zone.ZONE3 and ut_A0_B0 is not None and ut_A1_B1 is not None:
            inter1 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B0), Segment_2(A1,ut_A1_B1))
            if inter1 is not None:
                arrangement_elements.extend(self.add_point_marker_arr(inter1, point_radius))
        


        # Zone 4
        if zone == Zone.ZONE4:
            ut_A0_B0 = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis)
            if ut_A0_B0 is None:
                return arrangement_elements

            if not disc_gu.in_circle(A0, self.s, B1):
                A_int = A0
            
            else:
                if disc_gu.in_circle(B1, 2 * self.s, B0) and disc_gu.in_circle(ut_A0_B0, self.s, B1):
                    A_int, _ = disc_gu.intersect_s_circles(B0, B1, self.x_axis, self.s)
                else:
                    inter1, inter2 = disc_gu.intersect_segment_circle(Segment_2(A0, ut_A0_B0), B1, self.s)
                    A_int = inter1 if inter1 is not None else inter2

            arrangement_elements.extend(self.add_point_marker_arr(A_int, point_radius))


            ut_A_int_B0 = disc_gu.upper_tangent(A_int, B0, self.s, self.x_axis) if A_int is not None else None # 4
            ut_A_int_B1 = disc_gu.upper_tangent(A_int, B1, self.s, self.x_axis) if A_int is not None else None # 4
            arrangement_elements.extend(self.segment_extension(A_int, ut_A_int_B0, up=False)) # Here. What if it is on circle.
            arrangement_elements.extend(self.segment_extension(A_int, ut_A_int_B1, up=False))

        return arrangement_elements
        
    

    def case_3_arrangement(
        self,
        first_robot: RobotDisc,
        second_robot: RobotDisc,
        zone: Zone,
        point_radius: FT | float,
    ) -> list[Any]:
        """Create arrangement primitives for Case 3 in the selected orientation."""
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        if self.CW:
            self.x_axis = Vector_2(B1, B0)
        else:
            self.x_axis = Vector_2(B0, B1)

        
        arrangement_elements = []

        arrangement_elements.extend(self.corridor_arrangement(B0, B1))

        
        ut_A1_B0 = disc_gu.upper_tangent(A1, B0, self.s, self.x_axis) # 1, 3, 4
        ut_A1_B1 = disc_gu.upper_tangent(A1, B1, self.s, self.x_axis) # 1, 3, 4
        
        ut_A0_B0 = disc_gu.upper_tangent(A0, B0, self.s, self.x_axis) # 2, 3, 4
        ut_A0_B1 = disc_gu.upper_tangent(A0, B1, self.s, self.x_axis) # 2, 3, 4

        arrangement_elements.extend(self.segment_extension(A0, ut_A0_B0, up=False))
        arrangement_elements.extend(self.segment_extension(A0, ut_A0_B1, up=False))



        if zone == Zone.ZONE1:
            arrangement_elements.extend(self.segment_extension(A1, ut_A1_B0, up = False))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B0, point_radius))
            arrangement_elements.extend(self.segment_extension(A1, ut_A1_B1, up= False))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B1, point_radius))

        if zone == Zone.ZONE2:
            arrangement_elements.extend(self.segment_extension(A0,  ut_A0_B0))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A0_B0, point_radius))
            arrangement_elements.extend(self.segment_extension(A0, ut_A0_B1))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A0_B1, point_radius))

        interA0p1 = None
        interA0p0 = None
        if ut_A0_B1 is not None and ut_A1_B0 is not None:
            interA0p1 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B1), Segment_2(A1, ut_A1_B0)) # 3
        if ut_A0_B0 is not None and ut_A1_B1 is not None:
            interA0p0 = disc_gu.intersect_segments(Segment_2(A0, ut_A0_B0), Segment_2(A1, ut_A1_B1)) # 4


        if zone == Zone.ZONE3:
            arrangement_elements.extend(self.segment_extension(A0, ut_A0_B1))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A0_B1, point_radius))
            arrangement_elements.extend(self.add_point_marker_arr(interA0p1, point_radius))
            arrangement_elements.extend(self.add_segment_arr(A1, ut_A1_B0))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B0, point_radius))
        
        if zone == Zone.ZONE4:
            arrangement_elements.extend(self.segment_extension(A0, ut_A0_B0))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A0_B0, point_radius))
            arrangement_elements.extend(self.add_point_marker_arr(interA0p0, point_radius))
            arrangement_elements.extend(self.add_segment_arr(A1, ut_A1_B1))
            arrangement_elements.extend(self.add_point_marker_arr(ut_A1_B1, point_radius))
        

        return arrangement_elements

        
        


            



    def add_segment_arr(
        self, source: Point_2 | None, target: Point_2 | None
    ) -> list[Any]:
        """Return a segment primitive when both endpoints are valid and distinct."""
        if source is None or target is None:
            return []
        if source == target:
            return []
        return [Curve_2(Segment_2(source, target))]


    def add_point_marker_arr(
        self, point: Point_2 | None, point_radius: FT | float
    ) -> list[Any]:
        """Return a small circular marker around a point for debugging."""
        if point is None:
            return []
        return [Curve_2(Circle_2(point, point_radius))]



    def corridor_arrangement(
        self, C0: Point_2 | None, C1: Point_2 | None
    ) -> list[Any]:
        """Return the arrangement primitives that bound an s-corridor."""
        s2 = self.s * self.s
        
        arrangement_elements = []  
        arrangement_elements.extend(self.add_point_marker_arr(C0, s2))
        arrangement_elements.extend(self.add_point_marker_arr(C1, s2))

        if C0 is None or C1 is None or C0 == C1:
            return arrangement_elements

        one, two = disc_gu.s_corridor_side_segments(C0, C1, self.s)

        if one is not None:
            arrangement_elements.append(Curve_2(one))
        if two is not None:
            arrangement_elements.append(Curve_2(two))

        return arrangement_elements


    def segment_extension(
        self, source: Point_2 | None, target: Point_2 | None, up: bool = True
    ) -> list[Any]:
        """Extend a segment along its direction for arrangement visualization."""
        if source is None or target is None:
            return []
        if source == target:
            return []

        # Direction of original segment (A0 to T)
        V = Vector_2(source, target)
        if V.squared_length() == FT(0):
            return []

        # Opposite direction
        opposite_V = Vector_2(-V.x(), -V.y())
                
        # New end point: start from T, extend in opposite direction
        if up:
            new_end = source + 2 * self.s.to_double() * V
            return self.add_segment_arr(source, new_end)
        else:       
            new_end = target + 2 * self.s.to_double() * opposite_V
            return self.add_segment_arr(target, new_end)




