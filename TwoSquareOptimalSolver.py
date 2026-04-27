"""Optimal solver for two axis-aligned square robots without obstacles."""

from typing import Any

from discopygal.solvers_infra.Solver import Solver
from discopygal.solvers_infra import PathCollection, PathPoint, Path, RobotPolygon
from geometry_utils import Line_2, point_on_segment

from discopygal.bindings import Point_2, Segment_2, Arrangement_2, Circle_2, Aos2, Curve_2, Vector_2, Ker, Polygon_2, Result, FT
import square_geometry_utils as gu
from enum import Enum
import math


class Zone(Enum):
    """Geometric zone used by the square case analysis."""

    UNDEFINED = -1
    ZONE1 = 1
    ZONE2 = 2
    ZONE3 = 3
    ZONE4 = 4
    TWISTED = 5


class Case(Enum):
    """Top-level cases from the square-square motion classification."""

    EASY_A = 1
    EASY_B = 2
    MULTI_A = 3
    MULTI_B = 4
    NESTED_A = 5
    NESTED_B = 6
    

class TwoSquareOptimalSolver(Solver):
    """Compute a shortest decoupled motion for two square robots."""

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.arr: Arrangement_2 | None = None
        self.r: FT | None = None
        self.x_axis: Vector_2 | None = None
        self.n_up: Vector_2 | None = None
        self.CW: bool = False


    def _solve(self) -> PathCollection:
        """Evaluate both orientations and keep the shorter synchronized motion."""
        self._is_ligall_instance()
        first_robot, second_robot = self.scene.robots
        
        
        self.r = self._get_robot_radius(first_robot) + self._get_robot_radius(second_robot)
        # The construction is orientation-sensitive, so both branches are evaluated.
        self.CW = False
        case_CCW, zone_CCW, path_CCW = self.case_classifier()
        path_length_CCW = path_CCW.get_paths_length_sum()
        

        self.CW = True
        case_CW, zone_CW, path_CW = self.case_classifier()
        path_length_CW = path_CW.get_paths_length_sum()

        if path_length_CCW <= path_length_CW:
            self.CW = False
            case, zone, path = case_CCW, zone_CCW, path_CCW
            self.log(f"Direction CCW")
        else:
            self.CW = True
            case, zone, path = case_CW, zone_CW, path_CW
            self.log(f"Direction CCW")
        
        self.log(f"Case: {case_CW}\nZone: {zone_CW}")

        try:
            self.create_arrangement(case, zone)
        except Exception as exc:
            self.arr = None
            print(f"Arrangement skipped: {exc}")

        return path
    
    def _is_ligall_instance(self) -> None:
        """Validate the assumptions required by the square solver."""
        robots = self.scene.robots
        
        if len(robots) != 2:
            raise ValueError("TwoDiscSolver only supports scenes with exactly 2 robots.")
        
        if self.scene.obstacles:
            raise NotImplementedError(
            "Doesn't support scene with obstacles."
            )
        
        if not isinstance(robots[0], RobotPolygon) or not isinstance(robots[1], RobotPolygon):
            raise ValueError("Robots should be of square shape.")


        if not gu.is_axis_alignes_square(robots[0].poly) or not gu.is_axis_alignes_square(robots[1].poly):
            raise ValueError("Robots should be axis aligned square.")
        

        r1 = self._get_robot_radius(robots[0])
        r2 = self._get_robot_radius(robots[1])
        if r1 <= 0 or r2 <= 0:
            raise ValueError("Robot radii must be positive.")
        
        self.r = r1 + r2

        A0 = robots[0].start
        A1 = robots[0].end
        B0 = robots[1].start
        B1 = robots[1].end

        if gu.in_square(B0, A0, self.r):
            raise ValueError("Wrong instance. Robots start positions must not intersect.")
        elif gu.in_square(A1, B1, self.r):
            raise ValueError("Wrong instance. Robots end positions must not intersect.")



    def case_classifier(self) -> tuple[Case, Zone, PathCollection]:
        """Classify the scene and return the corresponding motion construction."""
        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end


        # A0 in s-corr(B0,B1)
        A0_corr = gu.in_square_corr(A0, self.r, B0, B1)
        A1_corr = gu.in_square_corr(A1, self.r, B0, B1)
        B0_corr = gu.in_square_corr(B0, self.r, A0, A1)
        B1_corr = gu.in_square_corr(B1, self.r, A0, A1)

        
        # Case 1a 
        if not A0_corr and not B1_corr:
            path  = self.general_motion(first_robot, second_robot, A0)
            return Case.EASY_A, Zone.UNDEFINED, path
        
        # case 1b
        elif not B0_corr and not A1_corr:
            path  = self.general_motion(second_robot, first_robot, B0)
            return Case.EASY_B, Zone.UNDEFINED, path
        
        # case  2a
        elif A0_corr and B0_corr:
            zone, A_int = self.multi(A0, A1, B0, B1)
            if A_int is None:
                path = PathCollection()
            else:
                path  = self.general_motion(first_robot, second_robot, A_int)
            return Case.MULTI_A, zone, path
        
        #casa 2b
        elif A1_corr and B1_corr:
            zone, A_int = self.multi(A1, A0, B1, B0)
            if A_int is None:
                path = PathCollection()
            else:
                self.CW = not self.CW
                path = self.general_motion(first_robot, second_robot, A_int)
                self.CW = not self.CW
            return Case.MULTI_B, zone, path
        
        # case 3a
        elif A0_corr and A1_corr and not B0_corr and not B1_corr:
            zone, A_int = self.nested(first_robot, second_robot)
            if zone == Zone.TWISTED or A_int is None:
                path = PathCollection()
            else:
                
                path = self.general_motion(first_robot, second_robot, A_int)
                
            
            return Case.NESTED_A, zone, path

        # case 3b
        elif not A0_corr and not A1_corr and B0_corr and B1_corr:
            zone, A_int = self.nested(second_robot, first_robot)
            if zone == Zone.TWISTED or A_int is None:
                path = PathCollection()
            else:
                path = self.general_motion(second_robot,first_robot, A_int)
            
            return Case.NESTED_B, zone, path
        
        else:
            raise ValueError("Case was not defined.")
            
        



    def nested(
        self, first_robot: RobotPolygon, second_robot: RobotPolygon
    ) -> tuple[Zone, Point_2 | None]:
        """Classify the nested-square configuration and recover its pivot point."""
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


        # first- point, second and third for ray definition
        if twisted_test(p01, A0, p00) or twisted_test(p11, A1, p10):
            print("Twisted case")
            return Zone.TWISTED, None
        
        A1_t00 = right_side_test(A1, A0, p00)
        A1_t01 = right_side_test(A1, A0, p01)

        if A1_t00 and not A1_t01:
            return Zone.ZONE1, A1

        elif not A1_t00 and A1_t01:
            return Zone.ZONE2, A0
        
        elif A1_t00 and A1_t01:
            inter = gu.intersect_segments_exact(Segment_2(A0, p01), Segment_2(A1, p10))
            
            if inter is None:
                raise ValueError("Something went wrong. Nested case, zone 3, lines do not intersect.")
    
            return Zone.ZONE3, inter
        
        elif not A1_t00 and not A1_t01:
            inter = gu.intersect_segments_exact(Segment_2(A0, p00), Segment_2(A1, p11))
            
            if inter is None:
                raise ValueError("Something went wrong. Nested case, zone 4, lines do not intersect.")
            
            return Zone.ZONE4, inter
        
        return Zone.UNDEFINED, None
    


    def multi(
        self, A0: Point_2, A1: Point_2, B0: Point_2, B1: Point_2
    ) -> tuple[Zone, Point_2 | None]:
        """Classify the multi-intersection configuration and recover its pivot point."""
        self.x_axis = Vector_2(B0, B1)
        if self.CW:
            self.n_up = self.x_axis.perpendicular(Result.NEGATIVE)
        else:
            self.n_up = self.x_axis.perpendicular(Result.POSITIVE)
       

        p00_up = gu.upper_tangent_square(A0, B0, self.r, self.n_up)
        p11_up = gu.upper_tangent_square(A1, B1, self.r, self.n_up)
        
        top_vertex = gu.top_vertex(B0, self.r, self.n_up)


        # Zone 2
        inter = gu.intersect_segments_exact(Segment_2(p00_up, top_vertex), Segment_2(A1, p11_up))
        if inter is not None:
            return Zone.ZONE2, inter

        # Zone 3
        inter = gu.intersect_segments_exact(Segment_2(A0, p00_up), Segment_2(A1, p11_up))
        if inter is not None:
            return Zone.ZONE3, inter
        
        # Zone 1
        if gu.intersect_segment_ray_exact(Segment_2(A1, p11_up), A0, p00_up):
            return Zone.ZONE1, A1
        
    
        inter = gu.upper_intersect_square_point(B0, B1, self.r, self.n_up)
        inter_on_segment = inter is not None and point_on_segment(Segment_2(p00_up, top_vertex), inter)
        if inter_on_segment:
            return Zone.ZONE4, inter


        A0_in_B1 = gu.in_square(A0, B1, self.r)
        if not inter_on_segment and not A0_in_B1:
            return Zone.ZONE4, A0
        
        if not inter_on_segment and A0_in_B1:
            inter = gu.intersect_square_segment_exact(B1, self.r, Segment_2(A0, p00_up))
            if inter is None:
                raise ValueError("Zone 4 without intersection of sq(B0) and sq(B1) but A0-p00 and sq(B1) do not intersect.")
            return Zone.ZONE4, inter
        

        raise ValueError("Zone undefined in multi case.")
    




    def general_motion(
        self, first_robot: RobotPolygon, second_robot: RobotPolygon, A_int: Point_2
    ) -> PathCollection:
        """Build the synchronized three-stage motion once the pivot point is known."""
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        # The motion always alternates A, then B, then A again.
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

        return PathCollection({
            first_robot: Path(path_A),
            second_robot: Path(path_B),
        })





    
    def step(
        self, robot_start: Point_2, robot_target: Point_2, another_robot: Point_2
    ) -> list[PathPoint]:
        """Build a single square-robot move that avoids the blocking square."""
        # If point are in square return [] \\TODO: May be change to None        
        if gu.in_square(robot_start, another_robot, self.r) or gu.in_square(robot_target, another_robot, self.r):
            raise ValueError("Start or target is in the circle needed to avoid. No path possible.")
        

        # If source and target are the same, then just return source
        if robot_start == robot_target:
            return [PathPoint(robot_start)]


        # If we can go stright line
        if not gu.in_square_corr(another_robot, self.r, robot_start, robot_target):
            return [PathPoint(robot_start), PathPoint(robot_target)]


        # The helper returns the ordered square vertices that skirt the obstacle.
        points = gu.vertices_on_way(another_robot, self.r, robot_start, robot_target, self.CW)

        path_points = []
        for p in points:
            path_points.append(PathPoint(p))

        return path_points



    def create_arrangement(self, case: Case, zone: Zone) -> None:
        """Build a CGAL arrangement that visualizes the selected construction."""
        if zone == Zone.TWISTED:
            self.arr = None
            return

        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]

        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        self.arr = Arrangement_2()
        point_radius = (self.r * self.r) / 10000

        arrangement_elements = []
        arrangement_elements.extend(self.add_point_marker_arr(A0, point_radius))
        arrangement_elements.extend(self.add_point_marker_arr(A1, point_radius))
        arrangement_elements.extend(self.add_point_marker_arr(B0, point_radius))
        arrangement_elements.extend(self.add_point_marker_arr(B1, point_radius))

        if case in (Case.EASY_A, Case.EASY_B):
            arrangement_elements.extend(self.case_1_arrangement())
        elif case == Case.MULTI_A:
            arrangement_elements.extend(
                self.multi_arrangement(A0, A1, B0, B1, zone, point_radius)
            )
        elif case == Case.MULTI_B:
            arrangement_elements.extend(
                self.multi_arrangement(A1, A0, B1, B0, zone, point_radius)
            )
        elif case == Case.NESTED_A and zone != Zone.TWISTED:
            arrangement_elements.extend(
                self.nested_arrangement(first_robot, second_robot, zone, point_radius)
            )
        elif case == Case.NESTED_B and zone != Zone.TWISTED:
            arrangement_elements.extend(
                self.nested_arrangement(second_robot, first_robot, zone, point_radius)
            )

        Aos2.insert(self.arr, arrangement_elements)

        for face in self.arr.faces():
            face.set_data(0)


    def case_1_arrangement(self) -> list[Any]:
        """Create arrangement primitives for the uncoupled corridor case."""
        first_robot, second_robot = self.scene.robots[0], self.scene.robots[1]
        arrangement_elements = []
        arrangement_elements.extend(
            self.corridor_arrangement(first_robot.start, first_robot.end)
        )
        arrangement_elements.extend(
            self.corridor_arrangement(second_robot.start, second_robot.end)
        )
        return arrangement_elements


    def multi_arrangement(
        self,
        A0: Point_2,
        A1: Point_2,
        B0: Point_2,
        B1: Point_2,
        zone: Zone,
        point_radius: FT | float,
    ) -> list[Any]:
        """Create arrangement primitives for a multi-intersection case."""
        self._set_case_frame(B0, B1)

        arrangement_elements = []
        arrangement_elements.extend(self.corridor_arrangement(B0, B1))

        p00_up = gu.upper_tangent_square(A0, B0, self.r, self.n_up)
        # arrangement_elements.extend(self.add_segment_arr(A0, p00_up))
        p11_up = gu.upper_tangent_square(A1, B1, self.r, self.n_up)
        top_vertex = gu.top_vertex(B0, self.r, self.n_up)

        if zone in (Zone.ZONE1, Zone.ZONE2) and p00_up is not None:
            arrangement_elements.extend(self.add_point_marker_arr(p00_up, point_radius))
            arrangement_elements.extend(self.segment_extension(A0, p00_up, up=True))
            arrangement_elements.extend(self.add_point_marker_arr(top_vertex, point_radius))

        if p11_up is not None:
            arrangement_elements.extend(self.add_segment_arr(A1, p11_up))
            arrangement_elements.extend(self.add_point_marker_arr(p11_up, point_radius))

        if (
            zone == Zone.ZONE1
            and p00_up is not None
            and p11_up is not None
        ):
            inter = self.ray_segment_intersection(A0, p00_up, A1, p11_up)
            arrangement_elements.extend(self.add_point_marker_arr(inter, point_radius))

        if (
            zone == Zone.ZONE2
            and p00_up is not None
            and p11_up is not None
            and top_vertex is not None
        ):
            inter = gu.intersect_segments_exact(Segment_2(p00_up, top_vertex), Segment_2(A1, p11_up))
            arrangement_elements.extend(self.add_point_marker_arr(inter, point_radius))

        if zone == Zone.ZONE3 and p00_up is not None and p11_up is not None:
            arrangement_elements.extend(self.add_segment_arr(A0, p00_up))
            inter = gu.intersect_segments_exact(Segment_2(A0, p00_up), Segment_2(A1, p11_up))
            arrangement_elements.extend(self.add_point_marker_arr(inter, point_radius))

        if zone == Zone.ZONE4:
            if p00_up is None:
                return arrangement_elements

            A_int = self.multi_zone4_intersection(A0, B0, B1, p00_up)
            arrangement_elements.extend(self.add_point_marker_arr(A_int, point_radius))

            p_Aint_B0 = gu.upper_tangent_square(A_int, B0, self.r, self.n_up) if A_int is not None else None
            p_Aint_B1 = gu.upper_tangent_square(A_int, B1, self.r, self.n_up) if A_int is not None else None
            arrangement_elements.extend(self.segment_extension(A_int, p_Aint_B0, up=False))
            arrangement_elements.extend(self.segment_extension(A_int, p_Aint_B1, up=False))

        return arrangement_elements


    def nested_arrangement(
        self,
        first_robot: RobotPolygon,
        second_robot: RobotPolygon,
        zone: Zone,
        point_radius: FT | float,
    ) -> list[Any]:
        """Create arrangement primitives for a nested case."""
        A0 = first_robot.start
        A1 = first_robot.end
        B0 = second_robot.start
        B1 = second_robot.end

        self._set_case_frame(B0, B1)

        arrangement_elements = []
        arrangement_elements.extend(self.corridor_arrangement(B0, B1))

        p10 = gu.upper_tangent_square(A1, B0, self.r, self.n_up)
        p11 = gu.upper_tangent_square(A1, B1, self.r, self.n_up)
        p00 = gu.upper_tangent_square(A0, B0, self.r, self.n_up)
        p01 = gu.upper_tangent_square(A0, B1, self.r, self.n_up)

        arrangement_elements.extend(self.segment_extension(A0, p00, up=False))
        arrangement_elements.extend(self.segment_extension(A0, p01, up=False))

        if zone == Zone.ZONE1:
            arrangement_elements.extend(self.segment_extension(A1, p10, up=False))
            arrangement_elements.extend(self.add_point_marker_arr(p10, point_radius))
            arrangement_elements.extend(self.segment_extension(A1, p11, up=False))
            arrangement_elements.extend(self.add_point_marker_arr(p11, point_radius))

        if zone == Zone.ZONE2:
            arrangement_elements.extend(self.segment_extension(A0, p00))
            arrangement_elements.extend(self.add_point_marker_arr(p00, point_radius))
            arrangement_elements.extend(self.segment_extension(A0, p01))
            arrangement_elements.extend(self.add_point_marker_arr(p01, point_radius))

        inter_A0_p01 = None
        inter_A0_p00 = None
        if p01 is not None and p10 is not None:
            inter_A0_p01 = gu.intersect_segments_exact(Segment_2(A0, p01), Segment_2(A1, p10))
        if p00 is not None and p11 is not None:
            inter_A0_p00 = gu.intersect_segments_exact(Segment_2(A0, p00), Segment_2(A1, p11))

        if zone == Zone.ZONE3:
            arrangement_elements.extend(self.segment_extension(A0, p01))
            arrangement_elements.extend(self.add_point_marker_arr(p01, point_radius))
            arrangement_elements.extend(self.add_point_marker_arr(inter_A0_p01, point_radius))
            arrangement_elements.extend(self.add_segment_arr(A1, p10))
            arrangement_elements.extend(self.add_point_marker_arr(p10, point_radius))

        if zone == Zone.ZONE4:
            arrangement_elements.extend(self.segment_extension(A0, p00))
            arrangement_elements.extend(self.add_point_marker_arr(p00, point_radius))
            arrangement_elements.extend(self.add_point_marker_arr(inter_A0_p00, point_radius))
            arrangement_elements.extend(self.add_segment_arr(A1, p11))
            arrangement_elements.extend(self.add_point_marker_arr(p11, point_radius))

        return arrangement_elements


    def arrangement(
        self, first_robot: RobotPolygon, second_robot: RobotPolygon
    ) -> None:
        """Build the basic corridor-only arrangement for both robots."""
        self.arr = Arrangement_2()
        arrangement_elements = []
        arrangement_elements.extend(
            self.corridor_arrangement(first_robot.start, first_robot.end)
        )
        arrangement_elements.extend(
            self.corridor_arrangement(second_robot.start, second_robot.end)
        )

        Aos2.insert(self.arr, arrangement_elements)

        for face in self.arr.faces():
            face.set_data(0)


    def add_segment_arr(
        self, source: Point_2 | None, target: Point_2 | None
    ) -> list[Any]:
        """Return a segment primitive when both endpoints are valid and distinct."""
        if source is None or target is None or source == target:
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
        self, start: Point_2 | None, end: Point_2 | None
    ) -> list[Any]:
        """Return the arrangement primitives that bound the square corridor."""
        arrangement_elements = []

        if start is None or end is None:
            return arrangement_elements

        start_square = gu.create_square(start, self.r)
        for edge in start_square.edges():
            arrangement_elements.append(Curve_2(edge))

        end_square = gu.create_square(end, self.r)
        for edge in end_square.edges():
            arrangement_elements.append(Curve_2(edge))

        if start == end:
            return arrangement_elements

        x_inc = start.x() <= end.x()
        y_inc = start.y() <= end.y()

        if x_inc == y_inc:
            arrangement_elements.append(
                Curve_2(
                    Segment_2(
                        Point_2(start.x() - self.r, start.y() + self.r),
                        Point_2(end.x() - self.r, end.y() + self.r),
                    )
                )
            )
            arrangement_elements.append(
                Curve_2(
                    Segment_2(
                        Point_2(start.x() + self.r, start.y() - self.r),
                        Point_2(end.x() + self.r, end.y() - self.r),
                    )
                )
            )
        else:
            arrangement_elements.append(
                Curve_2(
                    Segment_2(
                        Point_2(start.x() + self.r, start.y() + self.r),
                        Point_2(end.x() + self.r, end.y() + self.r),
                    )
                )
            )
            arrangement_elements.append(
                Curve_2(
                    Segment_2(
                        Point_2(start.x() - self.r, start.y() - self.r),
                        Point_2(end.x() - self.r, end.y() - self.r),
                    )
                )
            )

        return arrangement_elements


    def get_corridor_arr(self, robot: RobotPolygon) -> list[Any]:
        """Return the arrangement primitives for a robot's start/end corridor."""
        return self.corridor_arrangement(robot.start, robot.end)


    def segment_extension(
        self, source: Point_2 | None, target: Point_2 | None, up: bool = True
    ) -> list[Any]:
        """Extend a tangent segment for arrangement visualization."""
        if source is None or target is None or source == target:
            return []

        direction = Vector_2(source, target)
        if direction.squared_length() == FT(0):
            return []

        opposite_direction = Vector_2(-direction.x(), -direction.y())

        if up:
            new_end = source + 2 * self.r.to_double() * direction
            return self.add_segment_arr(source, new_end)

        new_end = target + 2 * self.r.to_double() * opposite_direction
        return self.add_segment_arr(target, new_end)


    def _set_case_frame(self, B0: Point_2, B1: Point_2) -> None:
        """Set the local axis and upward normal for the active orientation."""
        self.x_axis = Vector_2(B0, B1)
        if self.CW:
            self.n_up = self.x_axis.perpendicular(Result.NEGATIVE)
        else:
            self.n_up = self.x_axis.perpendicular(Result.POSITIVE)


    def ray_segment_intersection(
        self,
        ray_start: Point_2 | None,
        ray_dir: Point_2 | None,
        seg_start: Point_2 | None,
        seg_end: Point_2 | None,
    ) -> Point_2 | None:
        """Return the intersection of a ray and segment when it exists."""
        if ray_start is None or ray_dir is None or seg_start is None or seg_end is None:
            return None
        if ray_start == ray_dir or seg_start == seg_end:
            return None

        inter = gu.intersect_lines_exact(Line_2(ray_start, ray_dir), Line_2(seg_start, seg_end))
        if inter is None:
            return None
        if not point_on_segment(Segment_2(seg_start, seg_end), inter):
            return None
        if Ker.scalar_product(Vector_2(ray_start, ray_dir), Vector_2(ray_start, inter)) < FT(0):
            return None
        return inter


    def multi_zone4_intersection(
        self, A0: Point_2, B0: Point_2, B1: Point_2, p00_up: Point_2
    ) -> Point_2:
        """Recover the pivot point used by the Zone 4 multi-case arrangement."""
        inter = gu.upper_intersect_square_point(B0, B1, self.r, self.n_up)
        inter_on_segment = inter is not None and point_on_segment(Segment_2(p00_up, gu.top_vertex(B0, self.r, self.n_up)), inter)
        if inter_on_segment:
            return inter

        if not gu.in_square(A0, B1, self.r):
            return A0

        inter = gu.intersect_square_segment_exact(B1, self.r, Segment_2(A0, p00_up))
        if inter is None:
            raise ValueError(
                "Zone 4 arrangement could not reconstruct the square intersection point."
            )
        return inter
    



    

    def _get_robot_radius(self, robot: RobotPolygon) -> FT:
        """Return half the side length of an axis-aligned square robot."""
        first_edge = next(iter(robot.poly.edges()))
        length = first_edge.squared_length().to_double()
        #print(length)
        return FT(math.sqrt(length) / 2)


 

    def get_arrangement(self)-> Arrangement_2 | None:
        """
        | Return an arrangement (if applicable).
        | Can be overridded by solvers.
        | When dispalying the arrangement faces with data >= 0 will be colored green and faces with data < 0 will be colored red.

        :return: arrengement
        :rtype: :class:`~discopygal.bindings.Arrangement_2`
        """
        return self.arr