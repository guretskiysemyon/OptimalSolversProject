"""Path helpers that support circular-arc motion segments."""

from __future__ import annotations

from typing import Any

import math

import numpy as np
import pandas as pd

import disc_geometry_utils as disc_gu
from discopygal.bindings import (
    Arr_traits,
    CGALPY,
    FT,
    Point_2,
    TPoint,
    USING_CONIC_TRAITS,
    X_monotone_curve_2,
)
from discopygal.geometry_utils import conversions
from discopygal.solvers_infra import Metric_Euclidean, Path, PathCollection, PathPoint


class PathCollectionWithArc(PathCollection):
    """A synchronized collection of robot paths that may contain arc segments."""

    def __init__(
        self,
        paths: dict[Any, Path] | None = None,
        metric: Any = Metric_Euclidean,
        add_padding_to_paths: bool = True,
    ) -> None:
        self.paths: dict[Any, Path] = paths or {}
        self.metric = metric
        self.time_lengths: pd.DataFrame | None = None
        if self.paths and add_padding_to_paths:
            self.add_padding_to_paths()
            self.update_time_lengths()

    def is_empty(self) -> bool:
        """Return ``True`` when no robot paths are stored."""

        return self.paths == {}

    def add_robot_path(self, robot: Any, path: Path) -> None:
        """Insert or replace a robot path and refresh synchronized timing data."""

        self.paths[robot] = path
        self.add_padding_to_paths()
        self.update_time_lengths()

    def update_time_lengths(self) -> None:
        """Cache the travel time of every synchronized segment for all robots."""

        path_points = np.array([path.get_points() for path in self.paths.values()])
        path_points = pd.DataFrame(data=path_points.T)
        self.time_lengths = pd.DataFrame(columns=range(path_points.shape[1]))
        for i in range(path_points.shape[0] - 1):
            for j in range(path_points.shape[1]):
                path = self.paths[list(self.paths.keys())[j]]
                speed = path.points[i].data.get("speed", 1)
                self.time_lengths.loc[i, j] = path.segment_length(i) / speed

        # Each synchronized segment completes when the slowest robot finishes it.
        self.time_lengths["total_time"] = self.time_lengths.max(axis=1)

    def points_of_time(self, time: float) -> list[Point_2]:
        """Sample every robot position at a synchronized time value."""
        time_of_segment = self.time_lengths["total_time"]
        segment_index = 0
        for segment_index, segment_time in enumerate(time_of_segment):
            if time < segment_time:
                break
            time -= segment_time

        points: list[Point_2] = []
        for robot_index, path in enumerate(self.paths.values()):
            if time >= self.time_lengths[robot_index][segment_index]:
                frac = 1.0
            else:
                frac = time / self.time_lengths[robot_index][segment_index]
            points.append(path.fraction_point_in_segment(segment_index, frac))

        return points


class PathWithArcs(Path):
    """A single-robot path whose segments can be straight lines or circular arcs."""

    def __init__(self, points: list[PathPoint], metric: Any = Metric_Euclidean) -> None:
        # The current implementation assumes Euclidean distance for straight segments.
        self.points = points
        self.metric = metric

    def segment_length(self, segment_index: int) -> float:
        """Return the geometric length of a segment."""

        arc_data = self._extract_arc_data(
            self.points[segment_index], self.points[segment_index + 1]
        )
        if arc_data is None:
            length = self.metric.dist(
                self.points[segment_index].location,
                self.points[segment_index + 1].location,
            )
            return length.to_double() if hasattr(length, "to_double") else float(length)

        return float(
            disc_gu.arc_length(
                arc_data["center"],
                arc_data["radius"],
                self.points[segment_index].location,
                self.points[segment_index + 1].location,
                arc_data["clockwise"],
            )
        )

    def fraction_point_in_segment(self, segment_index: int, frac: FT | float) -> Point_2:
        """Interpolate a point along a segment at the requested fraction."""

        frac_value = frac.to_double() if hasattr(frac, "to_double") else float(frac)

        if segment_index == len(self.points) - 1:
            return self.points[-1].location

        start_point = self.points[segment_index].location
        end_point = self.points[segment_index + 1].location
        arc_data = self._extract_arc_data(
            self.points[segment_index], self.points[segment_index + 1]
        )

        # Straight segments use linear interpolation between the endpoints.
        if arc_data is None:
            start = np.array([start_point.x(), start_point.y()])
            end = np.array([end_point.x(), end_point.y()])
            return Point_2(*(start + (end - start) * frac_value))

        start_angle = disc_gu.angle_of(arc_data["center"], start_point)
        end_angle = disc_gu.angle_of(arc_data["center"], end_point)
        if arc_data["clockwise"]:
            sweep_angle = disc_gu.normalize_ccw(end_angle, start_angle)
            new_angle = end_angle + (1 - frac_value) * sweep_angle
        else:
            sweep_angle = disc_gu.normalize_ccw(start_angle, end_angle)
            new_angle = start_angle + frac_value * sweep_angle

        return Point_2(
            arc_data["center"].x() + FT(arc_data["radius"] * math.cos(new_angle)),
            arc_data["center"].y() + FT(arc_data["radius"] * math.sin(new_angle)),
        )

    def point_to_segment_index_and_fraction(
        self, point: Point_2 | TPoint
    ) -> tuple[int, Any]:
        """
        Map a point on the path to its segment index and local fraction.

        When a point lies on two consecutive segments, the earlier segment index is
        returned, matching the original implementation.
        """

        if isinstance(point, Point_2):
            tpoint = conversions.to_TPoint(point)
            cgal_point = point
        else:
            tpoint = point
            cgal_point = conversions.to_Point_2(tpoint)

        traits = Arr_traits()
        comparer = traits.compare_y_at_x_2_object()
        for segment_index, (start, end) in enumerate(zip(self.points[:-1], self.points[1:])):
            arc_data = self._extract_arc_data(start, end)
            if arc_data is not None:
                if disc_gu.on_arc_by_angles(
                    arc_data["center"],
                    arc_data["radius"],
                    start.location,
                    end.location,
                    cgal_point,
                    arc_data["clockwise"],
                ):
                    return (
                        segment_index,
                        disc_gu.arc_length(
                            arc_data["center"],
                            arc_data["radius"],
                            start.location,
                            cgal_point,
                            arc_data["clockwise"],
                        )
                        / self.segment_length(segment_index),
                    )
            elif self.is_point_on_segment(
                traits, comparer, tpoint, start.location, end.location
            ):
                return (
                    segment_index,
                    self.metric.dist(start.location, cgal_point)
                    / self.segment_length(segment_index),
                )

        raise ValueError(f"Point {cgal_point} is not on path")

    def is_point_on_segment(
        self,
        traits: Arr_traits,
        comparer: Any,
        tpoint: TPoint,
        start: Point_2 | TPoint,
        end: Point_2 | TPoint,
    ) -> bool:
        """Return whether a CGAL point lies on the given straight segment."""

        if USING_CONIC_TRAITS:
            start = conversions.to_TPoint(start)
            end = conversions.to_TPoint(end)
            make_curve = traits.construct_curve_2_object()
            make_x_monotone_curve_2 = traits.make_x_monotone_2_object()
            segment = make_x_monotone_curve_2(make_curve(start, end))[0]
        else:
            segment = X_monotone_curve_2(start, end)

        return comparer(tpoint, segment) == CGALPY.Result.EQUAL

    def _extract_arc_data(
        self, source: PathPoint, target: PathPoint
    ) -> dict[str, Any] | None:
        """Validate and normalize arc metadata stored on a path point."""

        arc_data = source.data.get("arc", None)
        if arc_data is None:
            return None

        if "cx" not in arc_data or "cy" not in arc_data or "clockwise" not in arc_data:
            raise ValueError("Arc data must contain 'cx', 'cy' and 'clockwise' fields")

        cx = float(arc_data["cx"])
        cy = float(arc_data["cy"])
        center = Point_2(cx, cy)

        r_start = Metric_Euclidean.dist(source.location, center).to_double()
        r_end = Metric_Euclidean.dist(target.location, center).to_double()

        eps = 1e-12
        if r_start <= 0 or abs(r_start - r_end) > eps * (r_start + r_end + 1.0):
            raise ValueError(
                "Invalid arc data: radius must be the same for start and end points"
            )

        return {
            "radius": r_start,
            "center": center,
            "clockwise": arc_data["clockwise"],
        }
