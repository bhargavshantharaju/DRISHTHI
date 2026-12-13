"""DRISHTI navigation assistance.

Reads LiDAR sector data + occupancy grid and produces clear-direction / corridor
suggestions. OUTPUT ONLY — no motor commands are ever emitted.

Blocked directions are derived from 36-sector minimum distances. Unknown /
invalid sectors are treated as blocked by default (safety).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple


@dataclass
class SectorNav:
    index: int
    centre_angle_deg: float
    min_distance_m: Optional[float]
    state: str  # "blocked" | "caution" | "clear" | "unknown"
    blocked: bool
    valid: bool = True


@dataclass
class Corridor:
    start_angle_deg: float
    end_angle_deg: float
    centre_angle_deg: float
    width_deg: float
    min_clearance_m: float
    score: float


@dataclass
class NavigationAdvice:
    stamp_ms: float
    suggested_direction_deg: Optional[float]
    suggested_corridor: Optional[Corridor]
    nearest_obstacle_distance_m: Optional[float]
    nearest_obstacle_direction_deg: Optional[float]
    clearance_m: Optional[float]
    blocked_sectors: List[SectorNav]
    corridors: List[Corridor]
    warning_state: str  # "none" | "caution" | "blocked"
    reason: str
    associated_objects: list = field(default_factory=list)


class CorridorDetector:
    def __init__(self,
                 sector_count: int = 36,
                 blocked_distance_m: float = 1.0,
                 caution_distance_m: float = 2.0,
                 treat_unknown_as_blocked: bool = True,
                 min_corridor_width_deg: float = 30.0,
                 min_clearance_m: float = 1.0,
                 forward_cone_half_angle_deg: float = 45.0,
                 max_display_distance_m: float = 5.0):
        self.sector_count = sector_count
        self.blocked_distance_m = blocked_distance_m
        self.caution_distance_m = caution_distance_m
        self.treat_unknown_as_blocked = treat_unknown_as_blocked
        self.min_corridor_width_deg = min_corridor_width_deg
        self.min_clearance_m = min_clearance_m
        self.forward_cone_half_angle_deg = forward_cone_half_angle_deg
        self.max_display_distance_m = max_display_distance_m

    def assess(self, sectors, stamp_ms: float,
               associated_objects: Optional[list] = None) -> NavigationAdvice:
        """Build navigation advice from sector info.

        `sectors`: list of SectorInfo (from LidarProcessor).
        `associated_objects`: fused object detections with LiDAR association.
        """
        sector_navs: List[SectorNav] = []
        nearest_dist = None
        nearest_dir = None

        for s in sectors:
            blocked = False
            if not s.valid:
                blocked = self.treat_unknown_as_blocked
            elif s.min_distance_m is not None and s.min_distance_m > 0:
                # Never treat an invalid or zero-distance measurement as a real obstacle.
                if s.min_distance_m < self.blocked_distance_m:
                    blocked = True
                if nearest_dist is None or s.min_distance_m < nearest_dist:
                    nearest_dist = s.min_distance_m
                    nearest_dir = s.centre_angle_deg
            sector_navs.append(SectorNav(
                index=s.index,
                centre_angle_deg=s.centre_angle_deg,
                min_distance_m=s.min_distance_m,
                state=s.state,
                blocked=blocked,
            ))

        corridors = self._find_corridors(sector_navs)
        suggestion, corridor, warning, reason = self._select_suggestion(
            corridors, sector_navs, nearest_dist)

        # Associated objects within display range, sorted by distance.
        objs = []
        if associated_objects:
            for o in associated_objects:
                la = o.get("lidar_association", {}) if isinstance(o, dict) else o.lidar_association
                dist = la.get("distance_m") if isinstance(la, dict) else getattr(la, "distance_m", None)
                if dist is not None and dist <= self.max_display_distance_m:
                    objs.append({
                        "class": o.get("class_name") if isinstance(o, dict) else o.class_name,
                        "track_id": o.get("track_id") if isinstance(o, dict) else o.track_id,
                        "distance_m": dist,
                        "matched": la.get("matched") if isinstance(la, dict) else getattr(la, "matched", False),
                    })
            objs.sort(key=lambda o: o["distance_m"])

        return NavigationAdvice(
            stamp_ms=stamp_ms,
            suggested_direction_deg=suggestion,
            suggested_corridor=corridor,
            nearest_obstacle_distance_m=nearest_dist,
            nearest_obstacle_direction_deg=nearest_dir,
            clearance_m=nearest_dist,
            blocked_sectors=sector_navs,
            corridors=corridors,
            warning_state=warning,
            reason=reason,
            associated_objects=objs,
        )

    def _find_corridors(self, sector_navs: List[SectorNav]) -> List[Corridor]:
        """Find contiguous runs of unblocked sectors meeting width+clearance."""
        n = self.sector_count
        width_deg = 360.0 / n
        corridors: List[Corridor] = []

        blocked_flags = [s.blocked for s in sector_navs]
        # Duplicate array to handle wrap-around corridors.
        doubled = blocked_flags + blocked_flags

        i = 0
        while i < n:
            if blocked_flags[i]:
                i += 1
                continue
            # start of a free run
            j = i
            run = []
            while j < i + n and not doubled[j]:
                run.append(j % n)
                j += 1
            if not run:
                i = j
                continue
            run_width_deg = len(run) * width_deg
            # min clearance = min distance over the run (cautious: unknown = blocked so excluded)
            run_dists = [sector_navs[k].min_distance_m for k in run
                         if sector_navs[k].min_distance_m is not None]
            min_clearance = min(run_dists) if run_dists else None
            if run_width_deg >= self.min_corridor_width_deg and \
                    (min_clearance is None or min_clearance >= self.min_clearance_m):
                start_angle = sector_navs[run[0]].centre_angle_deg - width_deg / 2.0
                end_angle = sector_navs[run[-1]].centre_angle_deg + width_deg / 2.0
                # centre of run
                mid_idx = run[len(run) // 2]
                centre = sector_navs[mid_idx].centre_angle_deg
                # score: favour wide, far, forward corridors.
                fwd_bonus = 1.0
                diff = abs(((centre + 180) % 360) - 180)  # degrees from forward(0)
                fwd_bonus = max(0.0, 1.0 - diff / 180.0)
                score = (run_width_deg / 360.0) * 0.4 + \
                    (min(min_clearance or 0, 5.0) / 5.0) * 0.4 + fwd_bonus * 0.2
                corridors.append(Corridor(
                    start_angle_deg=start_angle,
                    end_angle_deg=end_angle,
                    centre_angle_deg=centre,
                    width_deg=run_width_deg,
                    min_clearance_m=min_clearance if min_clearance is not None else float("inf"),
                    score=score,
                ))
            i = j

        corridors.sort(key=lambda c: c.score, reverse=True)
        return corridors[:5]

    def _select_suggestion(self, corridors: List[Corridor],
                           sector_navs: List[SectorNav],
                           nearest_dist: Optional[float]) -> Tuple[Optional[float],
                                                                  Optional[Corridor],
                                                                  str, str]:
        if not corridors:
            warning = "blocked"
            reason = "No clear corridor found; all directions blocked or unknown."
            return None, None, warning, reason

        best = corridors[0]
        # Count blocked sectors.
        n_blocked = sum(1 for s in sector_navs if s.blocked)
        n_total = len(sector_navs)

        if n_blocked == 0:
            warning = "none"
            reason = ("All sectors clear; suggesting forward-preferred corridor.")
        elif best.min_clearance_m is not None and best.min_clearance_m < self.caution_distance_m:
            warning = "caution"
            reason = (f"Clear corridor available but closest obstacle at "
                      f"{best.min_clearance_m:.2f}m.")
        else:
            warning = "none"
            reason = ("Clear corridor with adequate clearance.")

        return best.centre_angle_deg, best, warning, reason


__all__ = ["SectorNav", "Corridor", "NavigationAdvice", "CorridorDetector"]
