"""Unit tests for navigation/corridor detection (no hardware required)."""

import sys

sys.path.insert(0, "/home/venom/DRISHTI")

from pi.navigation.corridor_detection import (
    SectorNav, CorridorDetector, NavigationAdvice,
)


def _sector(index, centre, dist, state, blocked):
    return SectorNav(index=index, centre_angle_deg=centre,
                     min_distance_m=dist, state=state, blocked=blocked)


def test_all_blocked_no_corridor():
    # All 36 sectors blocked.
    sectors = [_sector(i, i * 10 - 175, 0.5, "blocked", True) for i in range(36)]
    nav = CorridorDetector()
    advice = nav.assess(sectors, 1000.0)
    assert advice.warning_state == "blocked"
    assert advice.suggested_direction_deg is None
    assert advice.suggested_corridor is None
    assert len(advice.corridors) == 0


def test_clear_forward_corridor():
    # All sectors clear (far) -> a corridor exists, suggestion near forward.
    sectors = [_sector(i, i * 10 - 175, 5.0, "clear", False) for i in range(36)]
    nav = CorridorDetector(min_clearance_m=1.0, min_corridor_width_deg=30.0)
    advice = nav.assess(sectors, 1000.0)
    assert advice.warning_state == "none"
    assert advice.suggested_direction_deg is not None
    assert len(advice.corridors) >= 1
    # nearest obstacle far
    assert advice.nearest_obstacle_distance_m == 5.0


def _sector(index, centre, dist, state, blocked, valid=True):
    return SectorNav(index=index, centre_angle_deg=centre,
                     min_distance_m=dist, state=state, blocked=blocked, valid=valid)


def test_unknown_sectors_treated_blocked():
    # Unknown sectors (invalid, valid=False) treated as blocked -> no corridor.
    sectors = [_sector(i, i * 10 - 175, None, "unknown", True, valid=False)
               for i in range(36)]
    nav = CorridorDetector(treat_unknown_as_blocked=True)
    advice = nav.assess(sectors, 1000.0)
    assert advice.warning_state == "blocked"
    assert advice.suggested_direction_deg is None


def test_corridor_width_filter():
    # Only a narrow free run (1 sector = 10 deg) below min width -> no corridor.
    sectors = []
    for i in range(36):
        # sector index 18 (centre 5) clear, rest blocked
        if i == 18:
            sectors.append(_sector(i, 5.0, 5.0, "clear", False))
        else:
            sectors.append(_sector(i, i * 10 - 175, 0.5, "blocked", True))
    nav = CorridorDetector(min_corridor_width_deg=30.0)
    advice = nav.assess(sectors, 1000.0)
    assert len(advice.corridors) == 0  # 10 deg < 30 deg min width
    assert advice.warning_state == "blocked"


def test_nearest_obstacle():
    sectors = [_sector(i, i * 10 - 175, 5.0, "clear", False) for i in range(36)]
    # Make one sector close.
    sectors[5].min_distance_m = 1.2
    sectors[5].state = "blocked"
    sectors[5].blocked = True
    nav = CorridorDetector()
    advice = nav.assess(sectors, 1000.0)
    assert advice.nearest_obstacle_distance_m == 1.2


if __name__ == "__main__":
    test_all_blocked_no_corridor()
    test_clear_forward_corridor()
    test_unknown_sectors_treated_blocked()
    test_corridor_width_filter()
    test_nearest_obstacle()
    print("ALL navigation unit tests PASSED")
