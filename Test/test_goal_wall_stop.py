from unittest.mock import patch

from robot import navigation as navigation_module
from robot.navigation import RobotNavigation


class FakeVision:
    def reset_latest_tag(self):
        pass

    def get_latest_tag(self):
        return None


class FakeMotion:
    def __init__(self):
        self.forward_calls = 0
        self.stop_calls = 0
        self.smooth_stop_calls = 0

    def move_forward(self, speed):
        self.forward_calls += 1

    def stop(self):
        self.stop_calls += 1

    def smooth_stop(self):
        self.smooth_stop_calls += 1


class FakeLidar:
    def __init__(self, distance):
        self.distance = distance

    def get_distance(self):
        if isinstance(self.distance, list):
            return self.distance.pop(0)
        return self.distance


def make_navigation(distance, errors):
    motion = FakeMotion()
    navigation = RobotNavigation(
        robot_id="test",
        vision_system=FakeVision(),
        robot_motion=motion,
        lidar_scan=FakeLidar(distance),
        on_error=lambda last_known, expected, code: errors.append(
            (last_known, expected, code)
        ),
    )
    return navigation, motion


def test_wall_at_goal_stops_and_reports_expected_node():
    errors = []
    navigation, motion = make_navigation(
        {"front": 150, "left_wall": None, "right_wall": None},
        errors,
    )

    navigation.navigate_route([
        ("I0", None, 0),
        ("D0", "NORTH", 1),
    ])

    assert motion.forward_calls == 0
    assert motion.smooth_stop_calls == 1
    assert motion.stop_calls == 1
    assert errors == [("I0", "D0", "FRONT_WALL_DETECTED")]
    assert navigation.current_state == "ERROR"


def test_missing_lidar_scan_stops_and_reports_error():
    errors = []
    navigation, motion = make_navigation(None, errors)

    navigation.navigate_route([
        ("I0", None, 0),
        ("D0", "NORTH", 1),
    ])

    assert motion.forward_calls == 0
    assert motion.smooth_stop_calls == 1
    assert errors == [("I0", "D0", "LIDAR_SCAN_UNAVAILABLE")]


def test_unexpected_intersection_stops_and_reports_error():
    errors = []
    scans = [
        {
            "front": 500,
            "left": 100,
            "right": 100,
            "left_wall": 100,
            "right_wall": 100,
            "opening_center": 130,
        },
        {
            "front": 500,
            "left": 100,
            "right": 100,
            "left_wall": 100,
            "right_wall": 100,
            "opening_center": 60,
        },
    ]
    navigation, motion = make_navigation(scans, errors)
    navigation.drive_straight_with_lidar = lambda *args: None

    with patch.object(navigation_module.time, "monotonic", side_effect=[0, 1, 2]):
        with patch.object(navigation_module.time, "sleep"):
            navigation.navigate_route([
                ("I0", None, 0),
                ("D0", "NORTH", 1),
            ])

    assert motion.smooth_stop_calls == 1
    assert motion.stop_calls == 1
    assert errors == [("I0", "D0", "INTERSECTION_BEFORE_GOAL")]


def test_confirmed_side_opening_stops_and_reports_error():
    errors = []
    scans = [
        {
            "front": 500,
            "left": side_distance,
            "right": side_distance,
            "left_wall": side_distance,
            "right_wall": side_distance,
            "opening_center": None,
        }
        for side_distance in [100, 100, 100, 500, 500, 500, 500]
    ]
    navigation, motion = make_navigation(scans, errors)
    navigation.drive_straight_with_lidar = lambda *args: None

    with patch.object(navigation_module.time, "monotonic", side_effect=[0, 1, 2, 3, 4, 5, 6, 7]):
        with patch.object(navigation_module.time, "sleep"):
            navigation.navigate_route([
                ("I0", None, 0),
                ("D0", "NORTH", 1),
            ])

    assert motion.smooth_stop_calls == 1
    assert motion.stop_calls == 1
    assert errors == [("I0", "D0", "INTERSECTION_BEFORE_GOAL")]
