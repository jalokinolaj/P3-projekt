import json
import os

from fleetmanager.fleetmanager import FleetManager
from pathfinding.graph import load_graph_data
from pathfinding.pathfinding import a_star_search, edge_key, permanent_node_key

DATA_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "data",
    "adjacency_list.json",
)


def run_sample_routes_and_dump_timetable(output_path=None):
    """Run two sample routes and write their routes and reservations as JSON."""
    if output_path is None:
        output_path = os.path.join(
            os.path.dirname(os.path.dirname(__file__)),
            "data",
            "timetable.json",
        )

    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)
    fleet = FleetManager(
        adjacency_list,
        node_coordinates,
        step_cost=1,
        turn_cost=2,
        time_cost=1,
    )

    route_specs = [
        ("robot_1", "S1", "D0"),
        ("robot_2", "S0", "D1"),
    ]
    for robot_id, start_node, _ in route_specs:
        fleet.register_robot(robot_id, start_node)

    routes = {}
    for robot_id, start_node, goal_node in route_specs:
        path = fleet.request_route(robot_id, start_node, goal_node, start_time=0)
        if path is None:
            raise RuntimeError(
                f"Could not find a sample route for {robot_id}: "
                f"{start_node} -> {goal_node}"
            )
        routes[robot_id] = [
            {"node": node, "direction": direction, "time": time}
            for node, direction, time in path
        ]

    reservations = []
    for key, robot_id in sorted(fleet.shared_timetable.items(), key=lambda item: repr(item[0])):
        if key[0] == "edge":
            reservation = {
                "type": "edge",
                "from_node": key[1],
                "to_node": key[2],
                "start_time": key[3],
                "end_time": key[4],
            }
        elif key[0] == "permanent_node":
            reservation = {"type": "permanent_node", "node": key[1]}
        else:
            reservation = {"type": "node", "node": key[0], "time": key[1]}
        reservation["robot_id"] = robot_id
        reservations.append(reservation)

    output_path = os.path.abspath(os.fspath(output_path))
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as output_file:
        json.dump({"routes": routes, "reservations": reservations}, output_file, indent=2)
        output_file.write("\n")

    return output_path


def test_two_robot_paths_reserve_separate_times():
    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)
    shared_timetable = {}

    robot_1_path = a_star_search(
        adjacency_list,
        node_coordinates,
        start_node="S0",
        goal_node="D4",
        step_cost=1,
        turn_cost=1,
        timetable=shared_timetable,
        start_time=0,
        time_cost=1,
    )

    assert robot_1_path is not None
    assert robot_1_path[0][0] == "S0"
    assert robot_1_path[-1][0] == "D4"
    nodes_visited = [step[0] for step in robot_1_path]
    assert nodes_visited == ["S0", "D3", "I3", "I4", "D4"]

    for node, _, time in robot_1_path:
        shared_timetable[(node, time)] = "Robot_1"

    robot_2_path = a_star_search(
        adjacency_list,
        node_coordinates,
        start_node="S1",
        goal_node="D3",
        step_cost=1,
        turn_cost=1,
        timetable=shared_timetable,
        start_time=0,
        time_cost=1,
    )

    assert robot_2_path is not None
    assert robot_2_path[0][0] == "S1"
    assert robot_2_path[-1][0] == "D3"


def test_request_route_reserves_path_and_replaces_previous_reservations(monkeypatch):
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    paths = iter(
        [
            [("S0", None, 0), ("I0", "east", 1)],
            [("S0", None, 0), ("D0", "north", 2)],
        ]
    )
    monkeypatch.setattr(
        "fleetmanager.fleetmanager.a_star_search",
        lambda *args, **kwargs: next(paths),
    )

    first_path = fleet.request_route("robot_1", "S0", "I0", 0)
    assert first_path == [("S0", None, 0), ("I0", "east", 1)]
    assert fleet.shared_timetable[("S0", 0)] == "robot_1"
    assert fleet.shared_timetable[edge_key("S0", "I0", 0, 1)] == "robot_1"
    assert fleet.shared_timetable[permanent_node_key("I0")] == "robot_1"
    assert fleet.route_ids["robot_1"] == 1

    second_path = fleet.request_route("robot_1", "S0", "D0", 0)
    assert second_path == [("S0", None, 0), ("D0", "north", 2)]
    assert edge_key("S0", "I0", 0, 1) not in fleet.shared_timetable
    assert permanent_node_key("I0") not in fleet.shared_timetable
    assert fleet.shared_timetable[edge_key("S0", "D0", 0, 2)] == "robot_1"
    assert fleet.shared_timetable[permanent_node_key("D0")] == "robot_1"
    assert fleet.route_ids["robot_1"] == 2


def test_request_route_restores_previous_route_when_replanning_fails(monkeypatch):
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    previous_path = [("S0", None, 0), ("I0", "east", 1)]
    paths = iter([previous_path, None])
    monkeypatch.setattr(
        "fleetmanager.fleetmanager.a_star_search",
        lambda *args, **kwargs: next(paths),
    )

    assert fleet.request_route("robot_1", "S0", "I0", 0) == previous_path
    previous_reservations = fleet.shared_timetable.copy()

    assert fleet.request_route("robot_1", "S0", "D0", 0) is None

    assert fleet.active_paths["robot_1"] == previous_path
    assert fleet.shared_timetable == previous_reservations
    assert fleet.route_ids["robot_1"] == 1


def test_expected_node_returns_last_node_reached_by_time():
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    fleet.active_paths["robot_1"] = [
        ("S0", None, 0),
        ("I0", "east", 1.5),
        ("D0", "north", 3),
    ]

    assert fleet.expected_node("robot_1", -1) is None
    assert fleet.expected_node("robot_1", 0) == "S0"
    assert fleet.expected_node("robot_1", 2) == "I0"
    assert fleet.expected_node("robot_1", 10) == "D0"
    assert fleet.expected_node("unknown", 10) is None


def test_next_node_info_skips_delivery_nodes_and_finds_future_node():
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    fleet.active_paths["robot_1"] = [
        ("S0", None, 0),
        ("D0", "east", 1),
        ("I0", "east", 2),
        ("D1", "north", 3),
        ("I1", "east", 4),
    ]

    assert fleet.next_node_info("robot_1", 1.5) == ("I0", "east", 2)
    assert fleet.next_node_info("robot_1", 2.5) == (None, None, None)
    assert fleet.next_node_info("robot_1", 3.5) == ("I1", "east", 4)
    assert fleet.next_node_info("robot_1", 4) == (None, None, None)
    assert fleet.next_node_info("unknown", 0) == (None, None, None)


def test_compress_route_removes_only_straight_through_delivery_nodes():
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    route = [
        ("S0", None, 0),
        ("D0", "east", 1),
        ("I0", "east", 2),
        ("D1", "north", 3),
        ("I1", "east", 4),
        ("D2", "east", 5),
    ]

    assert fleet.compress_route([]) == []
    assert fleet.compress_route([("S0", None, 0)]) == [("S0", None, 0)]
    assert fleet.compress_route(route) == [
        ("S0", None, 0),
        ("I0", "east", 2),
        ("D1", "north", 3),
        ("I1", "east", 4),
        ("D2", "east", 5),
    ]


def test_cleanup_past_reservations_keeps_buffer_boundary_and_permanent_nodes():
    fleet = FleetManager({}, {}, step_cost=1, turn_cost=1, time_cost=1)
    old_node_reservation = ("S0", 1)
    boundary_reservation = ("I0", 2)
    old_edge_reservation = edge_key("S0", "I0", 0, 1)
    permanent_reservation = permanent_node_key("D0")
    fleet.shared_timetable = {
        old_node_reservation: "robot_1",
        boundary_reservation: "robot_1",
        old_edge_reservation: "robot_1",
        permanent_reservation: "robot_1",
    }

    fleet.cleanup_past_reservations(current_time=4)

    assert old_node_reservation not in fleet.shared_timetable
    assert old_edge_reservation not in fleet.shared_timetable
    assert fleet.shared_timetable[boundary_reservation] == "robot_1"
    assert fleet.shared_timetable[permanent_reservation] == "robot_1"


def test_run_sample_routes_and_dump_timetable_writes_json(tmp_path):
    output_path = tmp_path / "timetable.json"

    written_path = run_sample_routes_and_dump_timetable(output_path)

    with open(written_path, encoding="utf-8") as input_file:
        timetable_data = json.load(input_file)

    assert set(timetable_data["routes"]) == {"robot_1", "robot_2"}
    assert timetable_data["reservations"]
    assert all("robot_id" in reservation for reservation in timetable_data["reservations"])
    assert any(reservation["type"] == "edge" for reservation in timetable_data["reservations"])
    assert any(
        reservation["type"] == "permanent_node"
        for reservation in timetable_data["reservations"]
    )


def test_run_sample_routes_and_dump_timetable_raises_when_route_fails(
    tmp_path, monkeypatch
):
    output_path = tmp_path / "timetable.json"
    monkeypatch.setattr(FleetManager, "request_route", lambda *args, **kwargs: None)

    try:
        run_sample_routes_and_dump_timetable(output_path)
    except RuntimeError as error:
        assert "Could not find a sample route for robot_1" in str(error)
    else:
        raise AssertionError("Expected a RuntimeError when sample route planning fails")

    assert not output_path.exists()