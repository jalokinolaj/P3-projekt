import os
from time import perf_counter

from pathfinding.pathfinding import a_star_search
from pathfinding.graph import load_graph_data

DATA_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "data",
    "adjacency_list.json",
)


def benchmark_astar(iterations=1000):
    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)
    start = perf_counter()

    for _ in range(iterations):
        a_star_search(
            adjacency_list,
            node_coordinates,
            start_node="S0",
            goal_node="D4",
            step_cost=1,
            turn_cost=1,
            timetable={},
            start_time=0,
            time_cost=1,
        )

    elapsed = perf_counter() - start
    print(
        f"{iterations} A* searches: {elapsed:.4f} seconds total, "
        f"{elapsed / iterations * 1000:.3f} ms average"
    )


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


def test_robot_path_with_turn_cost():
    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)
    shared_timetable = {}

    robot_path = a_star_search(
        adjacency_list,
        node_coordinates,
        start_node="S0",
        goal_node="D4",
        step_cost=1,
        turn_cost=2,
        timetable=shared_timetable,
        start_time=0,
        time_cost=1,
    )

    assert robot_path is not None
    assert robot_path[0][0] == "S0"
    assert robot_path[-1][0] == "D4"
    nodes_visited = [step[0] for step in robot_path]
    assert nodes_visited == ["S0", "D3", "I3", "I4", "D4"]

def test_robot_with_four_robots():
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


def test_a_star_returns_none_when_start_node_is_reserved():
    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)

    path = a_star_search(
        adjacency_list,
        node_coordinates,
        start_node="S0",
        goal_node="D4",
        step_cost=1,
        turn_cost=1,
        timetable={("S0", 0): "robot_1"},
        start_time=0,
        time_cost=1,
    )

    assert path is None


def test_a_star_returns_none_when_goal_is_permanently_reserved():
    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)

    path = a_star_search(
        adjacency_list,
        node_coordinates,
        start_node="S0",
        goal_node="D4",
        step_cost=1,
        turn_cost=1,
        timetable={("permanent_node", "D4"): "robot_1"},
        start_time=0,
        time_cost=1,
    )

    assert path is None


def test_a_star_returns_none_when_goal_is_unreachable():
    path = a_star_search(
        adjacency_list={"S0": {}, "D0": {}},
        node_coordinates={"S0": (0, 0), "D0": (0, 1)},
        start_node="S0",
        goal_node="D0",
        step_cost=1,
        turn_cost=1,
        timetable={},
        start_time=0,
        time_cost=1,
    )

    assert path is None


def test_node_buffer_keeps_robots_apart():
    """No two robots are planned on the same node less than NODE_BUFFER seconds apart (decimal edge costs included)."""
    from pathfinding.pathfinding import NODE_BUFFER
    from fleetmanager.fleetmanager import FleetManager

    adjacency_list, node_coordinates = load_graph_data(DATA_PATH)
    fleet = FleetManager(adjacency_list, node_coordinates, step_cost=1, turn_cost=2, time_cost=1)
    fleet.register_robot("robot_1", "S1")
    fleet.register_robot("robot_2", "S0")

    # The routes where the two robots collided at I5
    path_1 = fleet.request_route("robot_1", "S1", "D0", 0)
    path_2 = fleet.request_route("robot_2", "S0", "D1", 0)
    assert path_1 is not None and path_2 is not None

    for node_1, _, time_1 in path_1:
        for node_2, _, time_2 in path_2:
            if node_1 == node_2:
                assert abs(time_1 - time_2) >= NODE_BUFFER, (node_1, time_1, time_2)

if __name__ == "__main__":
    benchmark_astar()