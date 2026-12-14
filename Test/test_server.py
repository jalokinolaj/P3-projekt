

from configtest import *


def boot(server, robot, node):
    send(server, f"fleet/robots/{robot}/status", {"robot_id": robot, "state": "IDLE", "node": node})

def test_no_route_before_start(server):
    boot(server, "robot1", "S0")
    send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": "D"})
    assert routes(server, "robot1") == []

def test_start_send_first_route(server):
    boot(server, "robot1", "S0")
    send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": "D"})
    send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": "START_NODE_TRIGGER"})
    assert len(routes(server, "robot1")) == 1
    assert routes(server, "robot1")[0] == [["S0", None, 0], ["D", "SOUTH", 1]]
    assert server.robot_states["robot1"] == "MOVING"

def test_publish_route_compresses_straight_through_delivery_nodes(server):
    path = [
        ("S0", None, 0),
        ("D1", "EAST", 1),
        ("A", "EAST", 2),
        ("D2", "SOUTH", 3),
        ("B", "EAST", 4),
    ]
    server.fleet_manager.active_paths["robot1"] = path

    server.publish_route("robot1", path)

    assert routes(server, "robot1") == [[
        ["S0", None, 0],
        ["A", "EAST", 2],
        ["D2", "SOUTH", 3],
        ["B", "EAST", 4],
    ]]
    assert server.fleet_manager.active_paths["robot1"] == path

def test_idle_send_next_goal(server):
    boot(server, "robot1", "S0")
    for g in ["D", "START_NODE_TRIGGER", "B", "START_NODE_TRIGGER"]:
        send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": g})
    send(server, "fleet/robots/robot1/status", {"robot_id": "robot1", "state": "IDLE", "node": "D"})
    assert len(routes(server, "robot1")) == 2
    assert routes(server, "robot1")[1] == [["D", None, 0], ["C", "WEST", 1], ["B", "WEST", 2]]

def test_home_and_empty_queue(server):
    boot(server, "robot1", "S0")
    for g in ["D", "START_NODE_TRIGGER"]:
        send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": g})
    send(server, "fleet/robots/robot1/status", {"robot_id": "robot1", "state": "IDLE", "node": "D"})
    send(server, "fleet/robots/robot1/status", {"robot_id": "robot1", "state": "IDLE", "node": "S0"})
    assert server.robot_started["robot1"] == False

def test_double_idle_does_not_send_2_routes(server):
    boot(server, "robot1", "S0")
    for g in ["D", "START_NODE_TRIGGER"]:
        send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": g})
    n = len(routes(server, "robot1"))
    send(server, "fleet/robots/robot1/status", {"robot_id": "robot1", "state": "MOVING", "node": "S0"})
    assert len(routes(server, "robot1")) == n

def test_error_blocks_and_clears(server):
    boot(server, "robot", "S0")
    for g in ["D", "START_NODE_TRIGGER"]:
        send(server, "fleet/robots/robot/apriltag", {"robot_id": "robot", "goal_node": g})
    send(server, "fleet/robots/robot/error", {"robot_id": "robot", "last_known_node": "A", "expected_node": "D"})
    assert server.robot_states["robot"] == "ERROR"
    assert not server.robot_queues["robot"]
    assert server.robot_started["robot"] == False

def test_failed_planning_requeues_goal(server):
    boot(server, "robot1", "S0")
    boot(server, "robot2", "A")

    server.fleet_manager.block_nodes("robot2", ["D"])
    for g in ["D", "START_NODE_TRIGGER"]:
        send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": g})
    assert list(server.robot_queues["robot1"]) == ["D"]
    assert routes(server, "robot1") == []

def test_two_robots_have_independet_queues(server):
    boot(server, "robot1", "S0")
    boot(server, "robot2", "A")
    send(server, "fleet/robots/robot1/apriltag", {"robot_id": "robot1", "goal_node": "D"})
    assert list(server.robot_queues["robot1"]) == ["D"]
    assert list(server.robot_queues["robot2"]) == []

def test_invalid_json_not_crashing(server):
    class InvalidMessage:
        topic = "fleet/robots/robot1/status"
        payload = "{invalid_json}"
    server.on_message(None, None, InvalidMessage())
    assert server.robot_states == {}
    assert server.client.published_messages == []

def test_error_state_is_not_overwritten_by_status(server):
    boot(server, "robot1", "S0")
    send(server, "fleet/robots/robot1/error", {"robot_id": "robot1", "last_known_node": "A", "expected_node": "D"})
    assert server.robot_states["robot1"] == "ERROR"
    send(server, "fleet/robots/robot1/status", {"robot_id": "robot1", "state": "IDLE", "node": "A"})
    assert server.robot_states["robot1"] == "ERROR"

def test_error_robot_position_not_changed_by_status(server):
    boot(server, "r1", "S1")
    send(server, "fleet/robots/r1/error", {"robot_id": "r1", "last_known_node": "A", "expected_node": "B"})
    send(server, "fleet/robots/r1/status", {"robot_id": "r1", "state": "MOVING", "node": "S2"})
    assert server.robot_nodes["r1"] == "A"

def test_swap_deadlock_one_robot_returns_home():
    """robot_1 waits on D2 for D4 while Robot_2 waits on D4 for D2: one of them drives home to make way."""
    s = FleetServer(client=FakeMQTTClient())  # The real warehouse map
    for robot, home in (("robot_1", "S1"), ("Robot_2", "S0")):
        send(s, f"fleet/robots/{robot}/status", {"robot_id": robot, "state": "IDLE", "node": home})
    send(s, "fleet/robots/robot_1/apriltag", {"robot_id": "robot_1", "goal_node": "D2"})
    send(s, "fleet/robots/robot_1/apriltag", {"robot_id": "robot_1", "goal_node": "D4"})
    send(s, "fleet/robots/Robot_2/apriltag", {"robot_id": "Robot_2", "goal_node": "D4"})
    send(s, "fleet/robots/Robot_2/apriltag", {"robot_id": "Robot_2", "goal_node": "D2"})
    for robot in ("robot_1", "Robot_2"):
        send(s, f"fleet/robots/{robot}/apriltag", {"robot_id": robot, "goal_node": "START_NODE_TRIGGER"})

    # Both reach their first goal, then each wants the node the other one stands on
    s.current_time = 30
    send(s, "fleet/robots/robot_1/status", {"robot_id": "robot_1", "state": "IDLE", "node": "D2"})
    send(s, "fleet/robots/Robot_2/status", {"robot_id": "Robot_2", "state": "IDLE", "node": "D4"})

    # One of them can't reach its goal, so it heads home and keeps that goal first in its queue;
    # the other one then gets the node that was freed up
    goals = {"robot_1": "D4", "Robot_2": "D2"}
    homes = {"robot_1": "S1", "Robot_2": "S0"}
    went_home = [r for r in goals if routes(s, r)[-1][-1][0] == homes[r]]
    assert len(went_home) == 1
    away = went_home[0]
    other = "Robot_2" if away == "robot_1" else "robot_1"
    assert list(s.robot_queues[away]) == [goals[away]]
    assert routes(s, other)[-1][-1][0] == goals[other]

    # Once it's home, it gets its route to its goal
    s.current_time = 60
    send(s, f"fleet/robots/{other}/status", {"robot_id": other, "state": "IDLE", "node": goals[other]})
    send(s, f"fleet/robots/{away}/status", {"robot_id": away, "state": "IDLE", "node": homes[away]})
    assert routes(s, away)[-1][-1][0] == goals[away]


def grants(server, robot_id):
    return [p["node"] for t, p in server.client.published_messages if t == f"fleet/robots/{robot_id}/grant"]

def ask(server, robot_id, node):
    send(server, f"fleet/robots/{robot_id}/request_node", {"robot_id": robot_id, "node": node})

def at(server, robot_id, node, state="MOVING"):
    send(server, f"fleet/robots/{robot_id}/status", {"robot_id": robot_id, "state": state, "node": node})

def test_node_lock_grants_free_node(server):
    boot(server, "r1", "S0")
    ask(server, "r1", "A")
    assert grants(server, "r1") == ["A"]

def test_node_lock_waits_until_other_robot_leaves(server):
    boot(server, "r1", "S0")
    boot(server, "r2", "A")
    ask(server, "r1", "A")
    assert grants(server, "r1") == []      # r2 stands on A
    at(server, "r2", "B")                  # r2 drove on to B, so A is free
    assert grants(server, "r1") == ["A"]

def test_node_lock_holds_granted_node_until_robot_has_passed_it(server):
    boot(server, "r1", "S0")
    boot(server, "r2", "C")
    ask(server, "r1", "A")
    assert grants(server, "r1") == ["A"]
    ask(server, "r2", "A")
    assert grants(server, "r2") == []      # r1 may drive into A, even though it hasn't reported it yet
    at(server, "r1", "A")
    assert grants(server, "r2") == []      # r1 stands on A
    ask(server, "r1", "B")
    at(server, "r1", "B")
    assert grants(server, "r2") == ["A"]   # r1 left A

def test_node_lock_also_covers_delivery_nodes_driven_through(server):
    boot(server, "r1", "S0")
    boot(server, "r2", "C")
    # r1's route goes S0 -> D2 -> A, but D2 is left out of the route it gets (it drives straight through)
    server.fleet_manager.active_paths["r1"] = [("S0", None, 0), ("D2", "EAST", 1), ("A", "EAST", 2)]
    ask(server, "r1", "A")
    assert grants(server, "r1") == ["A"]
    ask(server, "r2", "D2")
    assert grants(server, "r2") == []      # r1 drives through D2 on its way to A
    at(server, "r1", "A")
    assert grants(server, "r2") == ["D2"]

def test_node_lock_robots_waiting_for_each_other_one_goes_around(server):
    # Head-on: r1 on A wants B, r2 on B wants A. r2 can go around through C and D.
    boot(server, "r1", "A")
    boot(server, "r2", "B")
    server.fleet_manager.active_paths["r1"] = [("A", None, 0), ("B", "EAST", 1), ("C", "EAST", 2)]
    server.fleet_manager.active_paths["r2"] = [("B", None, 0), ("A", "WEST", 1), ("S0", "WEST", 2)]
    ask(server, "r1", "B")
    ask(server, "r2", "A")
    new_routes = routes(server, "r1") + routes(server, "r2")
    assert len(new_routes) == 1                       # One of them got a new route...
    route = [step[0] for step in new_routes[0]]
    mover_start, blocked = (("A", "B") if routes(server, "r1") else ("B", "A"))
    assert route[0] == mover_start
    assert blocked not in route                       # ...that doesn't drive through the other robot
