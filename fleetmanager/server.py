import os
import sys
import json
import time
import paho.mqtt.client as mqtt
import threading
from collections import defaultdict, deque

current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.abspath(os.path.join(current_dir, ".."))
sys.path.append(project_root)
from pathfinding.graph import load_graph_data
from fleetmanager.fleetmanager import FleetManager
from pathfinding.pathfinding import permanent_node_key


MQTT_BROKER = "localhost"#Change this to server IP address if running on a different machine
MQTT_PORT = 1883

SCAN_TIMEOUT = 3.5


class FleetServer:
    def __init__(self, client=None, graph_path=None):

        json_path = graph_path or os.path.join(project_root,"data", "adjacency_list.json")
        self.adjacency_list, self.node_coordinates = load_graph_data(json_path)
        self.lock = threading.RLock()  # Lock for synchronizing access to shared resources
        self.fleet_manager = FleetManager(
            self.adjacency_list,
            self.node_coordinates,
            step_cost=1,
            turn_cost=2,
            time_cost=1
        )

        self.current_time = 0  # Initialize current time
        self.robot_nodes = {}

        self.robot_states = {}
        self.robot_queues = defaultdict(deque)
        self.robot_started = {}
        self.pending_switch = {}

        # Intersection lock: a robot asks before driving into its next node and only drives once the server says yes.
        # This uses where the robots really are, so it also works when a robot is early or late compared to its plan.
        self.node_holder = {}      # node -> robot that stands on it or may drive into it
        self.node_requests = []    # [(robot_id, node)] waiting for a yes, oldest first
        self.granted_ahead = {}    # robot -> nodes it may drive into but hasn't reached yet




        if client is None:
            self.client = mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION1,
                client_id="Server"
            )
        else:
            self.client = client

        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

    def on_connect(self, client, userdata, flags, rc):
        print("Connected to MQTT broker with result code " + str(rc))
        #Subscribe to all robot topics using wildcards, wildcards are used for identifying the robot_id in the topic
        client.subscribe("fleet/robots/+/status")
        client.subscribe("fleet/robots/+/apriltag")
        client.subscribe("fleet/robots/+/error")
        client.subscribe("fleet/robots/+/command")
        client.subscribe("fleet/robots/+/request_node")

    def on_message(self, client, userdata, msg):
        topic = msg.topic
        try:
            raw_payload = msg.payload
            if isinstance(raw_payload, bytes):
                raw_payload = raw_payload.decode("utf-8")
            payload = json.loads(raw_payload)
        except (json.JSONDecodeError, UnicodeDecodeError):
            print(f"Received invalid JSON payload on topic {topic}: {msg.payload}")
            return
        # Extract the robot ID from the payload or the topic
        robot_id = payload.get("robot_id")
        topic_robot_id = topic.split("/")[2]
        robot_id = robot_id or topic_robot_id
        with self.lock:
            if "status" in topic:
                
                state = payload.get("state")
                node = payload.get("node")

                if self.robot_states.get(robot_id) == "ERROR":
                    print(f"Robot {robot_id} is in ERROR state. Ignoring status message.")
                    return
                
                if node is not None:
                    if robot_id not in self.fleet_manager.robot_home:
                        self.fleet_manager.register_robot(robot_id, node)
                    self.robot_nodes[robot_id] = node# Update the robot's current node in the server's state
                    self.robot_reached_node(robot_id, node)
                    switch_node = self.pending_switch.get(robot_id)
                    if switch_node is not None and node == switch_node:
                        route_id = payload.get("route_id")
                        if route_id == self.fleet_manager.route_ids.get(robot_id):# If the robot has reached the switch node and the route ID matches, clear the pending switch
                            self.pending_switch.pop(robot_id, None)
                        elif node != switch_node:
                            print(f"Robot {robot_id} has not reached the switch node yet. Current node: {node}, expected switch node: {switch_node}")
                            self.pending_switch.pop(robot_id)
                            self.return_home(robot_id)
                            
                print(f"Received status from robot {robot_id}: state={state}, node={node}")

                

                self.robot_states[robot_id] = state
                if state == "IDLE":
                    self.process_next_in_queue(robot_id)

            elif "apriltag" in topic:
                goal_node = payload.get("goal_node")
                print(f"Received AprilTag detection from robot {robot_id}: goal_node={goal_node}")

                if goal_node is None:
                    print(f"Received AprilTag detection from robot {robot_id} with no goal node.")
                    return
                if self.robot_states.get(robot_id) == "ERROR":
                    print(f"Robot {robot_id} is in ERROR state. Ignoring AprilTag detection.")
                    return

                if goal_node == "START_NODE_TRIGGER":
                    print(f"Robot {robot_id} is IDLE and received START_NODE_TRIGGER. Processing next in queue.")
                    self.robot_started[robot_id] = True
                    self.process_next_in_queue(robot_id)
                    return
                else:
                    self.robot_queues[robot_id].append(goal_node)
                    print(f"Robot {robot_id} queue: {goal_node}")

            elif "request_node" in topic:
                self.request_node(robot_id, payload.get("node"))

            elif "error" in topic:
                if self.robot_states.get(robot_id) == "ERROR":
                    print(f"Robot {robot_id} is in ERROR state. Ignoring error message.")
                    return
                self.handle_robot_error(
                    robot_id,
                    payload.get("last_known_node"),
                    payload.get("expected_node"),
                )
            elif "command" in topic:
                if payload.get("command") == "reset":
                    self.reset_robot(robot_id, payload.get("node"))
                elif payload.get("command") == "return_home":
                    self.return_home(robot_id)

    def request_node(self, robot_id, node):
        """A robot asks to drive into `node`. It gets a yes on fleet/robots/<id>/grant as soon as nobody else is there."""
        if node is None:
            return
        self.node_requests = [r for r in self.node_requests if r[0] != robot_id]  # A robot waits for one node at a time
        self.node_requests.append((robot_id, node))
        self.grant_waiting_requests()

    def nodes_to_lock(self, robot_id, node):
        """The requested node plus the delivery nodes the robot drives straight through on the way there (they're left out of
        the route the robot gets, so it never asks for them itself)."""
        path = [n for n, _, _ in self.fleet_manager.active_paths.get(robot_id) or []]
        current = self.robot_nodes.get(robot_id)
        if current in path and node in path[path.index(current):]:
            start = path.index(current)
            end = path.index(node, start)
            between = [n for n in path[start + 1:end] if n not in (current, node)]
            return between + [node]
        return [node]

    def grant_waiting_requests(self):
        for robot_id, node in list(self.node_requests):
            nodes = self.nodes_to_lock(robot_id, node)
            busy = [n for n in nodes if self.node_holder.get(n) not in (None, robot_id)]
            if busy:
                print(f"Robot {robot_id} waits to enter {node}: {busy[0]} is taken by robot {self.node_holder[busy[0]]}.")
                continue
            for n in nodes:
                self.node_holder[n] = robot_id
            self.granted_ahead[robot_id] = nodes
            self.node_requests.remove((robot_id, node))
            self.client.publish(f"fleet/robots/{robot_id}/grant", json.dumps({"robot_id": robot_id, "node": node}))
            print(f"Robot {robot_id} may enter {node}.")
        self.resolve_waiting_for_each_other()

    def resolve_waiting_for_each_other(self):
        """Two robots each waiting for the node the other stands on (e.g. head-on in one aisle) would wait forever.
        One of them gets a new route that goes around the other one."""
        waiting = dict(self.node_requests)
        for robot_a, node_a in list(self.node_requests):
            robot_b = self.node_holder.get(node_a)
            if robot_b in (None, robot_a) or robot_b not in waiting:
                continue
            if self.node_holder.get(waiting[robot_b]) != robot_a:
                continue
            for mover, blocker in ((robot_a, robot_b), (robot_b, robot_a)):
                if self.route_around(mover, blocker):
                    return
            print(f"Robots {robot_a} and {robot_b} wait for each other and neither has a way around.")
            return

    def route_around(self, robot_id, blocker):
        path = self.fleet_manager.active_paths.get(robot_id)
        start = self.robot_nodes.get(robot_id)
        blocked_node = self.robot_nodes.get(blocker)
        if not path or start is None or blocked_node is None:
            return False
        goal = path[-1][0]
        heading = next((d for n, d, _ in reversed(path) if n == start and d is not None), None)  # Which way it faces now
        new_path = self.fleet_manager.replan_around(robot_id, start, goal, self.current_time, blocker, blocked_node, start_direction=heading)
        if new_path is None:
            return False
        print(f"Robots {robot_id} and {blocker} wait for each other. Robot {robot_id} goes around {blocked_node} to {goal}.")
        self.node_requests = [r for r in self.node_requests if r[0] != robot_id]  # It'll ask again for the first node of its new route
        self.publish_route(robot_id, new_path)
        return True

    def robot_reached_node(self, robot_id, node):
        """A robot reported where it is: it holds that node, and the nodes it held behind it are free again.
        Nodes it was allowed into but hasn't reached yet stay held."""
        holder = self.node_holder.get(node)
        if holder not in (None, robot_id):
            print(f"Warning: robot {robot_id} reports being at {node}, which is held by robot {holder}.")
        ahead = self.granted_ahead.get(robot_id, [])
        if node in ahead:
            ahead = ahead[ahead.index(node) + 1:]  # Reached: this node and the ones before it are behind the robot now
            self.granted_ahead[robot_id] = ahead
        released = False
        for n, r in list(self.node_holder.items()):
            if r == robot_id and n != node and n not in ahead:
                del self.node_holder[n]
                released = True
        self.node_holder[node] = robot_id
        if released:
            self.grant_waiting_requests()

    def release_robot_nodes(self, robot_id):
        for n, r in list(self.node_holder.items()):
            if r == robot_id:
                del self.node_holder[n]
        self.node_requests = [r for r in self.node_requests if r[0] != robot_id]
        self.granted_ahead.pop(robot_id, None)

    def command_robot(self, robot_id, command, node=None):
        """Send a command to a robot via MQTT. The command can be "reset" or "return_home". If the command is "reset", a node must be provided to reset the robot's position."""
        payload = {
            "robot_id": robot_id,
            "command": command
        }
        if node is not None:
            payload["node"] = node
        self.client.publish(f"fleet/robots/{robot_id}/command", json.dumps(payload))
        print(f"Sent command to robot {robot_id}: {payload}")

    def process_next_in_queue(self, robot_id):
        if not self.robot_started.get(robot_id):
            print(f"Robot {robot_id} has not started yet.")
            return
        if self.robot_states.get(robot_id) != "IDLE":
            print(f"Robot {robot_id} is not IDLE. Current state: {self.robot_states.get(robot_id)}")
            return
        start_node = self.robot_nodes.get(robot_id)
        if start_node is None:
            print(f"Cannot process queue for robot {robot_id} because its current node is unknown.")
            return
        queue = self.robot_queues[robot_id]
        home = self.fleet_manager.robot_home.get(robot_id)

        while queue:
            goal = queue.popleft()
            if goal == start_node:
                print(f"Robot {robot_id} is already at the goal node {goal}. Skipping.")
                continue
            if self.assign_route(robot_id, start_node, goal):
                print(f"Assigned route to robot {robot_id} from {start_node} to {goal}.")
                return
            else:
                print(f"Failed to assign route for robot {robot_id} from {start_node} to {goal}. Re-queuing the goal.")
                queue.appendleft(goal)  # Re-queue the goal
                other = self.deadlocked_with(robot_id, start_node, goal)
                if home is not None and start_node != home and other is not None:
                    # Two robots each wait for the node the other stands on (e.g. D2 <-> D4): neither can ever move.
                    # This robot makes way by driving home; its goal stays first in the queue for when it gets there.
                    print(f"Deadlock: robot {robot_id} at {start_node} and the robot at {goal} wait for each other. "
                          f"Robot {robot_id} makes way by returning to home node {home}.")
                    if self.assign_route(robot_id, start_node, home):
                        self.process_next_in_queue(other)  # Its goal is free now, so it doesn't have to wait for the next tick
                return
        if home is not None and start_node != home:
            print(f"Robot {robot_id} has no more goals. Returning to home node {home}.")
            if self.assign_route(robot_id, start_node, home):
                print(f"Assigned route to robot {robot_id} from {start_node} to home node {home}.")
            return
        self.robot_started[robot_id] = False
        print(f"Robot {robot_id} has completed all tasks and returned home. Marking as not started.")

    def deadlocked_with(self, robot_id, start_node, goal):
        """The robot this one is deadlocked with: an idle robot holding this robot's goal whose own next goal is the node
        this robot stands on. None if there's no such robot."""
        other = self.fleet_manager.shared_timetable.get(permanent_node_key(goal))
        if other is None or other == robot_id or self.robot_states.get(other) != "IDLE":
            return None
        other_queue = self.robot_queues.get(other)
        return other if other_queue and other_queue[0] == start_node else None

    def publish_route(self, robot_id, path):
        route_id = self.fleet_manager.route_ids.get(robot_id)
        topic = f"fleet/robots/{robot_id}/route"
        published_path = self.fleet_manager.compress_route(path)
        route_json = json.dumps({"path": published_path, "route_id": route_id})
        self.client.publish(topic, route_json)
        self.robot_states[robot_id] = "MOVING"
        print(f"Published route to robot {robot_id} on topic {topic}: {route_json}")

    def assign_route(self, robot_id, start_node, goal_node):
        self.fleet_manager.cleanup_past_reservations(self.current_time)
        route = self.fleet_manager.request_route(robot_id, start_node, goal_node, self.current_time)
        if not route:
            print(f"No available route for robot {robot_id} from {start_node} to {goal_node}.")
            return False
        
        print(f"Assigning route to robot {robot_id} from {start_node} to {goal_node}: {route}")
        self.publish_route(robot_id, route)
        return True
    
    def handle_robot_error(self, robot_id, last_known_node, expected_node):
        print(f"Error occurred for robot {robot_id}: last known node {last_known_node}, expected node {expected_node}")
        self.robot_states[robot_id] = "ERROR"
        if last_known_node is not None:
            self.robot_nodes[robot_id] = last_known_node
        self.robot_queues[robot_id].clear()
        self.robot_started[robot_id] = False
        self.node_requests = [r for r in self.node_requests if r[0] != robot_id]  # It keeps holding the nodes it's stuck on
        print(f"Robot {robot_id} has encountered an error and is now marked as not started.")
        self.fleet_manager.block_nodes(robot_id, [last_known_node, expected_node])

    def reset_robot(self, robot_id, confirmed_node):
        with self.lock:
            self.fleet_manager.remove_reservations(robot_id)
            self.fleet_manager.active_paths.pop(robot_id, None)
            self.fleet_manager.register_robot(robot_id, confirmed_node)
            self.release_robot_nodes(robot_id)
            self.robot_reached_node(robot_id, confirmed_node)
            self.grant_waiting_requests()
            self.robot_nodes[robot_id] = confirmed_node
            self.robot_states[robot_id] = "IDLE"
            print(f"Robot {robot_id} has been reset to IDLE state and its queue cleared.")

    def return_home(self, robot_id):
        state = self.robot_states.get(robot_id)
        if state == "ERROR":
            print(f"Robot {robot_id} is in ERROR state. Cannot return home.")
            return
        self.robot_queues[robot_id].clear()
        self.robot_started[robot_id] = True

        if state == "IDLE":
            self.process_next_in_queue(robot_id)
            return

        self.fleet_manager.cleanup_past_reservations(self.current_time)
        route = self.fleet_manager.return_home(robot_id, self.current_time)
        if route is None:
            print(f"Robot {robot_id} could not find a path back to home.")
            return
        self.pending_switch[robot_id] = route[0][0]  # Store the first node of the new route as the switch node
        self.publish_route(robot_id, route)
        

    def start(self):
        self.client.connect(MQTT_BROKER, MQTT_PORT, 60)
        self.client.loop_start()

        try:
            while True:
                time.sleep(1)
                with self.lock:
                    self.current_time += 1
                    self.fleet_manager.cleanup_past_reservations(self.current_time)
                    for rid in list(self.robot_queues):
                        if self.robot_states.get(rid) == "IDLE":
                            self.process_next_in_queue(rid)
                print(f"Current time: {self.current_time}")
        except KeyboardInterrupt:
            print("Shutting down...")
            self.client.loop_stop()
            self.client.disconnect()
if __name__ == "__main__":
    server = FleetServer()
    server.start()