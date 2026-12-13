import os
import sys

# Add the root of the project (one level up from 'simulator') to Python path
sys.path.append(
    os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
)
from pathfinding.pathfinding import a_star_search, edge_key, permanent_node_key, NODE_BUFFER

class FleetManager:
    def __init__(self, adjacency_list, node_coordinates, step_cost, turn_cost, time_cost):
        self.adjacency_list = adjacency_list
        self.node_coordinates = node_coordinates
        self.step_cost = step_cost
        self.turn_cost = turn_cost
        self.time_cost = time_cost
        self.shared_timetable = {}  # Shared timetable for all robots
        self.active_paths = {}  # Store active paths for each robot
        self.robot_home = {}  # Store home nodes for each robot
        self.route_ids = {}  # Store route IDs for each robot
    def register_robot(self, robot_id, node):
        self.robot_home.setdefault(robot_id, node)  # Set the home node for the robot
        self.shared_timetable[permanent_node_key(node)] = robot_id  # Reserve the home node in the timetable

    
    def request_route(self, robot_id, start_node, goal_node, start_time, start_direction=None):
        old_path = self.active_paths.get(robot_id)
        old_reservations = {k: v for k, v in self.shared_timetable.items() if v == robot_id}
        self.remove_reservations(robot_id)  # Remove old reservations before calculating new path

        path = a_star_search(
            self.adjacency_list,
            self.node_coordinates,
            start_node,
            goal_node,
            step_cost=self.step_cost,
            turn_cost=self.turn_cost,
            timetable=self.shared_timetable,
            start_time=start_time,
            start_direction=start_direction,
            time_cost=self.time_cost
        )# perform a modified A* search to find a path

        if path is None: # if no path is found restore the old reservations and return None
            self.shared_timetable.update(old_reservations)  # Restore the old reservations
            if old_path is not None:
                self.active_paths[robot_id] = old_path  # Restore the old path
            else:
                self.shared_timetable[permanent_node_key(start_node)] = robot_id  # Ensure the start node is reserved for the robot
            print(f"Robot {robot_id} could not find a path from {start_node} to {goal_node}.")
            return None

        self.active_paths[robot_id] = path #store the new path for the robot
        self.update_timetable(robot_id, path)
        self.route_ids[robot_id] = self.route_ids.get(robot_id, 0) + 1
        return path
    
    def expected_node(self, robot_id, current_time):
        path = self.active_paths.get(robot_id)
        if not path:
            return None  # No active path for this robot
        current = None

        for node, _, time in path:
            if time <= current_time:
                current = node
            else:
                break
        return current  # If current_time is beyond the last time in the path, return the last node

    @staticmethod #Static method to get the time from a key in the timetable
    def _key_time(key):
        if key[0] ==  'permanent_node':
            return None
        return key[4] if key[0] == 'edge' else key[1]  # Get the time from the key (for an edge: when the robot leaves it)

    @staticmethod
    def is_delivery(node):
        return str(node).startswith("D")

    def compress_route(self, route):
        """Removes delivery nodes from the route, so they can be driven over without stopping, but keeps the time information for the next node."""
        if len(route) < 2:
            return route  # No compression needed for routes with less than 2 nodes
        out = [route[0]]  # Start with the first node
        for i in range(1, len(route) - 1):
            node, direction, _ = route[i]
            straight_through = direction == route[i + 1][1]
            if self.is_delivery(node) and straight_through:
                continue  # Skip this node if it's a delivery node and the robot is going straight through
            out.append(route[i])  # Keep this node
        out.append(route[-1])  # Always keep the last node
        return out

    def next_node_info(self, robot_id, current_time):
        """returs the next node and the time when the robot is expected to be there, based on the active path."""
        path = self.active_paths.get(robot_id)
        if not path:
            return None, None, None  # No active path for this robot

        for i, (node, direction, time) in enumerate(path):
            if time > current_time and (i == 0 or path[i-1][2] <= current_time) and not self.is_delivery(node):
                return node, direction, time  # Return the next node and its expected time
        return None, None, None  # If current_time is beyond the last time in the path, return None

    def update_timetable(self, robot_id, path):
        # Update the shared timetable with the robot's path
        for node, _, time in path:
            self.shared_timetable[(node, time)] = robot_id  # Mark the edge as occupied by this robot
        for current_state, next_state in zip(path, path[1:]):
            current_node, _, current_time = current_state
            next_node, _, next_time = next_state
            if current_node == next_node:
                continue  # Skip if the robot stays in the same node

            self.shared_timetable[edge_key(current_node, next_node, current_time, next_time)] = robot_id  # The whole drive, works with decimal times

        final_node, _, _ = path[-1]
        self.shared_timetable[permanent_node_key(final_node)] = robot_id

    def remove_reservations(self, robot_id):
        #Remove all reservations made by the robot from the shared timetable, before new path is calculated. To avoid conflicts with old path.
        for key, owner in list(self.shared_timetable.items()):
            if owner == robot_id:
                del self.shared_timetable[key]

    def reset_timetable(self):
        self.shared_timetable.clear()
        self.active_paths.clear()

    def cleanup_past_reservations(self, current_time):
        # Remove reservations that are in the past
        for key in list(self.shared_timetable.keys()):
            t = self._key_time(key)
            if t is not None and t + NODE_BUFFER < current_time:# remove reservations once they and their buffer are in the past
                del self.shared_timetable[key]

    def return_home(self, robot_id, current_time):
        home_node = self.robot_home.get(robot_id)
        if home_node is None:
            print(f"No home node registered for robot {robot_id}.")
            return None
    
        info = self.next_node_info(robot_id, current_time)
        if info is None:
            start_node = self.expected_node(robot_id, current_time)
            if start_node is None or start_node == home_node:
                print(f"Robot {robot_id} is already at home node {home_node}.")
                return None



        switch_node, heading, switch_time = info
        if switch_node is None:
            current_node = self.expected_node(robot_id, current_time)
            if current_node is None or current_node == home_node:
                print(f"Robot {robot_id} is already at home node {home_node}.")
                return None
        if switch_node == home_node:
            return None  # Robot is already at home

        old_path = self.active_paths.get(robot_id)
        old_route_id = self.route_ids.get(robot_id)
        saved = {k: v for k, v in self.shared_timetable.items() if v == robot_id}
        path = self.request_route(robot_id, switch_node, home_node, switch_time, start_direction=heading)

        if path is None:
            self.remove_reservations(robot_id)
            self.shared_timetable.update(saved)  # Restore the old reservations
            self.active_paths[robot_id] = old_path  # Restore the old path
            self.route_ids[robot_id] = old_route_id  # Restore the old route ID
            print(f"Robot {robot_id} could not find a path from {switch_node} to home node {home_node}. Restoring previous path.")
            return None

        for key, owner in saved.items():
            t = self._key_time(key)
            if t is not None and t < switch_time:
                self.shared_timetable[key] = owner  # Restore the old reservations that are still valid
        self.active_paths[robot_id] = [s for s in old_path if s[2] < switch_time] + path  # Combine the old path up to switch_time with the new path        
        return path

    def replan_around(self, robot_id, start_node, goal_node, start_time, avoid_robot, avoid_node, start_direction=None):
        """Replan a path for `robot_id` from `start_node` to `goal_node`, avoiding `avoid_robot` at `avoid_node`. This is used to resolve deadlocks."""
        timetable = {k: v for k, v in self.shared_timetable.items() if v not in (robot_id, avoid_robot)}
        timetable[permanent_node_key(avoid_node)] = avoid_robot
        for key, owner in self.shared_timetable.items():
            if owner == avoid_robot and key[0] == "permanent_node":
                timetable[key] = owner  # Its goal stays taken
        path = a_star_search(
            self.adjacency_list, self.node_coordinates, start_node, goal_node,
            step_cost=self.step_cost, turn_cost=self.turn_cost, timetable=timetable,
            start_time=start_time, start_direction=start_direction, time_cost=self.time_cost,
        )
        if path is None:
            return None
        self.remove_reservations(robot_id)
        self.active_paths[robot_id] = path
        self.update_timetable(robot_id, path)
        self.route_ids[robot_id] = self.route_ids.get(robot_id, 0) + 1
        return path

    def block_nodes(self, robot_id, nodes):
        # Block the specified nodes for the robot in the shared timetable
        self.remove_reservations(robot_id)  # Remove any existing reservations for this robot
        self.active_paths.pop(robot_id, None)  # Remove the active path for this robot
        for node in nodes:
            if node is not None:
                self.shared_timetable[permanent_node_key(node)] = robot_id  # Block the node for this robot

                