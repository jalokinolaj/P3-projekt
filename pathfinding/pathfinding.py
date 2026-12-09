import heapq
MAX_HORIZON = 200 #Timeunit horizon for pathfinding, bigger than the furthest path + spare time.


def heuristic(current_node, goal_node, node_coordinates):

    node = current_node[0] if isinstance(current_node, tuple) else current_node  # Extract the node from the tuple
    goal = goal_node[0] if isinstance(goal_node, tuple) else goal_node  # Extract the goal node from the tuple
    r1, c1 = node_coordinates[node]
    r2, c2 = node_coordinates[goal]
    h = abs(r1 - r2) + abs(c1 - c2)  # Manhattan distance
    return h


def reconstruct_path(came_from, current_state):
    total_path = [current_state]
    while current_state in came_from:
        current_state = came_from[current_state]
        total_path.append(current_state)
    return total_path[::-1]  # Return reversed path

def pure_distance(path, adjacency_list):
    """Return the physical distance of a path without turn penalties."""
    distance = 0

    for current, next_node in zip(path, path[1:]):
        current_node = current[0] if isinstance(current, tuple) else current
        next_node = next_node[0] if isinstance(next_node, tuple) else next_node

        try:
            distance += adjacency_list[current_node][next_node]["cost"]
        except KeyError as error:
            raise ValueError(
                f"Path contains an invalid edge: {current_node!r} -> {next_node!r}"
            ) from error

    return distance


NODE_BUFFER = 2.0  # Seconds before and after a robot's planned time on a node during which no other robot may be planned there.
                   # The robots don't keep exactly to the plan: a turn plus straightening takes 0.5-2 s that the plan doesn't count.


def edge_key(from_node, to_node, start_time, end_time):
    """Reservation of an edge from start_time to end_time (times can be decimals, e.g. 2.9 s)."""
    return ("edge", from_node, to_node, start_time, end_time)


def permanent_node_key(node):
    return ("permanent_node", node)


def index_timetable(timetable):
    """Group the timetable's reservations per node and per edge, so A* doesn't scan the whole timetable at every step."""
    node_times = {}   # node -> planned times
    edge_spans = {}   # (from_node, to_node) -> [(start_time, end_time), ...]
    permanent = set()
    for key in timetable:
        if key[0] == "permanent_node":
            permanent.add(key[1])
        elif key[0] == "edge":
            edge_spans.setdefault((key[1], key[2]), []).append((key[3], key[4]))
        else:
            node_times.setdefault(key[0], []).append(key[1])
    return node_times, edge_spans, permanent


def node_is_occupied(timetable, node, time, index=None):
    """Return whether a node is taken at `time`: permanently, or by a robot planned there less than NODE_BUFFER seconds before or after."""
    node_times, _, permanent = index if index is not None else index_timetable(timetable)
    if node in permanent:
        return True
    return any(abs(planned - time) < NODE_BUFFER for planned in node_times.get(node, ()))


def edge_is_occupied(timetable, from_node, to_node, start_time, end_time, index=None):
    """Return whether a robot is planned on this edge, in either direction, at any moment between start_time and end_time."""
    _, edge_spans, _ = index if index is not None else index_timetable(timetable)
    for span in edge_spans.get((from_node, to_node), []) + edge_spans.get((to_node, from_node), []):
        if span[0] < end_time and start_time < span[1]:
            return True
    return False


def a_star_search(adjacency_list, node_coordinates, start_node, goal_node, step_cost, turn_cost, timetable, start_time, time_cost, start_direction=None):
    index = index_timetable(timetable)  # The timetable doesn't change during one search
    if node_is_occupied(timetable, start_node, start_time, index):
        return None
    if start_node != goal_node and permanent_node_key(goal_node) in timetable:
        return None

    start_state = (start_node, start_direction, start_time)  # (node, direction, time)
    openSet = []
    
    h_start = heuristic(start_state, goal_node, node_coordinates)#Heuristic for the start node, used to prioritize nodes in the open set

    counter = 0  # Initialize a counter to break ties in the priority queue
    heapq.heappush(openSet, (h_start, counter, start_state))  # Push a tuple of (priority, counter, state)

    came_from = {}

    gScore = {start_state: 0}#G score is the cost from start to the current node, initialized to 0 for the start node
    fScore = {start_state: h_start}#F score is the estimated total cost from start to goal through the current node, initialized to heuristic for the start node

    open_set_states = {start_state}  # Keep track of states in the open set for quick membership testing

    while openSet:
        _, _, current_state = heapq.heappop(openSet)
        open_set_states.discard(current_state)

        node_id, current_direction, current_time = current_state

        if node_id == goal_node:
            return reconstruct_path(came_from, current_state)

        if current_time - start_time > MAX_HORIZON:
                    continue

        next_time_wait = current_time + time_cost
        wait_state = (node_id, current_direction, next_time_wait)

        if not node_is_occupied(timetable, node_id, next_time_wait, index):
            tentative_gScore = gScore[current_state] + time_cost  # Cost for waiting
            if tentative_gScore < gScore.get(wait_state, float('inf')):
                came_from[wait_state] = current_state
                gScore[wait_state] = tentative_gScore
                fScore[wait_state] = gScore[wait_state] + heuristic(wait_state, goal_node, node_coordinates)

                if wait_state not in open_set_states:
                    counter += 1
                    heapq.heappush(openSet, (fScore[wait_state], counter, wait_state))
                    open_set_states.add(wait_state)




        for neighbor_node, edge_data in adjacency_list[node_id].items():# Iterate over the neighbors of the current node
            neighbor_dir = edge_data["direction"]
            edge_cost = edge_data["cost"]

            next_time_move = current_time + edge_cost
            neighbor_state = (neighbor_node, neighbor_dir, next_time_move)#Check if the edge is blocked in the timetable for any time step between current_time and next_time_move

            if edge_is_occupied(timetable, node_id, neighbor_node, current_time, next_time_move, index):
                continue  # Prevent same-direction and head-on edge collisions.

            if node_is_occupied(timetable, neighbor_node, next_time_move, index):
                continue  # Skip this neighbor if it's not available at the next time step
            tentative_gScore = gScore[current_state] + edge_cost  # Same cost for moving to the neighbor

            if current_direction is not None and current_direction != neighbor_dir:
                tentative_gScore += turn_cost  # Add turn cost if changing direction

            if tentative_gScore < gScore.get(neighbor_state, float('inf')):
                came_from[neighbor_state] = current_state
                gScore[neighbor_state] = tentative_gScore
                fScore[neighbor_state] = gScore[neighbor_state] + heuristic(neighbor_state, goal_node, node_coordinates)

                if neighbor_state not in open_set_states:
                    counter += 1# Increment the counter to break ties, so that the order of insertion is preserved for states with the same fScore
                    heapq.heappush(openSet, (fScore[neighbor_state], counter, neighbor_state))# Push a tuple of (priority, counter, state) to break ties
                    open_set_states.add(neighbor_state)

    return None  # Return None if no path is found