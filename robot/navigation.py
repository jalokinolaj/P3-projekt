import time
import logging
import threading    
from typing import Optional, TYPE_CHECKING
from robot.vision import VisionSystem
from Lidar.ld06_scan import LiDAR_Scan


if TYPE_CHECKING:
    from robot.motion import RobotMotion

class RobotNavigation:
    """Class to handle robot navigation using vision and LiDAR."""


    GRACEPERIODDELAY = 3.0  # Grace period in seconds before notifying a delay
    INTERSECTION_THRESHOLD = 350
    OPEN_DISTANCE_THRESHOLD = 800  # Distance threshold in millimeters to consider a side as open
    STEERING_KP = 0.00035  # Motor-speed adjustment per millimeter of sideways wall-distance error (raised from 0.00025 when switching from 45-degree readings, which change ~1.4x more)
    STEERING_KD = 0.0005
    MAX_STEERING_CORRECTION = 0.05  # Max wheel-speed difference is 2x this; 0.025 was too weak to undo a bad starting angle on short segments
    STEERING_MAX_DISTANCE_MM = 350  # Maximum sideways wall distance in millimeters to consider for steering correction
    MAX_WALL_DIST_MM = 350
    TARGET_HALF_WIDTH_MM = 215  # Sideways distance to a wall when centered (corridor measured ~435 mm wide)
    STEERING_DEADBAND_MM = 15
    HEADING_KP = 0.003  # Correction per degree of angle to the shelves (15 degrees -> 0.045, near the max)
    HEADING_DEADBAND_DEG = 1.5  # Ignore angles smaller than this
    LATERAL_MAX_HEADING_DEG = 10  # Only center on the walls when the angle is below this
    ALIGN_TOLERANCE_DEG = 6.0  # After a turn, straighten up until within this angle (one nudge turns ~13 deg, so smaller is unreachable; steering fixes the rest)
    ALIGN_MAX_NUDGES = 4  # Give up straightening after this many small turns
    ALIGN_MIN_NUDGE_S = 0.04  # Shortest / longest single straightening turn in seconds
    ALIGN_MAX_NUDGE_S = 0.15
    HARD_TIMEOUT_FACTOR = 2.5  # Factor to multiply the estimated duration for hard timeout
    DRIVE_SPEED = 0.2  # Default drive speed for the robot
    DEFAULT_STEP_SECONDS = 1.0  # Default duration for each step in seconds
    INTERSECTION_IGNORE_SECONDS = 0.5  # Time to ignore intersection detection after starting to drive
    # Obstacle stop (between intersections): checked on every new LiDAR scan in the driving loop
    # Distances are measured from the LiDAR, which sits 110 mm behind the robot's front (measured on robot 1, 10 Dec 2026).
    # 300 mm = 110 mm nose + ~60 mm braking + ~30 mm between scans + ~100 mm margin -> stops ~10 cm before the object.
    OBSTACLE_DETECTION_MM = 300  # Stop if something straight ahead (+-10 deg) is closer than this
    OBSTACLE_BEYOND_OPENING_MM = 100  # Further than this past an opening seen ahead = the wall across the intersection, not an obstacle
    OBSTACLE_CONFIRM_SCANS = 2  # ...in this many new scans in a row, so one bad reading doesn't stop the robot
    OBSTACLE_CLEARANCE_MM = 400  # Drive on once the way ahead is clear beyond this
    OBSTACLE_MAX_WAIT = 10.0  # Wait this long for the obstacle to go away, then report an error
    OPENING_HOLD_TIME = 0.5  # Time to hold the robot in place when an opening is detected
    REVALIDATE_SCANS = 2
    WALL_CONFIRM_SCANS = 3  # Number of consecutive scans to confirm a wall is present
    OPEN_CONFIRM_SCANS = 4# Number of consecutive scans to confirm an opening is present
    INTERSECTION_CREEP_SECONDS = 0.32  # Fallback: time to creep forward after detecting an intersection if the LiDAR sees no opening (was 0.4; smooth_stop's ramp-down adds ~0.08 s worth of distance)
    INTERSECTION_CREEP_MAX_SECONDS = 0.8  # Never creep longer than this, even if the opening's middle isn't reached
    OPENING_STOP_MARGIN_MM = 70  # Stop when the middle of the intersection is this close ahead. Measured: ~57 mm from decision to standstill, plus half a scan of travel (~14 mm) since the check runs once per scan
    HEADING_MAX_JUMP_DEG = 10  # The robot can't turn more than this between two scans; bigger jumps are measurement errors
    OPENING_ARM_EXTRA_MM = 50  # The opening must first be seen at least this much further ahead than the stop margin
    NODE_PERMISSION_TIMEOUT_S = 60  # Longest wait for the server's yes to drive into the next node before it counts as an error
    HOME_WALL_SAFETY_MM = 300  # Same as OBSTACLE_DETECTION_MM, so on the home leg the wall stop comes before the obstacle stop. Home nodes (S0, S1) have no AprilTag: they stop like at an intersection. Safety fallback: also stop if the wall ahead gets this close (the wall is ~250 mm from S0, so the intersection stop normally comes first)
    GOAL_WALL_STOP_MM = 250  # Keep clear of the wall while leaving room for the robot to brake.
    def __init__(
        self,
        robot_id,
        vision_system: VisionSystem,
        robot_motion: "RobotMotion",
        lidar_scan: Optional[LiDAR_Scan] = None,
        on_node_arrived=None,
        on_error=None,
        start_direction="NORTH",
        home_direction="NORTH",
        request_node=None,
    ):
        """start_direction: which way the robot faces when it's placed on its start node.
        home_direction: which way it turns after a route back to its home node.
        Both come from the robot's config.py (START_DIRECTION / HOME_DIRECTION) via the client.
        request_node(node, timeout): asks the server whether the robot may drive into `node` and waits for the yes.
        Returns False if no yes came within `timeout` seconds, or if a new route arrived meanwhile. None: drive without asking."""
        self.robot_id = robot_id
        self.vision = vision_system
        self.motion = robot_motion

        self.lidar_scan = lidar_scan
        self.on_node_arrived = on_node_arrived
        self.on_error = on_error
        self.request_node = request_node
        self.current_route = None
        self.current_queue = []
        self.pending_routes = []
        self.current_state = "IDLE"  # Track the robot's current state: "IDLE", "MOVING", or "QUEUED"
        self.current_direction = start_direction.upper()  # Track the robot's current direction: "NORTH", "EAST", "SOUTH", or "WEST"
        self.home_direction = home_direction.upper()  # Direction to face after returning to the home node
        self.current_node = None
        self.goal_node = None  # Track the goal node for the current route
        self._prev_error = 0.0
        self.reset_steering_state()
        self.obstacle = threading.Event()#
        self.replacement_route = None  # Track a replacement route if the robot encounters an obstacle
        self.route_id = 0 # Unique ID for each route
        self.last_drive_error = None  # Why the last intersection drive failed: LIDAR_NO_DATA, OBSTACLE_BLOCKING or INTERSECTION_TIMEOUT
        self._obstacle_hits = 0  # New scans in a row with something close ahead
        self._obstacle_scan_time = None  # Timestamp of the last scan counted by the obstacle check
        self.home_node = None  # Start node, set by the client. A route ending here stops like at an intersection (no AprilTag) and then faces home_direction
    
    def start_obstacle_watcher(self):
        """Reset the obstacle check at the start of a route. The check itself runs in the driving loop on every
        new LiDAR scan (_front_blocked), so it reacts as soon as a scan shows something, without a separate thread."""
        self.obstacle.clear()
        self._obstacle_hits = 0
        self._obstacle_scan_time = None

    def stop_obstacle_watcher(self):
        self.obstacle.clear()
        self._obstacle_hits = 0

    def _front_blocked(self, dist, opening_ahead=False):
        """True once something closer than OBSTACLE_DETECTION_MM was straight ahead in OBSTACLE_CONFIRM_SCANS new scans in a row.
        Each scan is only counted once, however often the driving loop asks.

        opening_ahead: the next intersection's opening has been seen ahead on this drive. Then anything further than
        OBSTACLE_BEYOND_OPENING_MM past the opening is the wall across the intersection, not an obstacle."""
        timestamp = dist.get("timestamp")
        if timestamp is not None and timestamp == getattr(self, "_obstacle_scan_time", None):
            return self.obstacle.is_set()
        self._obstacle_scan_time = timestamp
        front = dist.get("front")
        center = dist.get("opening_center")
        if opening_ahead and front is not None and center is not None and front > center + self.OBSTACLE_BEYOND_OPENING_MM:
            front = None  # The far wall of the intersection
        if front is not None and front < self.OBSTACLE_DETECTION_MM:
            self._obstacle_hits = getattr(self, "_obstacle_hits", 0) + 1
            if self._obstacle_hits >= self.OBSTACLE_CONFIRM_SCANS:
                self.obstacle.set()
        else:
            self._obstacle_hits = 0
            if front is None or front > self.OBSTACLE_CLEARANCE_MM:
                self.obstacle.clear()  # Clear ahead again
        return self.obstacle.is_set()

    def on_new_route(self, route, route_id):
        self.replacement_route = (route, route_id)  # Store the replacement route and its ID

    def hold_for_obstacle_clearance(self):
        """Stand still until the way ahead is clear beyond OBSTACLE_CLEARANCE_MM.
        Returns the seconds waited, or None if it didn't clear within OBSTACLE_MAX_WAIT."""
        if not self.obstacle.is_set():
            return 0.0
        self.motion.smooth_stop()
        start_time = time.monotonic()
        while True:
            dist = self.lidar_scan.get_distance() if self.lidar_scan else None
            front = dist.get("front") if dist else None
            if front is not None and front > self.OBSTACLE_CLEARANCE_MM:
                break
            if time.monotonic() - start_time > self.OBSTACLE_MAX_WAIT:
                logging.error("Robot %s: Obstacle did not clear within %.2f seconds.", self.robot_id, self.OBSTACLE_MAX_WAIT)
                return None
            time.sleep(0.1)
        logging.info("Robot %s: the way ahead is clear again, driving on.", self.robot_id)
        self.obstacle.clear()
        self._obstacle_hits = 0
        self.reset_steering_state()
        return time.monotonic() - start_time
        
    def reset_steering_state(self):
        """Reset the steering state for PD control."""
        self._prev_error = 0.0
        self._prev_mode = None  # Which walls were used last time: (left_valid, right_valid)
        self._last_scan_time = None  # Timestamp of the last LiDAR scan used for steering
        self._prev_heading = None  # Last accepted angle to the shelf grid
        self._heading_candidate = None  # A jumped angle waiting for a second scan to confirm it
        self._hold_until = {"left": 0.0, "right": 0.0}
        self._side_good = {"left": False, "right": False}
        self._side_good_count = {"left": 0, "right": 0}

    def _filter_side(self, name, d, now):
        """Filter side distance readings to determine if they are valid for steering correction."""
        valid = d is not None and d <= self.STEERING_MAX_DISTANCE_MM
        if not valid:
            if self._side_good[name]:
                self._hold_until[name] = now + self.OPENING_HOLD_TIME
            self._side_good[name] = False
            self._side_good_count[name] = 0
            return None
        if now < self._hold_until[name]:
            return None
        self._side_good_count[name] += 1
        if self._side_good_count[name] < self.REVALIDATE_SCANS:
            return None
        self._side_good[name] = True
        return d
    
    def navigate_route(self, path, route_id=None):
        """Navigate the robot along the specified path."""
        if route_id is not None:
            self.route_id = route_id  # Update the current route ID if provided
        self.current_route = path
        if not path:
            self.current_route = None
            self.current_state = "IDLE"
            return

        self.current_state = "MOVING"
        self.current_queue = list(path)
        goal_node = path[-1][0]
        self.goal_node = goal_node
        prev_eta = None

        while self.current_queue:
            if self.replacement_route is not None:
                route, route_id = self.replacement_route
                self.replacement_route = None  # Clear the replacement route after taking it
                return self.navigate_route(route, route_id)  # Navigate the replacement route
            step = self.current_queue.pop(0)#The next step of the route
            next_node, target_direction, next_eta = step #Split the step into its components: next node, target direction, and estimated time of arrival
            if next_node is None:
                logging.warning("Robot %s has no next node to navigate to.", self.robot_id)
                continue

            if prev_eta is None:
                self.current_node = next_node
                prev_eta = next_eta
                continue

            if next_node != self.current_node and not self.wait_for_permission(next_node):
                if self.replacement_route is not None:
                    continue  # The server sent a way around the robot we were waiting for; the top of the loop takes it
                self.handle_navigation_error(next_node)
                return

            if target_direction:
                self.turn_to_direction(self.current_direction, target_direction)

            if next_node == self.current_node:
                time.sleep(max(0, next_eta - prev_eta))  # Wait until the next estimated time of arrival
                prev_eta = next_eta
                continue

            duration_estimate = self.DEFAULT_STEP_SECONDS
            if prev_eta is not None and next_eta is not None:
                duration_estimate = max(0, next_eta - prev_eta)

            is_final_goal = len(self.current_queue) == 0
            if is_final_goal and next_node == self.home_node:
                # Going home: there's no AprilTag on the home node, so stop on the intersection like any
                # other node. The wall ahead (home is in a corner) is only a safety stop if that fails.
                found = self.drive_forward_until_intersection_node(
                    next_node=next_node,
                    duration_estimate=duration_estimate,
                    stop_at_front_mm=self.HOME_WALL_SAFETY_MM,
                )
                if not found:
                    self.handle_navigation_error(next_node, error_code=self.last_drive_error or "NAVIGATION_ERROR")
                    return
                self.current_node = next_node
                prev_eta = next_eta
                self.notify_node_arrived(next_node, is_goal=True)
            elif is_final_goal: # If next_node is the final goal node, drive forward until the goal tag is detected
                found, error_code = self.drive_forward_until_goaltag(duration_estimate=duration_estimate)
                if not found:
                    self.handle_navigation_error(next_node, error_code=error_code or "GOAL_TAG_FAILURE")
                    return
                self.notify_node_arrived(next_node, is_goal=True)
                prev_eta = next_eta
            else:# If next_node is not the final goal node, drive forward until an intersection is detected
                found = self.drive_forward_until_intersection_node(next_node=next_node, duration_estimate=duration_estimate)
                if not found:
                    self.handle_navigation_error(next_node, error_code=self.last_drive_error or "NAVIGATION_ERROR")
                    return
                self.current_node = next_node
                prev_eta = next_eta
                self.notify_node_arrived(next_node)#When arriving at an intersection node, notify the client that the robot has arrived at the node
                
        if self.replacement_route is not None:
            route, route_id = self.replacement_route
            self.replacement_route = None  # Clear the replacement route after taking it
            return self.navigate_route(route, route_id)  # Navigate the replacement route

        # Back home: face the same way as when the robot was placed there at the start
        if self.home_node is not None and self.goal_node == self.home_node:
            self.turn_to_direction(self.current_direction, self.home_direction)

        self.current_route = None
        self.current_state = "IDLE"

        


    def turn_to_direction(self, current_direction, target_direction):
        """Turn the robot to face the target direction."""
        directions = ["NORTH", "EAST", "SOUTH", "WEST"]
        current_direction = current_direction.upper()
        target_direction = target_direction.upper()

        try:
            old_index = directions.index(current_direction)# Find the index of the current direction in the list of directions
            new_index = directions.index(target_direction)# Find the index of the target direction in the list of directions
            delta = (new_index - old_index) % 4# Calculate the difference in indices to determine the turn direction and amount

            if delta == 1:
                self.motion.turn_90_right()
            elif delta == 2:
                self.motion.turn_90_right()
                self.motion.turn_90_right()
            elif delta == 3:
                self.motion.turn_90_left()
            if delta != 0:
                self.align_to_grid()  # Timed turns can be ~15 degrees off; straighten up using the LiDAR
        except ValueError as error:
            logging.error(
                "Robot %s encountered an unknown direction: %s",
                self.robot_id,
                error,
            )
        else:
            self.current_direction = target_direction

    def notify_node_arrived(self, node, is_goal=False):
        """Notify the client that the robot has arrived at a node."""
        self.current_node = node
        if self.on_node_arrived is not None:
            self.on_node_arrived(node, is_goal=is_goal, route_id=self.route_id)
        
    def notify_delay(self, delay):
        """Notify the client that the robot has experienced a delay."""
        if self.on_node_arrived is not None:
            self.on_node_arrived(None, delay=delay, route_id=self.route_id)

    def drive_straight_with_lidar(self, left_distance, right_distance, scan_time=None, heading=None):
        """Keep the robot parallel to the shelves (heading) and centered between the walls (PD control).

        heading: robot's angle to the shelf grid in degrees (+ = pointing right), from the LiDAR.
        Steering on the angle is the main term, so the robot can't turn itself far off course.
        The sideways (centering) correction is only used while the robot is nearly straight.
        """
        # The loop runs faster than the LiDAR delivers scans. Only steer on a new scan,
        # otherwise the same reading is counted twice (spiky derivative, false wall confirmation).
        # The motors keep their last command in the meantime.
        if scan_time is not None:
            if scan_time == self._last_scan_time:
                return
            self._last_scan_time = scan_time

        heading = self._plausible_heading(heading)
        now = time.monotonic()
        left_distance = self._filter_side("left", left_distance, now)
        right_distance = self._filter_side("right", right_distance, now)


        left_valid = left_distance is not None
        right_valid = right_distance is not None

        # Angle correction: positive heading (pointing right) -> positive correction (turn left)
        heading_correction = 0.0
        if heading is not None and abs(heading) > self.HEADING_DEADBAND_DEG:
            heading_correction = heading * self.HEADING_KP

        # Only center on the walls while nearly straight; at a larger angle, fix the angle first
        if heading is not None and abs(heading) > self.LATERAL_MAX_HEADING_DEG:
            left_valid = right_valid = False

        # No usable walls: only correct the angle (or drive straight if there is no angle either)
        if not left_valid and not right_valid:
            self._prev_error = 0.0  # Reset the previous error for PD control
            self._prev_mode = (False, False)
            if heading_correction == 0.0:
                self.motion.move_forward(speed=self.DRIVE_SPEED)
                return
            self._apply_correction(heading_correction, heading, left_distance, right_distance)
            return

        # Calculate the distance error based on valid side distances
        if left_valid and right_valid:  
            left_clamped = min(left_distance, self.MAX_WALL_DIST_MM)
            right_clamped = min(right_distance, self.MAX_WALL_DIST_MM)
            distance_error = left_clamped - right_clamped
        elif left_valid and left_distance is not None:
            left_clamped = min(left_distance, self.MAX_WALL_DIST_MM)
            distance_error = left_clamped - self.TARGET_HALF_WIDTH_MM
        elif right_valid and right_distance is not None:
            right_clamped = min(right_distance, self.MAX_WALL_DIST_MM)
            distance_error = self.TARGET_HALF_WIDTH_MM - right_clamped

        # When the set of visible walls changes (e.g. L-R -> L-TARGET_HALF_WIDTH_MM), the error jumps even though
        # the robot didn't move. Start the derivative fresh so it doesn't kick to full correction.
        mode = (left_valid, right_valid)
        if mode != self._prev_mode:
            self._prev_error = distance_error
            self._prev_mode = mode

        # Calculate the error rate (derivative) for PD control
        error_rate = distance_error - self._prev_error
        self._prev_error = distance_error

        if abs(distance_error) <= self.STEERING_DEADBAND_MM and abs(error_rate) < 5:
            lateral_correction = 0.0
        else:
            lateral_correction = (distance_error * self.STEERING_KP) + (error_rate * self.STEERING_KD)

        self._apply_correction(lateral_correction + heading_correction, heading, left_distance, right_distance)

    def _plausible_heading(self, heading):
        """Return the angle, or None if it jumped more than the robot can physically turn in one scan.

        Something that isn't part of the shelf grid (a person, a box, a curved wall) can fool the angle
        measurement for a scan. A jump is only accepted once a second scan agrees with it, so a real
        change (e.g. after the robot was moved) is still picked up one scan later.
        """
        if heading is None:
            return None
        if self._prev_heading is None or abs(heading - self._prev_heading) <= self.HEADING_MAX_JUMP_DEG:
            self._prev_heading = heading
            self._heading_candidate = None
            return heading
        if self._heading_candidate is not None and abs(heading - self._heading_candidate) <= self.HEADING_MAX_JUMP_DEG:
            self._prev_heading = heading
            self._heading_candidate = None
            return heading
        self._heading_candidate = heading
        print(f"Ignoring angle jump {self._prev_heading} -> {heading}")
        return None

    def _apply_correction(self, raw_correction, heading, left_distance, right_distance):
        """Clamp the steering correction and set the wheel speeds (positive = turn left).

        Sign convention for every steering term: positive = turn left (right wheel faster),
        negative = turn right (left wheel faster). E.g. heading +5 (pointing right) or
        L - R > 0 (closer to the right wall) both give a positive correction.
        Steering only speeds up one wheel and never slows the other below DRIVE_SPEED.
        """
        correction = max(-self.MAX_STEERING_CORRECTION, min(self.MAX_STEERING_CORRECTION, raw_correction))
        diff = 2 * correction
        left_speed = self.DRIVE_SPEED + max(0.0, -diff)
        right_speed = self.DRIVE_SPEED + max(0.0, diff)
        self.motion.move_with_speeds(left_speed, right_speed)
        #print(f"H:{heading} L:{left_distance} R:{right_distance} -> left:{left_speed:.3f}, right:{right_speed:.3f}")

    def _fresh_heading(self, settle=0.15, timeout=1.0):
        """Robot's angle to the shelf grid from a scan taken entirely after the robot stopped moving.

        A scan taken while turning is smeared and gives a wrong angle, so wait `settle` seconds
        for the robot to stop, then use the first scan that started after that.
        Returns None if no such scan arrives within `timeout` seconds.
        """
        ready = time.monotonic() + settle
        deadline = ready + timeout
        while time.monotonic() < deadline:
            dist = self.lidar_scan.get_distance()
            # A scan's timestamp is when it finished; one scan takes ~0.1 s
            if dist is not None and dist.get("timestamp") is not None and dist["timestamp"] >= ready + 0.1:
                return dist.get("heading")
            time.sleep(0.02)
        return None

    def align_to_grid(self):
        """Turn in small steps until the robot is parallel to the shelves.

        The 90-degree turns are timed, so they can end up ~15 degrees off. This measures the
        remaining angle with the LiDAR and corrects it, without touching the turn calibration.
        Returns the final angle in degrees, or None if it couldn't be measured.
        """
        if self.lidar_scan is None:
            return None
        heading = None
        boost = 1.0  # Grows if a nudge was too short to move the robot at all
        last_step = None  # How many degrees the last nudge actually turned the robot (differs per robot: ~13 vs ~22)
        # One more measurement than nudges, so the loop always ends on a measurement, never on an unchecked nudge
        for attempt in range(self.ALIGN_MAX_NUDGES + 1):
            previous = heading
            heading = self._fresh_heading()
            if heading is None:
                logging.warning("Robot %s could not measure its angle to align after turning.", self.robot_id)
                return None
            if previous is not None:
                last_step = abs(previous - heading)
            if abs(heading) <= self.ALIGN_TOLERANCE_DEG or attempt == self.ALIGN_MAX_NUDGES:
                break
            # A nudge can't turn less than the last one did. If the angle left is under half of that,
            # another nudge would overshoot further than we are now, so stop and let the steering fix the rest.
            if last_step is not None and last_step >= 0.5 and abs(heading) < last_step / 2:
                break
            # The last nudge didn't change the angle (too short to overcome friction): make the next one longer
            if last_step is not None and last_step < 0.5:
                boost *= 1.5
            # Nudge length from the turn calibration: a 90-degree turn takes turn_*_duration seconds,
            # so N degrees take N * duration / 90, limited to ALIGN_MIN/MAX_NUDGE_S.
            # In practice even the shortest nudge turns ~13 degrees (the robot keeps rotating after the motors stop).
            if heading > 0:  # Pointing right -> turn left
                seconds_per_deg = self.motion.turn_left_duration / 90.0
                duration = min(self.ALIGN_MAX_NUDGE_S, max(self.ALIGN_MIN_NUDGE_S, abs(heading) * seconds_per_deg * boost))
                self.motion.nudge_left(speed=self.motion.turn_left_speed, duration=duration)
            else:  # Pointing left -> turn right
                seconds_per_deg = self.motion.turn_right_duration / 90.0
                duration = min(self.ALIGN_MAX_NUDGE_S, max(self.ALIGN_MIN_NUDGE_S, abs(heading) * seconds_per_deg * boost))
                self.motion.nudge_right(speed=self.motion.turn_right_speed, duration=duration)
        logging.info("Robot %s aligned to the shelves: %.1f degrees off.", self.robot_id, heading)
        print(f"Aligned: heading {heading}")
        return heading

    def drive_forward_until_intersection_node(self, next_node, duration_estimate, stop_at_front_mm=None):
        """Drive to the next node, then publish that arrival.

        stop_at_front_mm: also stop when the wall straight ahead is this close. Used as a safety stop
        for the home node, which is in a corner, in case its intersection isn't detected.
        """
        max_wait = duration_estimate * self.HARD_TIMEOUT_FACTOR+ self.GRACEPERIODDELAY
        start_time = time.monotonic()
        delay_notified = False  # Track whether a delay has been notified
        wall_count = {"left": 0, "right": 0}  # Count of consecutive wall detections
        armed = {"left": False, "right": False}  # Track whether the robot is armed to detect an intersection on each side
        open_count = 0  # Count of consecutive intersection detections
        opening_armed = False  # Set once the next intersection's opening is seen clearly ahead (LiDAR stop)
        elapsed_time = 0.0
        self.last_drive_error = None
        self.reset_steering_state()
        try:
            while True:
                elapsed_time = time.monotonic() - start_time

                dist = self.lidar_scan.get_distance()
                if dist is None:
                    # get_distance() is None only when the newest scan is over 0.5 s old: stop instead of driving blind
                    logging.error("Robot %s: no LiDAR data on the way to %s. Stopping.", self.robot_id, next_node)
                    print(f"No LiDAR data, stopping before {next_node}")
                    self.last_drive_error = "LIDAR_NO_DATA"
                    return False
                else:
                    # Safety wall stop (home node): stop if the wall ahead is this close, even if the intersection wasn't detected
                    if stop_at_front_mm is not None and dist.get("front") is not None and dist["front"] <= stop_at_front_mm:
                        logging.warning("Robot %s: wall ahead at %s mm before %s was detected. Stopping.", self.robot_id, dist["front"], next_node)
                        print(f"Safety stop: wall ahead at {dist['front']} mm, stopping at {next_node}")
                        return True

                    # Obstacle stop: something close straight ahead -> stand still until it's gone (max OBSTACLE_MAX_WAIT)
                    if self._front_blocked(dist, opening_ahead=opening_armed):
                        logging.warning("Robot %s: obstacle %s mm ahead on the way to %s. Waiting.", self.robot_id, dist.get("front"), next_node)
                        print(f"Obstacle {dist.get('front')} mm ahead, waiting for it to go away")
                        waited = self.hold_for_obstacle_clearance()
                        if waited is None:
                            self.last_drive_error = "OBSTACLE_BLOCKING"
                            return False
                        start_time += waited  # The wait doesn't count towards the timeouts
                        continue

                    self.drive_straight_with_lidar(dist["left_wall"], dist["right_wall"], dist.get("timestamp"), dist.get("heading"))

                    if elapsed_time > self.INTERSECTION_IGNORE_SECONDS:
                        # LiDAR stop: the opening of the next intersection is seen ahead well before the
                        # 90-degree check below confirms it, so stop as soon as its middle is close enough.
                        # Only armed once an opening was clearly ahead, so the intersection we just left can't trigger it.
                        center = dist.get("opening_center")
                        if center is not None and center > self.OPENING_STOP_MARGIN_MM + self.OPENING_ARM_EXTRA_MM:
                            opening_armed = True
                        if opening_armed and center is not None and center <= self.OPENING_STOP_MARGIN_MM:
                            logging.info("Robot %s reached the middle of the intersection (LiDAR). Stopping.", self.robot_id)
                            print(f"Middle of intersection: opening center {center} mm ahead, stopping")
                            return True

                        opened = False
                        for side in ["left", "right"]:
                            d = dist[side]
                            if d is None:
                                continue
                            if d < self.INTERSECTION_THRESHOLD:
                                wall_count[side] += 1
                                if wall_count[side] >= self.WALL_CONFIRM_SCANS:
                                    armed[side] = True
                            else:
                                wall_count[side] = 0
                                if armed[side]:
                                    opened = True
                        open_count = open_count + 1 if opened else 0

                        if open_count >= self.OPEN_CONFIRM_SCANS:
                            logging.info("Robot %s detected an intersection. Stopping.", self.robot_id)
                            self.creep_into_intersection()  # Creep forward to get near the midpoint of the intersection before stopping
                            return True  # Indicate that the robot has reached the intersection/node


                    if not delay_notified and elapsed_time > (duration_estimate + self.GRACEPERIODDELAY):
                        self.notify_delay(elapsed_time - duration_estimate)
                        
                        delay_notified = True  # Mark that a delay has been notified
                    if elapsed_time > max_wait:
                        logging.error("Robot %s exceeded maximum wait time of %.2f seconds. Stopping.", self.robot_id, max_wait)
                        self.last_drive_error = "INTERSECTION_TIMEOUT"
                        return False  # Indicate that the goal tag was not detected within the maximum wait time

                    time.sleep(0.05)  # Prevent busy waiting
        finally:
            self.motion.smooth_stop()  # Ramp down so the robot doesn't twist when stopping
            logging.info(
                "Robot %s arrived at node %s. At duration: %.2f seconds.",
                self.robot_id,
                next_node,
                elapsed_time,
            )
    def creep_into_intersection(self):
        """Drive forward until the robot is in the middle of the intersection, still steering.

        The LiDAR sees the shelf corners on both sides of the opening; the robot stops when the middle
        of that opening is OPENING_STOP_MARGIN_MM ahead (the distance it still rolls while stopping).
        A timed creep was battery-dependent and overshot by 5-10 cm. If no opening is visible,
        it falls back to the timed creep (INTERSECTION_CREEP_SECONDS).
        """
        start = time.monotonic()
        while True:
            now = time.monotonic()
            dist = self.lidar_scan.get_distance() if self.lidar_scan else None
            if dist is not None and self._front_blocked(dist, opening_ahead=True):  # Creeping into the intersection we stopped for
                print(f"Obstacle {dist.get('front')} mm ahead, stopping the creep")
                return  # Something in front: stop here; the caller's finally stops the robot
            center = dist.get("opening_center") if dist else None
            if center is not None and center <= self.OPENING_STOP_MARGIN_MM:
                print(f"Middle of intersection: opening center {center} mm ahead, stopping")
                return
            if center is None and now - start >= self.INTERSECTION_CREEP_SECONDS:
                print("No opening visible, stopped after timed creep")
                return
            if now - start >= self.INTERSECTION_CREEP_MAX_SECONDS:
                print("Creep time limit reached, stopping")
                return
            if dist is None:
                self.motion.move_forward(speed=self.DRIVE_SPEED)
            else:
                self.drive_straight_with_lidar(dist["left_wall"], dist["right_wall"], dist.get("timestamp"), dist.get("heading"))
            time.sleep(0.02)

    def run_routes(self):
        while self.pending_routes:
            self.navigate_route(self.pending_routes.pop(0))

    def drive_forward_until_goaltag(self, duration_estimate):
        """Drive to the goal tag, stopping and reporting why if it cannot be reached."""
        self.vision.reset_latest_tag()  # Reset the tag detection state before starting

        start_time = time.monotonic()
        delay_notified = False
        wall_count = {"left": 0, "right": 0}
        armed = {"left": False, "right": False}
        open_count = 0
        opening_armed = False
        self.reset_steering_state()  # Start this segment with fresh steering state, like the intersection drive
        max_wait = duration_estimate * self.HARD_TIMEOUT_FACTOR + self.GRACEPERIODDELAY
        try:
            while True:
                tag = self.vision.get_latest_tag()
                if tag is not None:
                    logging.info("Robot %s detected AprilTag ID: %s. Stopping.", self.robot_id, tag)
                    return True, None
                
                elapsed_time = time.monotonic() - start_time
                
                if self.lidar_scan is None:
                    logging.error("Robot %s cannot check for a wall without LiDAR.", self.robot_id)
                    return False, "LIDAR_UNAVAILABLE"
                dist = self.lidar_scan.get_distance()
                if dist is None:
                    logging.error("Robot %s has no LiDAR scan while approaching the goal.", self.robot_id)
                    return False, "LIDAR_SCAN_UNAVAILABLE" #error code for no LiDAR scan available

                front_distance = dist.get("front")
                if front_distance is not None and front_distance <= self.GOAL_WALL_STOP_MM:
                    logging.warning(
                        "Robot %s detected a wall %s mm ahead before reaching the goal.",
                        self.robot_id,
                        front_distance,
                    )
                    return False, "FRONT_WALL_DETECTED" #error code for wall detected before reaching the goal

                if elapsed_time > self.INTERSECTION_IGNORE_SECONDS:
                    center = dist.get("opening_center")
                    if center is not None and center > self.OPENING_STOP_MARGIN_MM + self.OPENING_ARM_EXTRA_MM:
                        opening_armed = True
                    if opening_armed and center is not None and center <= self.OPENING_STOP_MARGIN_MM:
                        logging.warning(
                            "Robot %s detected an intersection before goal %s.",
                            self.robot_id,
                            self.goal_node,
                        )
                        return False, "INTERSECTION_BEFORE_GOAL" #error code for intersection detected before reaching the goal

                    opened = False
                    for side in ("left", "right"):
                        side_distance = dist.get(side)
                        if side_distance is None:
                            continue
                        if side_distance < self.INTERSECTION_THRESHOLD:
                            wall_count[side] += 1
                            if wall_count[side] >= self.WALL_CONFIRM_SCANS:
                                armed[side] = True
                        else:
                            wall_count[side] = 0
                            if armed[side]:
                                opened = True
                    open_count = open_count + 1 if opened else 0
                    if open_count >= self.OPEN_CONFIRM_SCANS:
                        logging.warning(
                            "Robot %s confirmed an intersection before goal %s.",
                            self.robot_id,
                            self.goal_node,
                        )
                        return False, "INTERSECTION_BEFORE_GOAL"#error code for confirmed intersection detected before reaching the goal

                self.drive_straight_with_lidar(
                    dist["left_wall"],
                    dist["right_wall"],
                    dist.get("timestamp"),
                    dist.get("heading"),
                )
                
                if not delay_notified and elapsed_time > duration_estimate + self.GRACEPERIODDELAY:
                    self.notify_delay(elapsed_time - duration_estimate)
                    self.motion.move_forward(speed=self.DRIVE_SPEED)  # Creep forward slightly to ensure the robot is near the midpoint of the intersection
                    self.vision.reset_latest_tag()  # Reset the latest tag after notifying the delay
                    logging.info("Robot %s notified of a delay.", self.robot_id)
                    delay_notified = True  # Mark that a deglay has been notified

                if elapsed_time > max_wait:
                    logging.error("Robot %s exceeded maximum wait time of %.2f seconds. Stopping.", self.robot_id, max_wait)
                    return False, "GOAL_TAG_TIMEOUT"
                
                time.sleep(0.1)
        finally:
            self.motion.smooth_stop()  # Ramp down so the robot doesn't twist when stopping
            logging.info("Robot %s has stopped.", self.robot_id)


    def wait_for_permission(self, next_node):
        """Wait for permission to enter the next node. If no request_node function is provided, assume permission is granted."""
        if self.request_node is None:
            return True
        if self.request_node(next_node, self.NODE_PERMISSION_TIMEOUT_S):
            return True
        if self.replacement_route is not None:
            logging.info("Robot %s stops waiting for %s: the server sent a new route.", self.robot_id, next_node)
            return False
        logging.error("Robot %s got no permission to drive into %s within %d s.", self.robot_id, next_node, self.NODE_PERMISSION_TIMEOUT_S)
        return False

    def notify_error(self, last_known_node, expected_node, error_code):
        """Notify the client that the robot has encountered an error."""
        if self.on_error is not None:
            self.on_error(last_known_node, expected_node, error_code)
            
    def handle_navigation_error(self, expected_node, error_code="NAVIGATION_ERROR"):
        """Handle navigation errors by notifying the client and stopping the robot."""
        logging.error(
            "Robot %s failed to reach expected node %s (%s). Stopping navigation.",
            self.robot_id,
            expected_node,
            error_code,
        )
        self.motion.stop()
        self.current_queue.clear()  # Clear the current queue to stop further navigation
        self.pending_routes.clear()  # Clear any pending routes
        self.current_route = None  # Clear the current route
        self.current_state = "ERROR"  # Update state to ERROR
        self.replacement_route = None  # Clear any replacement route
        self.notify_error(self.current_node, expected_node, error_code)
  

    def check_for_side_distance(self):
        """Check for side distances using LiDAR readings."""
        if self.lidar_scan is None:
            raise RuntimeError("Navigation requires a LiDAR scanner")
        distances = self.lidar_scan.get_distance()
        if distances is None:
            self.LiDAR_left, self.LiDAR_right = None, None
        else:
            self.LiDAR_left = distances["left"]
            self.LiDAR_right = distances["right"]
        return self.LiDAR_left, self.LiDAR_right

        

    