import json
import logging
import signal
import time
import paho.mqtt.client as mqtt
import threading

from robot.motion import RobotMotion
from robot.vision import VisionSystem
from robot.utils import get_voltage
from robot.navigation import RobotNavigation
from Lidar.ld06_scan import LiDAR_Scan
from config import *


class RobotClient:
    def __init__(self, robot_id, start_node, start_direction="NORTH", home_direction="NORTH"):
        """robot_id, start_node, start_direction and home_direction come from this robot's config.py."""
        self.robot_id = robot_id
        self.state = "IDLE"
        self.current_route = []
        self.current_node = start_node
        self.stop_event = threading.Event()
        self.last_sent_tag = None  # Track the last sent AprilTag to avoid duplicates
        self.last_sent_node = None  # Track the last sent node to avoid duplicates
        self.motion = RobotMotion(robot_id=robot_id)
        self.vision = VisionSystem()
        self.lidar_scan = LiDAR_Scan()
        self.busy = False  # Flag to indicate if the robot is currently busy navigating a route
        self.permission = threading.Event()  # Set when the server says the robot may drive into self.requested_node
        self.requested_node = None
        self.wait_cancelled = False  # Set when a new route arrives while the robot waits for permission
        self.navigation = RobotNavigation(
            robot_id,
            self.vision,
            self.motion,
            lidar_scan=self.lidar_scan,
            on_node_arrived=self.on_node_arrived,
            on_error=self.on_error,
            start_direction=start_direction,
            home_direction=home_direction,
            request_node=self.request_node,
        )
        self.navigation.home_node = start_node  # Routes ending at the start node stop on its intersection and turn to face home_direction
        self.voltage = get_voltage()
        # Bruger VERSION2 for at undgå deprecation warning
        '''self.client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=f"Robot_{robot_id}"
        )'''
        self.client = mqtt.Client(client_id=f"Robot_{robot_id}")
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.route_lock = threading.Lock()  # Lock for synchronizing access to the current route
        self.busy = False  # Flag to indicate if the robot is currently busy navigating a route

    def run(self):
        self.connect()
        self.send_status(state="IDLE", node=self.current_node)  # Initial status message

        try:
            while not self.stop_event.is_set():
                current_tag = self.vision.get_latest_tag()
                

                if current_tag is not None:
                    if self.busy or self.state == "ERROR":
                        self.last_sent_tag = current_tag      # seen while driving: never send it later
                    
                    elif current_tag != self.last_sent_tag:  # Only send if the tag is different from the last sent
                        node = TAG_TO_NODE.get(str(current_tag))
                        print(f"Valid tag received: {current_tag} node: {node}")

                        if node is not None:
                            logging.info("Robot %s detected AprilTag ID: %s, sending to server.", self.robot_id, current_tag)
                            self.send_destination(node=node)

                        else:
                            logging.warning("Robot %s detected unknown AprilTag ID: %s", self.robot_id, current_tag)
                            
                        self.last_sent_tag = current_tag # Mark as sent to avoid re-sending

                else:
                    logging.debug("Robot %s did not detect any AprilTag.", self.robot_id)
                    pass

                time.sleep(0.1)  # Prevent busy waiting
        finally:
            self.disconnect()
                

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code == 0:
            print(f"Robot {self.robot_id} connected successfully to MQTT broker!")
            client.subscribe(f"fleet/robots/{self.robot_id}/route")
            client.subscribe(f"fleet/robots/{self.robot_id}/command")
            client.subscribe(f"fleet/robots/{self.robot_id}/grant")
        else:
            print(f"Failed to connect, return code {reason_code}")

    def on_message(self, client, userdata, msg):
        topic = msg.topic
        try:
            payload = json.loads(msg.payload.decode())
        except json.JSONDecodeError:
            logging.error("Robot %s received invalid JSON on topic %s: %s", self.robot_id, topic, msg.payload)
            return
        if "grant" in topic:
            if payload.get("node") == self.requested_node:
                logging.info("Robot %s may drive into %s.", self.robot_id, self.requested_node)
                self.permission.set()
            return
        if "route" in topic:
            path = payload.get("path")
            route_id = payload.get("route_id")  # Get the route ID from the payload
            logging.info("\n[RECEIVED FROM SERVER] Robot %s received route: %s", self.robot_id, path)
            with self.route_lock:
                if self.navigation.current_state == "ERROR":
                    logging.warning("Robot %s is in ERROR state. Ignoring new route.", self.robot_id)
                    error_state = True
                elif self.busy:
                    self.navigation.on_new_route(path, route_id)  # Pass the new route to the navigation system
                    self.wait_cancelled = True  # If it's waiting for permission, stop waiting and take the new route
                    self.permission.set()
                    return
                else:
                    self.busy = True
                    error_state = False
            if error_state:
                self.send_status(state="ERROR", node=self.current_node)
                return
            self.last_sent_node = None  # Reset last sent node when a new route is received
            self.send_status(state="MOVING", node=self.current_node)
            threading.Thread(target=self.run_navigation, args=(path,), daemon=True).start()
                
            
        

        elif "command" in topic and payload.get("action") == "SHUTDOWN" or payload.get("action") == "RESET":
            logging.info("Robot %s is shutting down.", self.robot_id)
            logging.info("\n[RECEIVED FROM SERVER] Robot %s received shutdown command.", self.robot_id)
            self.stop_event.set()
            logging.info("Robot %s is shutting down.", self.robot_id)

    def run_navigation(self, path):
        try:
            self.lidar_scan.start()  # Start the LIDAR scanning
            self.navigation.start_obstacle_watcher()  # Reset the obstacle stop for this route
            self.navigation.navigate_route(path)
        except Exception:
            logging.exception("Robot %s navigation crashed", self.robot_id)
            self.navigation.handle_navigation_error(self.navigation.current_node)
        finally:
            self.navigation.stop_obstacle_watcher()
            self.lidar_scan.close()  # Stop the LIDAR scanning
            with self.route_lock:
                pending_route = self.navigation.replacement_route
                if pending_route is not None and self.navigation.current_state != "ERROR":
                    self.navigation.replacement_route = None  # Clear the replacement route after taking it
                else:
                    pending_route = None
                    self.navigation.replacement_route = None  # Clear the replacement route after taking it
                    self.busy = False  # Mark the robot as not busy after completing the route
            self.current_node = self.navigation.current_node
            if pending_route is not None:
                new_route, new_route_id = pending_route
                threading.Thread(target=self.run_navigation, args=(new_route,), daemon=True).start()
                return
            if self.navigation.current_state == "IDLE":
                self.send_status(state="IDLE", node=self.navigation.current_node)

    def on_error(self, last_known_node, expected_node, error_code):
        self.client.publish(f"fleet/robots/{self.robot_id}/error", json.dumps({
            "robot_id": self.robot_id,
            "last_known_node": last_known_node,
            "expected_node": expected_node,
            "error_code": error_code,
        })
        )
        self.send_status(state="ERROR", node=last_known_node)
    
    def on_node_arrived(self, node, is_goal=False, delay=None, route_id=None):  # navigation passes route_id
        if delay is not None:
            logging.warning("Robot %s experienced a delay of %.2f seconds at node %s.", self.robot_id, delay, node)
            logging.info("Robot %s arrived at node %s. Goal: %s", self.robot_id, node, is_goal)
            return
        if node is None:
            logging.warning("Robot %s arrived at an unknown node.", self.robot_id)
            return
        self.current_node = node
        if is_goal:
            return
        self.send_status(state="MOVING", node=node)


    def send_status(self, state, node):
        """Send the robot's status to the MQTT broker."""
        self.voltage = get_voltage()  # Update the voltage reading before sending status
        payload = {
            "robot_id": self.robot_id,
            "state": state,
            "node": node,
            "route_id": self.navigation.route_id,  # Include the current route ID in the status message
            "battery_voltage": round(self.voltage, 2)  # Include battery voltage in the status message
        }
        self.client.publish(f"fleet/robots/{self.robot_id}/status", json.dumps(payload))
        logging.info("->Send status: state=%s, node=%s, battery_voltage=%s", state, node, round(self.voltage, 2))

    def request_node(self, node, timeout):
        """Ask the server whether this robot may drive into `node` and wait for its yes.
        False if none came within `timeout` s, or if a new route arrived while waiting."""
        self.permission.clear()
        self.wait_cancelled = False
        self.requested_node = node
        self.client.publish(f"fleet/robots/{self.robot_id}/request_node", json.dumps({"robot_id": self.robot_id, "node": node}))
        deadline = time.monotonic() + timeout
        while not self.permission.wait(timeout=min(5.0, max(0.0, deadline - time.monotonic()))):
            if time.monotonic() >= deadline or self.stop_event.is_set():
                return False
            logging.info("Robot %s is waiting for permission to drive into %s.", self.robot_id, node)
        if self.wait_cancelled:
            self.wait_cancelled = False
            return False
        return True

    def send_destination(self, node):
        payload = {
            "robot_id": self.robot_id,
            "goal_node": node
        }
        self.client.publish(f"fleet/robots/{self.robot_id}/apriltag", json.dumps(payload))
        print(f"-> Send AprilTag detection: Tag ({node})")
        logging.info("Robot %s sent destination: %s", self.robot_id, node)

    

    def connect(self):
        self.client.connect(MQTT_BROKER, MQTT_PORT, 60)
        self.client.loop_start()
        self.vision.start()
        logging.info("Robot %s connected to the MQTT broker.", self.robot_id)

    def disconnect(self):
        self.vision.stop()
        self.client.loop_stop()
        self.client.disconnect()

    def handle_sigterm(self, signal, frame):
        print(f"Robot {self.robot_id} received SIGTERM. Disconnecting...")
        self.stop_event.set()

if __name__ == "__main__":
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
    )
    # Everything robot-specific comes from this robot's own config.py (see "Adding a new robot" in README.md):
    #   ROBOT_ID        picks its calibration (data/calibration_data.py) and MQTT topics
    #   START_NODE      where it starts and returns home              (default "S0"; robot 1: "S1")
    #   START_DIRECTION which way it faces when placed on START_NODE  (default "NORTH")
    #   HOME_DIRECTION  which way it turns after returning home       (default "NORTH")
    robot = RobotClient(
        ROBOT_ID,
        start_node=globals().get("START_NODE", "S0"),
        start_direction=globals().get("START_DIRECTION", "NORTH"),
        home_direction=globals().get("HOME_DIRECTION", "NORTH"),
    )
    signal.signal(signal.SIGTERM, robot.handle_sigterm)
    robot.run()


