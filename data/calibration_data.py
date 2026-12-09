import logging

# Motor calibration per robot. The robot's name (ROBOT_ID in its config.py) picks its entry here.
# An entry only needs the values that differ from "default"; missing values are taken from "default".
# To add a robot, see "Adding a new robot" in README.md.
ROBOT_CALIBRATIONS = {
    "default": {
        "left_motor_alpha":1.0,
        "right_motor_alpha":1.0,
        "left_motor_beta":0.0,
        "right_motor_beta":0.0,
        "turn_left_duration": 0.236,
        "turn_left_speed": 0.3,
        "turn_right_duration": 0.233,
        "turn_right_speed": 0.3,
        "standard_voltage": 12.0
    },
    #Works alright tested on 1 meter little error near end(black)
    "robot_1": {
        "left_motor_alpha": 1.0495,
        "right_motor_alpha": 0.955,
        "left_motor_beta": 0.0,
        "right_motor_beta": 0.0,
        # Turns vary +-5-10 deg from run to run; these are centered on the LiDAR measurements of 9 Dec 2026
        # (left 0.236 s -> ~87 deg, 0.244 s -> ~80-84 deg; right 0.233 s -> ~99.5 deg, 0.211 s -> ~73-79 deg).
        # The straightening after each turn and the steering remove what's left.
        "turn_left_duration": 0.236,
        "turn_left_speed": 0.3,
        "turn_right_duration": 0.224,
        "turn_right_speed": 0.3,
        "standard_voltage": 12.0
    },
    # Robot 2 drives straight and turns well enough with the default values (tested 8-9 Dec 2026)
    "robot_2": {},
}


def get_robot_calibration(robot_id="default"):
    """Calibration for a robot: its own entry on top of "default". Upper/lower case doesn't matter.

    An unknown name logs a warning instead of silently driving with the default values
    (robot 1 once ran as "Robot_1" and never got its own calibration).
    """
    base = ROBOT_CALIBRATIONS["default"].copy()
    entries = {name.lower(): values for name, values in ROBOT_CALIBRATIONS.items()}
    key = str(robot_id).lower()
    if key not in entries:
        logging.warning(
            "No calibration entry for robot %r in data/calibration_data.py; using the default values. "
            "Known robots: %s", robot_id, ", ".join(n for n in ROBOT_CALIBRATIONS if n != "default"))
    base.update(entries.get(key, {}))
    return base
