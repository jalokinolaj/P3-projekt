P3-projekt

## Adding a new robot

Everything that makes one robot different from another lives in two places:

| What | Where | Shared in git? |
|---|---|---|
| Name, start node, start and home direction | the robot's own `config.py` | No, each robot keeps its own local changes |
| Motor trim and 90° turn times | `data/calibration_data.py` | Yes, one entry per robot |

### 1. Add a calibration entry

In `data/calibration_data.py`, add an entry named after the robot. It only needs the values
that differ from `"default"`. Start with an empty entry and fill it in after step 3:

```python
"robot_3": {},
```

Names are not case-sensitive (`"Robot_3"` finds `"robot_3"`). A name with no entry logs a
warning and drives with the default values.

### 2. Set the robot's config.py

On the robot, edit `config.py` (inside the container: `jb`, then `nano config.py`):

```python
ROBOT_ID = "robot_3"        # must match the entry in data/calibration_data.py
START_NODE = "S0"           # where it starts and returns home (default "S0")
START_DIRECTION = "NORTH"   # which way it faces when placed on START_NODE (default "NORTH")
HOME_DIRECTION = "NORTH"    # which way it turns after returning home (default "NORTH")
```

Only `ROBOT_ID` is required; leave out any line where the default is right.
The robot ID is also its MQTT name (`fleet/robots/<ROBOT_ID>/...`); the server picks up any ID.

### 3. Calibrate

With the robot on its start node (see `test_movement.py` for the tests):

1. **Straight line:** drive 2 s with equal wheel speeds and no steering. If it curves,
   raise `left_motor_alpha` (curves left) or `right_motor_alpha` (curves right) a few percent.
2. **Turns:** turn 90° left and right a few times. Turns vary ±5–10° from run to run, so aim
   for the average: a longer `turn_left_duration` / `turn_right_duration` turns further.
3. **Drive a short route.** The straightening after each turn and the LiDAR steering remove
   small leftover errors.

### Current robots

| Robot | IP (hotspot) | Start | Notes |
|---|---|---|---|
| `robot_1` | 172.20.10.5 | S1, facing north | Own motor trim and turn times |
| `robot_2` | 172.20.10.6 | S0, facing north | Default calibration |
