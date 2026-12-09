import logging
import math
import numpy as np
import struct
from statistics import median
import time
import threading
import serial
# Change this to the sensor's serial port.
SERIAL_PORT = "/dev/ttyUSB0"
BAUD_RATE = 230400
MIN_CONFIDENCE = 150 # The minimum confidence level for a point to be considered valid.
MOUNT_OFFSET = 270 #The offset is because the sensor is mounted not facing forward.


def crc8(data: bytes) -> int:
    """Calculate the CRC-8 used by the LD06 sensor."""
    #Checksum algorithm based on the LD06 datasheet, to check the integrity of the data packets received from the sensor.
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF #Checksum calculation using the polynomial 0x4D, which is standard for CRC-8. The result is masked to 8 bits to ensure it stays within the byte range.
    return crc


def read_packets(ser, min_confidence=MIN_CONFIDENCE):
    """Yield (start_angle, points) for each valid packet."""
    while True:
        # Read a single byte from the serial port
        if ser.read(1) != b"\x54":# Check for the start of a packet
            continue
        if ser.read(1) != b"\x2c":# Check for the second byte of the packet header
            continue

        payload = ser.read(45)# Read the payload of the packet (45 bytes)
        if len(payload) < 45:
            continue

        packet = b"\x54\x2c" + payload# Construct the full packet
        if crc8(packet[:46]) != packet[46]:# Check the CRC-8 checksum of the packet
            continue

        _, start_raw = struct.unpack("<HH", payload[0:4])# Unpack the start angle from the payload
        end_raw = struct.unpack("<H", payload[40:42])[0]# Unpack the end angle from the payload
        start_deg = start_raw / 100.0 #Convert the raw start angle to degrees
        end_deg = end_raw / 100.0
        step = ((end_deg - start_deg) % 360.0) / 11.0 # Calculate the step size between each point in the packet

        points = []
        for index in range(12):# Loop through each of the 12 points in the packet, there are 11 laser readings in each packet.
            offset = 4 + index * 3
            distance, confidence = struct.unpack("<HB", payload[offset:offset + 3])
            if distance > 0 and confidence >= min_confidence:# Only include points with a valid distance and sufficient confidence
                angle = (start_deg + index * step) % 360.0# Calculate the angle for this point based on the start angle and step size
                points.append((angle, distance, confidence))# Add the point to the list

        yield start_deg, points


def read_scans(ser, min_confidence=MIN_CONFIDENCE):
    """Yield one full 360-degree scan (a list of points) at a time."""
    scan = []
    last_start = None
    for start_deg, points in read_packets(ser, min_confidence):# Loop through the packets and accumulate points into a full scan
        if last_start is not None and start_deg < last_start and scan:# If start_deg has wrapped around, new scan.
            yield scan
            scan = []
        scan.extend(points)
        last_start = start_deg


def _angle_difference(angle, target):
    return abs((angle - target + 180) % 360 - 180)# Calculate the difference between two angles, accounting for wrapping around 360 degrees.


def side_distance(
    scan,
    window_degrees=10,
    mount_offset=MOUNT_OFFSET,
    min_confidence=MIN_CONFIDENCE,
):
    """Return (left_mm, right_mm), using median readings around each side."""
    distances_by_side = []
    for target_angle in ((270 + mount_offset) % 360, (90 + mount_offset) % 360):# Calculate the target angles for the left and right sides based on the mount offset
        distances = [
            distance
            for angle, distance, confidence in scan
            if confidence >= min_confidence
            and _angle_difference(angle, target_angle) <= window_degrees
        ]
        distances_by_side.append(int(median(distances)) if distances else None)
    return tuple(distances_by_side)

def diagonal_distance(
    scan,
    window_degrees=10,
    mount_offset=MOUNT_OFFSET,
    min_confidence=MIN_CONFIDENCE,
    ):
        """Return (left_mm, right_mm), using median readings around each diagonal."""
        distances_by_diagonal = []
        for target_angle in ((315 + mount_offset) % 360, (45 + mount_offset) % 360):# Calculate the target angles for the left and right diagonals based on the mount offset
            distances = [
                distance
                for angle, distance, confidence in scan
                if confidence >= min_confidence
                and _angle_difference(angle, target_angle) <= window_degrees
            ]
            distances_by_diagonal.append(int(median(distances)) if distances else None)
        return tuple(distances_by_diagonal) #Return a tuple containing the median distances for the left and right diagonals, or None if no valid readings were found.


# ---------------------------------------------------------------------------
# Wall geometry for steering (used by LiDAR_Scan.get_distance)
#
# The warehouse is a right-angled grid of shelves. Between intersections the corridor
# "walls" are often only short shelf ends (~15 cm) with ~50 cm gaps, so a single beam at
# a fixed angle mostly looks into the gaps. Instead, every scan is turned into points in
# robot coordinates and three things are measured from all of them:
#   1. heading:        the robot's angle to the shelf grid (grid_heading)
#   2. left/right wall: sideways distance to the nearest wall face on each side, measured
#                      after rotating the points by the heading, so a crooked robot still
#                      gets the true distance (scan_geometry / _nearest_face)
#   3. opening_center: where the middle of a side opening (intersection) is along the
#                      corridor, used to stop in the middle of it (_opening_center)
# Coordinates: x = forward, y = sideways (negative = left, positive = right), in mm.
# ---------------------------------------------------------------------------

WALL_X_MIN_MM = -300  # Look at wall points from 30 cm behind...
WALL_X_MAX_MM = 400   # ...to 40 cm ahead of the robot (shelf ends repeat every ~65 cm, so one is always in view)
WALL_Y_MIN_MM = 50    # Ignore points closer than this sideways (the robot itself / noise)
WALL_Y_MAX_MM = 600   # Ignore points further than this sideways
WALL_CLUSTER_MM = 25  # A wall face = at least WALL_MIN_POINTS points within this sideways band
WALL_MIN_POINTS = 4   # Fewer points than this is treated as noise, not a wall
CROSSING_BAND_MM = 30  # Ignore points within this distance (along the corridor) of a wall crossing the path

OPENING_BAND_MM = 200          # Look for shelf corners from the wall line up to this far beyond it
OPENING_X_RANGE_MM = 600       # ...and within this distance ahead of / behind the robot
OPENING_MIN_WIDTH_MM = 250     # A gap in the side wall at least this long counts as an intersection
OPENING_EDGE_POINTS = 3        # Points needed to trust a corner (ignores single stray points)
OPENING_DEFAULT_WALL_MM = 200  # Wall distance to assume on a side where no wall was measured

HEADING_MAX_RANGE_MM = 1200  # Only use points this close to find the robot's angle to the shelf grid
HEADING_BIN_MM = 20          # Histogram bin size used to score how well the points line up with the grid
HEADING_MIN_POINTS = 30      # Too few points -> no angle estimate


def scan_to_xy(scan, mount_offset=MOUNT_OFFSET, min_confidence=MIN_CONFIDENCE, max_range=None):
    """Convert a scan to numpy arrays in robot coordinates (mm).
    x = forward, y = sideways (negative = left, positive = right)."""
    angles, dists = [], []
    for angle, distance, confidence in scan:
        if confidence < min_confidence:
            continue
        if max_range is not None and distance > max_range:
            continue
        angles.append(angle)
        dists.append(distance)
    # The sensor is mounted rotated (MOUNT_OFFSET), so subtract it to get 0 deg = robot's front
    a = np.radians((np.array(angles, dtype=float) - mount_offset) % 360)
    d = np.array(dists, dtype=float)
    return d * np.cos(a), d * np.sin(a)


def _rotate(x, y, heading_deg):
    """Rotate points by heading_deg. Rotating by the robot's measured heading turns robot
    coordinates into grid coordinates (x along the corridor, y across it)."""
    t = math.radians(heading_deg)
    c, s = math.cos(t), math.sin(t)
    return c * x - s * y, s * x + c * y


def _grid_score(x, y, heading_deg):
    """How sharply the points line up in x and y after rotating by heading_deg (higher = better aligned).

    Count the points in 20 mm strips along x and along y. When the rotation matches the grid,
    each wall falls into one or two strips (a few tall bars); at a wrong angle the same points
    spread over many strips. Summing the squared counts rewards tall bars, so it peaks at the
    right angle.
    """
    xr, yr = _rotate(x, y, heading_deg)
    offset = HEADING_MAX_RANGE_MM + HEADING_BIN_MM  # keep bin indices positive
    hx = np.bincount(((xr + offset) // HEADING_BIN_MM).astype(int))
    hy = np.bincount(((yr + offset) // HEADING_BIN_MM).astype(int))
    return int((hx * hx).sum() + (hy * hy).sum())


def grid_heading(x, y):
    """Robot's angle to the shelf grid in degrees, in (-45, 45].

    The shelves form a right-angled grid, so the walls line up best (sharpest histograms of x and y)
    when the points are rotated by the robot's angle. Positive = the robot points to the right
    (clockwise) of the corridor, negative = to the left. Returns None if there are too few points.
    """
    if len(x) < HEADING_MIN_POINTS:
        return None
    # A grid looks the same every 90 degrees, so only -45..45 needs searching.
    # Coarse search in 2-degree steps, then refine in 0.25-degree steps around the best one
    # (about 60 scores instead of 360; ~16 ms per scan on the Jetson).
    coarse = max(range(-44, 46, 2), key=lambda h: _grid_score(x, y, h))
    fine_steps = [coarse + 0.25 * k for k in range(-8, 9)]
    best = max(fine_steps, key=lambda h: _grid_score(x, y, h))
    # The fine search can step just past +-45; wrap back into (-45, 45]
    if best > 45:
        best -= 90
    elif best <= -45:
        best += 90
    return best


def _nearest_face(values):
    """Sideways distance of the nearest group of points that looks like a wall face (sorted input).

    Walk outward from the robot and return the first place where WALL_MIN_POINTS points lie
    within WALL_CLUSTER_MM of each other (a wall face), as the median of that group.
    Single stray points closer to the robot are skipped, and points further back (e.g. the
    sides of shelves running away from the corridor) don't pull the value outward.
    """
    n = len(values)
    for i in range(n - WALL_MIN_POINTS + 1):
        if values[i + WALL_MIN_POINTS - 1] - values[i] <= WALL_CLUSTER_MM:
            j = int(np.searchsorted(values, values[i] + WALL_CLUSTER_MM, side="right"))
            return int(np.median(values[i:j]))
    return None


def _opening_center(x, y, left, right):
    """Position along the corridor (mm, + = ahead of the robot) of the middle of a side opening, or None.

    At an intersection the side walls stop: there's a shelf corner behind the robot and the next
    shelf corner ahead. The middle of that gap is the middle of the intersection. Uses grid-aligned
    points, and averages both sides if both have an opening.
    """
    centers = []
    for sign, wall in ((-1, left), (1, right)):  # sign -1 = left side (negative y), +1 = right side
        ref = wall if wall is not None else OPENING_DEFAULT_WALL_MM
        s = sign * y  # sideways distance on this side, positive
        # Points of the shelves on this side: from just inside the wall line to 20 cm beyond it
        band = (s >= ref - 30) & (s <= ref + OPENING_BAND_MM) & (np.abs(x) <= OPENING_X_RANGE_MM)
        xb = x[band]
        # Nearest shelf points behind and ahead of the robot; the gap between them is the opening
        behind = np.sort(xb[xb < 0])
        ahead = np.sort(xb[xb >= 0])
        if len(behind) < OPENING_EDGE_POINTS or len(ahead) < OPENING_EDGE_POINTS:
            continue
        # Skip the few nearest points on each edge so a single stray point can't fake/close a gap
        behind_edge = behind[-OPENING_EDGE_POINTS]
        ahead_edge = ahead[OPENING_EDGE_POINTS - 1]
        if ahead_edge - behind_edge >= OPENING_MIN_WIDTH_MM:
            centers.append((behind_edge + ahead_edge) / 2.0)
    return int(np.mean(centers)) if centers else None


def scan_geometry(scan, mount_offset=MOUNT_OFFSET, min_confidence=MIN_CONFIDENCE):
    """Return (heading_deg, left_mm, right_mm, opening_center_mm).

    heading_deg: robot's angle to the shelf grid (see grid_heading), or None.
    left_mm / right_mm: sideways distance to the nearest wall face on each side, measured along the
    grid rather than the robot's own axis, so a crooked robot still gets the true distance.
    Short walls (shelf ends) with gaps between them give the same value whatever angle they are seen at.
    opening_center_mm: where the middle of a side opening (intersection) is along the corridor, or None.
    """
    # 1. Points in robot coordinates, and the robot's angle to the shelf grid
    x, y = scan_to_xy(scan, mount_offset, min_confidence, HEADING_MAX_RANGE_MM)
    heading = grid_heading(x, y)
    # 2. Rotate into grid coordinates, so walls are straight lines along x whatever the robot's angle
    if heading is not None:
        x, y = _rotate(x, y, heading)
    # 3. Only points beside the robot (30 cm behind to 40 cm ahead) are candidates for side walls
    in_x = (x >= WALL_X_MIN_MM) & (x <= WALL_X_MAX_MM)
    in_window = in_x & (np.abs(y) >= WALL_Y_MIN_MM) & (np.abs(y) <= WALL_Y_MAX_MM)
    # A point almost straight ahead/behind can't be a side wall: it's a wall crossing the path
    # (e.g. the edge of the grid behind the robot). Ignore everything at that distance along the corridor,
    # otherwise that wall's points just beside the center line look like side walls a few cm away.
    crossing_x = x[in_x & (np.abs(y) < WALL_Y_MIN_MM)]
    if len(crossing_x):
        near_crossing = np.abs(x[:, None] - crossing_x[None, :]).min(axis=1) <= CROSSING_BAND_MM
        in_window &= ~near_crossing
    # 4. Nearest wall face on each side (left points have negative y, so flip the sign)
    left = _nearest_face(np.sort(-y[in_window & (y < 0)]))
    right = _nearest_face(np.sort(y[in_window & (y > 0)]))
    return heading, left, right, _opening_center(x, y, left, right)


def wall_geometry(scan, mount_offset=MOUNT_OFFSET, min_confidence=MIN_CONFIDENCE):
    """Return (heading_deg, left_mm, right_mm); see scan_geometry."""
    heading, left, right, _ = scan_geometry(scan, mount_offset, min_confidence)
    return heading, left, right


def side_wall_offset(scan, mount_offset=MOUNT_OFFSET, min_confidence=MIN_CONFIDENCE):
    """Return (left_mm, right_mm): sideways distance to the nearest wall face on each side."""
    _, left, right = wall_geometry(scan, mount_offset, min_confidence)
    return left, right


def front_distance(
    scan,
    window_degrees=10,
    mount_offset=MOUNT_OFFSET,
    min_confidence=MIN_CONFIDENCE,
):
    """Return the median front distance, or None if there are no readings."""
    target_angle = mount_offset % 360
    distances = [
        distance
        for angle, distance, confidence in scan
        if confidence >= min_confidence
        and _angle_difference(angle, target_angle) <= window_degrees
    ]
    return int(median(distances)) if distances else None


class LiDAR_Scan:
    """Manage the LD06 serial connection and provide scan-reading helpers."""

    def __init__(
        self,
        serial_port=SERIAL_PORT,
        baud_rate=BAUD_RATE,
        min_confidence=MIN_CONFIDENCE,
        mount_offset=MOUNT_OFFSET,
        timeout=1,
    ):
        self.serial_port = serial_port
        self.baud_rate = baud_rate
        self.min_confidence = min_confidence
        self.mount_offset = mount_offset
        self.timeout = timeout
        self.ser = None
        self._scans = None
        self._latest = None
        self._lock = threading.Lock()  # Lock for thread-safe access to the serial port
        self._running = False  # Flag to control the background thread
        self._thread = None  # Background thread for reading scans
        self._latest_time = 0.0  # Timestamp of the latest scan received

    def start(self):
        """Open the serial port and prepare the scan iterator."""
        if self.ser is not None and self.ser.is_open:
            return
        self.ser = serial.Serial(
            self.serial_port,
            baudrate=self.baud_rate,
            timeout=self.timeout,
        )
        self._latest = None
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)# Start a background thread to read scans, daemon=True ensures it won't block program exit
        self._thread.start()  # Start the background thread to read scans

    def _reader(self):
        try:
            for scan in read_scans(self.ser, self.min_confidence):
                if not self._running:
                    break
                with self._lock:
                    self._latest = scan
                    self._latest_time = time.monotonic()  # Record the time when the latest scan was received
        except Exception as e:
            logging.error(f"Error in LiDAR reader thread: {e}")
            with self._lock:
                self._latest = None  # Clear the latest scan on error

    def get_latest_scan(self, wait=0.2, max_age=0.5):
        scan, _ = self._get_latest_scan_with_time(wait, max_age)
        return scan

    def _get_latest_scan_with_time(self, wait=0.2, max_age=0.5):
        """Return (scan, timestamp) for the newest scan, or (None, None) if none is fresh enough."""
        deadline = time.monotonic() + wait
        while True:
            with self._lock:
                scan, timestamp = self._latest, self._latest_time
            if scan is not None and (time.monotonic() - timestamp) <= max_age:
                return scan, timestamp
            if time.monotonic() > deadline:
                return None, None
            time.sleep(0.01)

    
    def close(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)  # Wait for the background thread to finish
            self._thread = None
        if self.ser is not None:
            self.ser.close()
            self.ser = None
        self._scans = None

    def _require_started(self):
        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("LiDAR scanner is not started")
        return self.ser

    def read_packets(self):
        """Yield decoded packets from the open sensor."""
        return read_packets(self._require_started(), self.min_confidence)

    def read_scans(self):
        """Yield complete scans from the open sensor."""
        ser = self._require_started()
        if self._scans is None:
            self._scans = iter(read_scans(ser, self.min_confidence))# Create an iterator for the scans if it hasn't been created yet
        return self._scans

    def get_scan(self):
        """Return the next complete scan."""
        return next(self.read_scans())

    def get_distance(self):
        """Return a dictionary of distances: left, right, left_diagonal, right_diagonal, front, plus the scan timestamp."""
        scan, timestamp = self._get_latest_scan_with_time()
        if scan is None:
            return None
        # Steering and the obstacle watcher both call this several times per scan; compute once per scan
        cached = getattr(self, "_distance_cache", None)
        if cached is not None and cached[0] == timestamp:
            return dict(cached[1])
        result = self._compute_distances(scan, timestamp)
        self._distance_cache = (timestamp, result)
        return dict(result)

    def _compute_distances(self, scan, timestamp):
        left, right = side_distance(scan, 10, self.mount_offset, self.min_confidence)
        left_diag, right_diag = diagonal_distance(scan, 10, self.mount_offset, self.min_confidence)
        front = front_distance(scan, 10, self.mount_offset, self.min_confidence)
        heading, left_wall, right_wall, opening_center = scan_geometry(scan, self.mount_offset, self.min_confidence)
        return {
            "heading": heading,  # Robot's angle to the shelf grid in degrees (+ = pointing right), or None
            "opening_center": opening_center,  # Middle of a side opening along the corridor, mm (+ = ahead), or None
            "left_wall": left_wall,  # Sideways distance to the left wall (used for steering)
            "right_wall": right_wall,  # Sideways distance to the right wall (used for steering)
            "left": left,
            "right": right,
            "left_diagonal": left_diag,
            "right_diagonal": right_diag,
            "front": front,
            "timestamp": timestamp,  # When this scan was received; equal timestamps mean the same scan
        }

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()


if __name__ == "__main__":
    try:
        with LiDAR_Scan() as scanner:
            while True:
                print(scanner.get_distance())
                time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopped.")
