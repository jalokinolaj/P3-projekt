import logging
import math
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


WALL_X_MIN_MM = -300  # Look at wall points from 30 cm behind...
WALL_X_MAX_MM = 400   # ...to 40 cm ahead of the robot (shelf ends repeat every ~65 cm, so one is always in view)
WALL_Y_MIN_MM = 50    # Ignore points closer than this sideways (the robot itself / noise)
WALL_Y_MAX_MM = 600   # Ignore points further than this sideways
WALL_PERCENTILE = 0.25  # Low percentile = the corridor-facing side of the walls, not points further back
WALL_MIN_POINTS = 5   # Need at least this many points on a side to trust it


def side_wall_offset(
    scan,
    mount_offset=MOUNT_OFFSET,
    min_confidence=MIN_CONFIDENCE,
):
    """Return (left_mm, right_mm): sideways distance from the robot to the walls on each side.

    Unlike a single beam at a fixed angle, this uses every point beside the robot and converts it
    to robot coordinates (x forward, y sideways). Short walls (shelf ends) with gaps between them
    give the same sideways distance whatever angle they are seen at, so the reading doesn't change
    just because the robot drives past a wall.
    """
    left, right = [], []
    for angle, distance, confidence in scan:
        if confidence < min_confidence:
            continue
        a = math.radians((angle - mount_offset) % 360)
        x = distance * math.cos(a)  # forward
        y = distance * math.sin(a)  # sideways: negative = left, positive = right
        if not (WALL_X_MIN_MM <= x <= WALL_X_MAX_MM):
            continue
        if not (WALL_Y_MIN_MM <= abs(y) <= WALL_Y_MAX_MM):
            continue
        (right if y > 0 else left).append(abs(y))
    result = []
    for values in (left, right):
        if len(values) < WALL_MIN_POINTS:
            result.append(None)
        else:
            values.sort()
            result.append(int(values[int(WALL_PERCENTILE * (len(values) - 1))]))
    return tuple(result)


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
        left, right = side_distance(scan, 10, self.mount_offset, self.min_confidence)
        left_diag, right_diag = diagonal_distance(scan, 10, self.mount_offset, self.min_confidence)
        front = front_distance(scan, 10, self.mount_offset, self.min_confidence)
        left_wall, right_wall = side_wall_offset(scan, self.mount_offset, self.min_confidence)
        return {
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
