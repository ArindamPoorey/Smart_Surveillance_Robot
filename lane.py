import sys
import time
import signal
import socket
import threading

import cv2
import numpy as np
from picamera2 import Picamera2
from gpiozero import OutputDevice
from rpi_hardware_pwm import HardwarePWM
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ---- Mode-select GPIO (Pi -> ESP32 GPIO 39) ----
# HIGH = WiFi / lane-follow mode, LOW = RF remote mode.
MODE_PIN_NUM = 17
mode_pin = OutputDevice(MODE_PIN_NUM, initial_value=False)  # starts LOW = remote mode

# ---- Servos (hardware PWM, continuously refreshed from a background thread) ----
SERVO1_ANGLE = 90
SERVO2_ANGLE = 60

pan = HardwarePWM(pwm_channel=2, hz=50, chip=0)
tilt = HardwarePWM(pwm_channel=3, hz=50, chip=0)
pan.start(7.5)
tilt.start(7.5)

current_pan = 7.5
current_tilt = 7.5
target_pan = 7.5
target_tilt = 7.5
servo_lock = threading.Lock()


def angle_to_duty(angle_deg, min_deg=0, max_deg=180):
    angle_deg = max(min_deg, min(max_deg, angle_deg))
    return 2.5 + (angle_deg / 180.0) * 10.0


def move_smooth(current, target, max_step=0.1):
    if abs(target - current) <= max_step:
        return target
    elif target > current:
        return current + max_step
    else:
        return current - max_step


def set_target_pan(angle_deg):
    global target_pan
    with servo_lock:
        target_pan = angle_to_duty(angle_deg)


def set_target_tilt(angle_deg):
    global target_tilt
    with servo_lock:
        target_tilt = angle_to_duty(angle_deg)


def servo_loop():
    global current_pan, current_tilt
    while True:
        with servo_lock:
            tp, tt = target_pan, target_tilt
        current_pan = move_smooth(current_pan, tp)
        current_tilt = move_smooth(current_tilt, tt)
        pan.change_duty_cycle(current_pan)
        tilt.change_duty_cycle(current_tilt)
        time.sleep(0.02)


threading.Thread(target=servo_loop, daemon=True).start()

# ---- Camera settings ----
FRAME_WIDTH = 240
FRAME_HEIGHT = 120
ROI_TOP_FRACTION = 0.80  # only look at the bottom of the frame (the road ahead)

# ---- Control settings ----
BASE_SPEED = 90
MAX_SPEED = 255
KP = 2.0
KD = 0.5

# Flip this to -1 if the robot steers AWAY from the lane instead of into it.
# This is a wiring/motor-mapping sign issue, not a detection issue - the
# lane-center math (error > 0 means lane center is to the right of image
# center) is correct regardless of which way the robot physically turns
# in response to left_speed > right_speed.
STEER_SIGN = -1
CONTROL_HZ = 10
LOOP_PERIOD = 1.0 / CONTROL_HZ

# ---- ESP32 connection ----
ESP32_IP = "robot.local"
ESP32_PORT = 5000

# ---- Lane detection threshold ----
THRESH_VALUE = 80  # anything DARKER than this is treated as tape

# =====================================================================
# LANE (two-strip) detection
# ---------------------------------------------------------------------
# Instead of taking the centroid of ALL dark pixels (which only works
# for a single line and gets dragged toward whichever tape strip has
# more mass in frame), we:
#   1. Find contiguous horizontal clusters of dark pixels (candidate
#      tape strips), not just one blob.
#   2. If we see two strips, steer toward the MIDPOINT between them
#      (the actual lane center) - not either strip itself.
#   3. If we only see one strip (curve, one strip out of frame), fall
#      back to offsetting from that single strip by a calibrated
#      half-lane-width, so we still aim for lane center instead of
#      driving straight into the visible strip.
# =====================================================================

MIN_CLUSTER_MASS = 200       # ignore tiny noise blobs (tune with debug stream)
MIN_CLUSTER_WIDTH_PX = 2     # ignore 1px-wide speckle noise

# Calibrate this once: with the robot centered between both tape strips,
# read the printed "measured lane half-width" value from the debug log
# and hardcode it here. It's the distance (in pixels, at the ROI row)
# from lane center to each strip.
HALF_LANE_WIDTH_PX = 60

# Smooths over which side a single visible strip belongs to when the
# lane briefly narrows to one strip in view.
last_lane_center_x = FRAME_WIDTH / 2.0


def find_clusters(col_sums, min_mass=MIN_CLUSTER_MASS, min_width=MIN_CLUSTER_WIDTH_PX):
    """Group nonzero columns into contiguous clusters (candidate tape strips).

    Returns a list of (centroid_x, mass) tuples, one per cluster that
    passes the mass/width filters.
    """
    nonzero = col_sums > 0
    clusters = []

    start = None
    for i, is_on in enumerate(nonzero):
        if is_on and start is None:
            start = i
        elif not is_on and start is not None:
            clusters.append((start, i))  # [start, end)
            start = None
    if start is not None:
        clusters.append((start, len(nonzero)))

    results = []
    for start, end in clusters:
        width = end - start
        mass = float(np.sum(col_sums[start:end]))
        if mass < min_mass or width < min_width:
            continue
        idx = np.arange(start, end, dtype=np.float32)
        centroid = float(np.sum(idx * col_sums[start:end]) / mass)
        results.append((centroid, mass))

    return results


def compute_steering_error(gray_frame):
    global last_lane_center_x

    h, w = gray_frame.shape
    roi_start = int(h * ROI_TOP_FRACTION)
    roi = gray_frame[roi_start:, :]

    _, mask = cv2.threshold(roi, THRESH_VALUE, 255, cv2.THRESH_BINARY_INV)
    col_sums = np.sum(mask, axis=0).astype(np.float32)

    clusters = find_clusters(col_sums)

    if len(clusters) == 0:
        return None, mask, roi_start  # lane lost this frame

    if len(clusters) >= 2:
        # Take the two largest clusters as the two tape strips, then
        # sort by position so we know which is left / right.
        clusters.sort(key=lambda c: c[1], reverse=True)
        two = sorted(clusters[:2], key=lambda c: c[0])
        left_x, right_x = two[0][0], two[1][0]
        lane_center_x = (left_x + right_x) / 2.0

    else:
        # Only one strip visible - decide if it's the left or right
        # strip by comparing to where we last knew the lane center to
        # be, then offset toward the middle by the calibrated half
        # lane width instead of driving at the strip itself.
        strip_x, _ = clusters[0]
        if strip_x < last_lane_center_x:
            lane_center_x = strip_x + HALF_LANE_WIDTH_PX  # it's the left strip
        else:
            lane_center_x = strip_x - HALF_LANE_WIDTH_PX  # it's the right strip

    last_lane_center_x = lane_center_x

    center_x = w / 2.0
    error = (lane_center_x - center_x) / center_x  # normalized, roughly -1..1
    return error, mask, roi_start


def connect_esp32():
    while True:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(2)
            s.connect((ESP32_IP, ESP32_PORT))
            s.settimeout(None)
            print("Connected to ESP32")
            return s
        except OSError:
            print("ESP32 not reachable, retrying in 1s...")
            time.sleep(1)


def setup_camera():
    picam2 = Picamera2()
    config = picam2.create_video_configuration(
        main={"size": (FRAME_WIDTH, FRAME_HEIGHT), "format": "YUV420"}
    )
    picam2.configure(config)
    picam2.start()
    time.sleep(1)
    return picam2


def get_gray_frame(picam2):
    yuv = picam2.capture_array()
    gray = yuv[:FRAME_HEIGHT, :FRAME_WIDTH]
    return gray


def graceful_shutdown(signum, frame):
    print("Shutdown signal received - centering servos before exit...")
    set_target_pan(90)
    set_target_tilt(90)
    time.sleep(1.0)
    pan.stop()
    tilt.stop()
    mode_pin.off()
    print("Servos centered and stopped, mode pin LOW. Exiting.")
    sys.exit(0)


signal.signal(signal.SIGTERM, graceful_shutdown)
signal.signal(signal.SIGINT, graceful_shutdown)

# ---- MJPEG debug stream ----
STREAM_PORT = 8080
output_frame = None
frame_lock = threading.Lock()


class StreamingHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/stream.mjpg":
            self.send_response(404)
            self.end_headers()
            return

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
        self.end_headers()

        while True:
            with frame_lock:
                frame = None if output_frame is None else output_frame.copy()
            if frame is None:
                time.sleep(0.05)
                continue

            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ok:
                continue
            try:
                self.wfile.write(b"--FRAME\r\n")
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg.tobytes())
                self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                break
            time.sleep(0.05)

    def log_message(self, format, *args):
        pass


def start_stream_server():
    server = ThreadingHTTPServer(("0.0.0.0", STREAM_PORT), StreamingHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    ip = socket.gethostbyname(socket.gethostname())
    print(f"Debug stream: http://{ip}:{STREAM_PORT}/stream.mjpg")


def main():
    global output_frame
    picam2 = setup_camera()
    sock = connect_esp32()
    start_stream_server()

    mode_pin.on()
    print("Mode pin set HIGH - ESP32 should now be in lane-follow mode")
    time.sleep(0.2)

    set_target_pan(SERVO1_ANGLE)
    set_target_tilt(SERVO2_ANGLE)
    time.sleep(1.0)
    print(f"Servos set: pan={SERVO1_ANGLE} deg, tilt={SERVO2_ANGLE} deg")

    prev_error = 0.0
    lost_lane_count = 0

    try:
        while True:
            loop_start = time.time()

            gray = get_gray_frame(picam2)
            error, mask, roi_start = compute_steering_error(gray)

            debug = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            mask_bgr[:, :, 1] = 0
            mask_bgr[:, :, 0] = 0
            debug[roi_start:, :] = cv2.addWeighted(debug[roi_start:, :], 0.5, mask_bgr, 0.5, 0)
            cv2.line(debug, (FRAME_WIDTH // 2, roi_start), (FRAME_WIDTH // 2, FRAME_HEIGHT), (0, 255, 0), 1)
            # Mark the computed lane center (not just image center) so you can
            # visually confirm it's tracking the gap between strips, not a strip.
            if error is not None:
                lane_px = int(last_lane_center_x)
                cv2.line(debug, (lane_px, roi_start), (lane_px, FRAME_HEIGHT), (0, 0, 255), 1)
            with frame_lock:
                output_frame = debug

            if error is None:
                lost_lane_count += 1
                if lost_lane_count > CONTROL_HZ:
                    left_speed, right_speed = 0, 0
                else:
                    left_speed, right_speed = BASE_SPEED, BASE_SPEED
            else:
                lost_lane_count = 0
                derivative = error - prev_error
                prev_error = error

                steering = STEER_SIGN * (KP * error + KD * derivative)
                steering = max(-1.0, min(1.0, steering))

                correction = int(steering * (MAX_SPEED - BASE_SPEED))
                left_speed = max(-MAX_SPEED, min(MAX_SPEED, BASE_SPEED + correction))
                right_speed = max(-MAX_SPEED, min(MAX_SPEED, BASE_SPEED - correction))

            try:
                sock.sendall(f"{left_speed},{right_speed}\n".encode())
            except OSError:
                print("Lost connection to ESP32, reconnecting...")
                sock = connect_esp32()

            elapsed = time.time() - loop_start
            sleep_time = LOOP_PERIOD - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("Stopping...")
        try:
            sock.sendall(b"0,0\n")
        except OSError:
            pass
    finally:
        mode_pin.off()
        print("Mode pin set LOW - ESP32 back in RF remote mode")
        pan.stop()
        tilt.stop()
        picam2.stop()
        sock.close()


if __name__ == "__main__":
    main()

