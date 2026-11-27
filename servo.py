from fastapi import FastAPI, WebSocket
from rpi_hardware_pwm import HardwarePWM
import uvicorn
import time
import threading
import signal
import sys

app = FastAPI()

pan = HardwarePWM(pwm_channel=2, hz=50, chip=0)
tilt = HardwarePWM(pwm_channel=3, hz=50, chip=0)
pan.start(7.5)
tilt.start(7.5)

current_pan = 7.5
current_tilt = 7.5
target_pan = 7.5
target_tilt = 7.5
lock = threading.Lock()

# Cable-safety soft limits — PLACEHOLDERS. Go rotate the mount by hand
# (servos unpowered) and find where the cable actually resists, then
# set real numbers here. Don't trust 20/160 blindly.
PAN_MIN_DEG = 40
PAN_MAX_DEG = 140
TILT_MIN_DEG = 40
TILT_MAX_DEG = 140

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
    with lock:
        target_pan = angle_to_duty(angle_deg, PAN_MIN_DEG, PAN_MAX_DEG)

def set_target_tilt(angle_deg):
    global target_tilt
    with lock:
        target_tilt = angle_to_duty(angle_deg, TILT_MIN_DEG, TILT_MAX_DEG)

def servo_loop():
    global current_pan, current_tilt
    while True:
        with lock:
            tp, tt = target_pan, target_tilt
        current_pan = move_smooth(current_pan, tp)
        current_tilt = move_smooth(current_tilt, tt)
        pan.change_duty_cycle(current_pan)
        tilt.change_duty_cycle(current_tilt)
        time.sleep(0.02)

threading.Thread(target=servo_loop, daemon=True).start()

def graceful_shutdown(signum, frame):
    print("Shutdown signal received — centering servos before exit...")
    global target_pan, target_tilt
    with lock:
        target_pan = angle_to_duty(90, PAN_MIN_DEG, PAN_MAX_DEG)
        target_tilt = angle_to_duty(90, TILT_MIN_DEG, TILT_MAX_DEG)
    local_pan, local_tilt = current_pan, current_tilt
    center_pan = angle_to_duty(90, PAN_MIN_DEG, PAN_MAX_DEG)
    center_tilt = angle_to_duty(90, TILT_MIN_DEG, TILT_MAX_DEG)
    timeout = time.time() + 3
    while (abs(local_pan - center_pan) > 0.1 or abs(local_tilt - center_tilt) > 0.1) and time.time() < timeout:
        local_pan = move_smooth(local_pan, center_pan)
        local_tilt = move_smooth(local_tilt, center_tilt)
        pan.change_duty_cycle(local_pan)
        tilt.change_duty_cycle(local_tilt)
        time.sleep(0.02)
    pan.stop()
    tilt.stop()
    print("Servos centered and stopped. Exiting.")
    sys.exit(0)

signal.signal(signal.SIGTERM, graceful_shutdown)
signal.signal(signal.SIGINT, graceful_shutdown)

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    while True:
        data = await websocket.receive_text()
        try:
            pan_str, tilt_str = data.split(",")
            set_target_pan(float(pan_str))
            set_target_tilt(float(tilt_str))
            await websocket.send_text("ack")  # echo back so Unity can measure round-trip time
        except (ValueError, IndexError):
            pass

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8001)
