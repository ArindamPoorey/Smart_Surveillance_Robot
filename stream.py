from picamera2 import Picamera2
from fastapi import FastAPI
from fastapi.responses import StreamingResponse, Response
import uvicorn
import io
import time

app = FastAPI()
picam2 = Picamera2()
#picam2.configure(picam2.create_video_configuration(main={"size": (640, 480)}))
picam2.configure(picam2.create_video_configuration(
    main={"size": (640, 480)},
    sensor={'output_size': (2028, 1520)}
))
picam2.start()

# Color correction to counter the pink/magenta IR tint.
picam2.set_controls({"AwbEnable": False})
picam2.set_controls({"ColourGains": (1.5, 1.6)})

FRAME_INTERVAL = 1.0 / 24.0  # locked to 24fps
JPEG_QUALITY = 70
picam2.options["quality"] = JPEG_QUALITY


def generate_frames():
    stream = io.BytesIO()
    while True:
        start_time = time.time()

        stream.seek(0)
        stream.truncate()
        picam2.capture_file(stream, format='jpeg')
        frame = stream.getvalue()
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')

        elapsed = time.time() - start_time
        sleep_time = FRAME_INTERVAL - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


@app.get("/stream")
def video_feed():
    return StreamingResponse(generate_frames(),
                              media_type='multipart/x-mixed-replace; boundary=frame')


@app.get("/stream_frame")
def single_frame():
    stream = io.BytesIO()
    picam2.capture_file(stream, format='jpeg')
    return Response(content=stream.getvalue(), media_type="image/jpeg")


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)
