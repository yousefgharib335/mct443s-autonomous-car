# Real car

The Raspberry Pi finds the lane with the camera and sends speed and turn
commands over USB to the ESP32, which drives the motors.

This is a copy of the Pi's folder from 22 December 2026, 23:10. Changes made
on the Pi after that time are not included yet.

## Run lane following

1. Upload `esp32/lane_follow_v2/lane_follow_v2.ino` to the ESP32. It needs
   the Adafruit MPU6050 library.
2. On the Pi, install OpenCV with `sudo apt install python3-opencv`.
3. Put the car in the middle of the lane, pointing straight, and calibrate:

   ```bash
   cd car/pi
   python3 calibrate_from_lane.py
   ```

   Do this again whenever the camera has moved.
4. Start the program, then type `start`:

   ```bash
   python3 lane_follow.py --lanes 1 --speed 250 --max-time 30
   ```

   Type `stop` to stop the motors and `quit` to leave.

| File in `pi/` | Use |
| --- | --- |
| `lane_follow.py` | Main program: steers the car along the lane. |
| `camera_lanes.py`, `lane_detector.py` | Camera reading and lane detection. |
| `camera_view.py`, `web_view.py` | Live view of the camera and the lines found. |
| `calibrate_from_lane.py`, `lane_calibration.json` | Camera position, measured from the lane. |
| `camera_lens.py`, `lens.py`, `lens_calibration.json` | Lens view angle, measured with a chessboard (56.1 degrees). |
| `make_video.py` | Makes a video of a recorded run. |
| `start_stop.py` | Only starts and stops the car. Needs `esp32/start_stop/start_stop.ino`. |

## Pins

| Signal | Left | Right |
| --- | --- | --- |
| Motor enable (PWM) | GPIO21 | GPIO22 |
| Motor direction | GPIO26, GPIO27 | GPIO18, GPIO19 |
| Encoder A, B | GPIO32, GPIO33 | GPIO25, GPIO23 |

The MPU6050 uses SDA on GPIO16 and SCL on GPIO17.
