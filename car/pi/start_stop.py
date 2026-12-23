#!/usr/bin/env python3
"""Start and stop the car from the Pi, and run the camera lane detection.

Run:  python3 start_stop.py
Then type start, stop or quit. Leaving the program also stops the car.

The camera (camera_lanes.py) runs on its own beside this program. It only shows
and prints the lanes. Nothing from the camera is sent to the ESP.

  --show        also print the speeds and yaw from the ESP
  --lanes 1     one lane with two lines (normally two lanes with three lines)
  --no-camera   only start and stop

Needs start_stop.ino on the ESP32. Without an ESP, only the camera runs.
"""
import argparse
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

parser = argparse.ArgumentParser(description="Start and stop the car, with lane detection")
parser.add_argument("port", nargs="?", default="/dev/ttyUSB0")
parser.add_argument("--show", action="store_true")
parser.add_argument("--lanes", choices=("1", "2"), default="2")
parser.add_argument("--no-camera", action="store_true")
ARGS = parser.parse_args()
SHOW = ARGS.show
PORT = ARGS.port


def open_port():
    port = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(port)
    settings = termios.tcgetattr(port)
    settings[2] |= termios.CLOCAL | termios.CREAD
    settings[4] = settings[5] = termios.B115200
    termios.tcsetattr(port, termios.TCSANOW, settings)
    return port


def start_camera():
    """Run the lane detection as a separate program, so it cannot block "stop"."""
    program = Path(__file__).resolve().with_name("camera_lanes.py")
    return subprocess.Popen([sys.executable, str(program), "--lanes", ARGS.lanes],
                            stdin=subprocess.DEVNULL)


def send(port, command):
    os.write(port, f"\n{command}\n".encode())


def leave(*_):
    raise KeyboardInterrupt


def main():
    # Closing the terminal or losing SSH also ends in the "finally" below
    signal.signal(signal.SIGHUP, leave)
    signal.signal(signal.SIGTERM, leave)

    try:
        port = open_port()
        print("Port open. Keep the car still and wait for READY (up to 15 s).")
    except OSError as error:
        if ARGS.no_camera:
            sys.exit(f"Cannot open {PORT}: {error}")
        port = None
        print(f"No ESP on {PORT}, so only the camera runs. Type quit to finish.")

    buffer = b""
    waiting_since = None  # Set while a start or stop has no answer yet
    ready_shown = False
    silence_shown = False
    opened = time.monotonic()
    camera = None
    try:
        if not ARGS.no_camera:
            camera = start_camera()

        while True:
            inputs = [sys.stdin] if port is None else [port, sys.stdin]
            ready, _, _ = select.select(inputs, [], [], 0.1)

            if camera is not None and camera.poll() is not None:
                print("The camera program has closed. start and stop still work.")
                camera = None

            if port in ready:
                data = os.read(port, 1024)
                if not data:
                    print("The ESP was unplugged")
                    return
                buffer += data
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    text = line.decode("ascii", errors="ignore").strip()
                    if text in ("STARTED", "STOPPED"):
                        waiting_since = None
                    # The ESP says READY only once, maybe before this program
                    # started. Its data lines also show that it is running.
                    if text == "READY" or (not ready_shown and text.startswith("Yaw:")):
                        ready_shown = True
                        if text == "READY" or "L PWM: 0 R PWM: 0 " in text:
                            print("READY. Type start, stop or quit")
                        else:
                            print("WARNING: the motors are already being driven. Turn off")
                            print("motor power and check that start_stop.ino is on the ESP.")
                    if text and text != "READY" and (SHOW or not text.startswith("Yaw:")):
                        print("ESP:", text)

            if sys.stdin in ready:
                line = sys.stdin.readline()
                command = line.strip().lower()
                if not line or command == "quit":
                    return
                if command in ("start", "stop") and port is None:
                    print("The ESP is not connected. Plug it in and run this again.")
                elif command in ("start", "stop"):
                    send(port, command)
                    waiting_since = time.monotonic()
                elif command:
                    print("Type start, stop or quit")

            if port is not None and not ready_shown and not silence_shown and time.monotonic() - opened > 15:
                silence_shown = True
                print("Nothing that looks like start_stop.ino is answering. Turn off motor")
                print("power, press EN on the ESP, or upload start_stop.ino again.")

            if waiting_since is not None and time.monotonic() - waiting_since > 1:
                print("No answer from the ESP. If it is calibrating, wait for READY and try again.")
                waiting_since = None
    except KeyboardInterrupt:
        pass
    except OSError as error:
        print(f"Lost the ESP: {error}")
    finally:
        # Stop the motors first, then the camera
        if port is not None:
            try:
                send(port, "stop")
                termios.tcdrain(port)
                print("Sent stop")
            except (OSError, termios.error):
                print("COULD NOT SEND STOP. Turn off the motor power.")
            os.close(port)
        if camera is not None:
            camera.terminate()


if __name__ == "__main__":
    main()
