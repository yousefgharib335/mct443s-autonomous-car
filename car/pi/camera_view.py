#!/usr/bin/env python3
"""Show the camera, with the detected lane lines, in a web browser.

Use it to aim the camera when the Pi has no screen. It never talks to the ESP.

    python3 camera_view.py          (one lane; add --lanes 2 for two lanes)
    then open http://<pi address>:8080 on a PC or phone on the same Wi-Fi

Press Ctrl+C to close it. lane_follow.py cannot use the camera while this runs,
but lane_follow.py shows the same page by itself.
"""
import os
import sys

# camera_lanes.py already does everything: this just turns on its web page
sys.argv[1:1] = ["--no-window", "--web", "8080"]
if "--lanes" not in sys.argv:
    sys.argv[1:1] = ["--lanes", "1"]  # Our track has one lane (two tapes)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_lanes  # noqa: E402

try:
    camera_lanes.main()
except KeyboardInterrupt:
    pass
