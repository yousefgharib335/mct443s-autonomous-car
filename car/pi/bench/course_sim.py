"""Fake ESP for task2.py: a simulated car on the Task 2 course.
Prints the pty path, writes the true pose to pose.txt for fake_camera.py,
and sends T and U lines like task2_ultrasonic.ino. Reports any obstacle hit."""
import math, os, pty, random, select, sys, time
S = os.path.dirname(os.path.abspath(__file__))
TRUE_TICKS_PER_M = float(os.environ.get("TICKS", 1830))   # The Pi thinks 2000
GYRO_BIAS = float(os.environ.get("BIAS", 0.3))             # deg/s drift of the gyro
OBSTACLES = [(4.0, 0.0), (8.0, 0.40)]                      # centres (x, y); 15 cm cubes
HALF_OBS = 0.075
SENSOR_AHEAD = 0.20                                        # rear axle to ultrasonic
BODY = (-0.05, 0.22, 0.13)                                 # rear, front (from axle), half width
random.seed(int(os.environ.get("SEED", 1)))
master, slave = pty.openpty()
print(os.ttyname(slave), flush=True)
x, y, yaw = 0.0, float(os.environ.get("Y0", 0.0)), math.radians(float(os.environ.get("YAW0", 0)))
rate = 0.0; speed = turn = 0.0; last_cmd = 0.0; counts = 0.0; gyro = 0.0
t0 = time.monotonic(); nxt = t0; next_sonar = t0; buf = b""; hit = False
def sonar():
    best = None
    sx, sy = x + SENSOR_AHEAD * math.cos(yaw), y + SENSOR_AHEAD * math.sin(yaw)
    for ox, oy in OBSTACLES:
        dx, dy = ox - sx, oy - sy
        ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
        side = -dx * math.sin(yaw) + dy * math.cos(yaw)
        if 0 < ahead < 3.0 and abs(side) < HALF_OBS + ahead * math.tan(math.radians(12)):
            d = ahead - HALF_OBS
            best = d if best is None else min(best, d)
    return None if best is None else best * (1 + random.gauss(0, 0.01))
while True:
    r, _, _ = select.select([master], [], [], 0.005)
    now = time.monotonic()
    if r:
        buf += os.read(master, 1024)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            p = line.split()
            if p[:1] == [b"V"] and len(p) == 3:
                speed, turn = float(p[1]), float(p[2]); last_cmd = now
    if now - last_cmd > 0.3:
        speed = turn = 0.0
    if now >= nxt:
        dt = 0.05; nxt += dt
        rate += (turn - rate) * dt / 0.15          # ESP heading loop lag
        d = speed / TRUE_TICKS_PER_M * dt
        yaw += math.radians(rate) * dt
        x += d * math.cos(yaw); y += d * math.sin(yaw)
        counts += speed * dt
        gyro += (rate + GYRO_BIAS) * dt
        for ox, oy in OBSTACLES:                    # body overlap, in the car frame
            dx, dy = ox - x, oy - y
            a = dx * math.cos(yaw) + dy * math.sin(yaw); s = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if BODY[0] - HALF_OBS < a < BODY[1] + HALF_OBS and abs(s) < BODY[2] + HALF_OBS and not hit:
                hit = True; sys.stderr.write(f"HIT obstacle at {ox} with car at x={x:.2f} y={y:.2f}\n")
        with open(os.path.join(S, "pose.tmp"), "w") as f:
            f.write(f"{x} {y} {yaw}\n")
        os.replace(os.path.join(S, "pose.tmp"), os.path.join(S, "pose.txt"))
        sys.stderr.write(f"POSE {now - t0:.2f} {x:.3f} {y:.3f} {math.degrees(yaw):.1f}\n")
        os.write(master, f"T,{int((now-t0)*1000)},{int(counts)},{int(counts)},{int(speed)},{int(speed)},{gyro:.2f},{rate:.2f},0,0\n".encode())
    if now >= next_sonar and not os.environ.get("NOSONAR"):
        next_sonar += 0.06
        dist = sonar()
        os.write(master, f"U,{int((now-t0)*1000)},{-1 if dist is None else round(dist * 100, 1)}\n".encode())
