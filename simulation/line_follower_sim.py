"""Top-down simulation of the line follower running the firmware's own control law.

Ported line by line from firmware/8IR_MUX_PID_Turns:
  read_sensor.ino    -> read_black_line()  (8 sensors, weights 10..80, bit pattern)
  PID_Controller.ino -> pd_step()          (error = 45 - position, Kp 8, Kd 100, base 255)
  Turns.ino          -> spin until sensor 4 sees the line again
  motor.ino          -> PWM clamped to +-255

What is NOT from the firmware (assumed, change below): robot size, sensor pitch,
wheel speed at full PWM, motor lag, loop period and the track. Treat the result as a picture
of how the control law behaves, not as a measurement of the real robot.

Run:  python simulation/line_follower_sim.py          -> docs/media/pid_simulation.gif
      python simulation/line_follower_sim.py --check  -> fast self-check, no GIF
"""
import argparse
import math
import os

import numpy as np
from PIL import Image, ImageDraw

# ---- firmware constants (8IR_MUX_PID_Turns.ino) ----
WEIGHTS = [10, 20, 30, 40, 50, 60, 70, 80]
BIT_WEIGHT = [1, 2, 4, 8, 16, 32, 64, 128]
CENTER = 45
KP, KD = 8, 100
BASE_SPEED = 255
TURN_SPEED = 80
LEFT_PATTERNS = {0b11111000, 0b11110000, 0b11111100}
RIGHT_PATTERNS = {0b00011111, 0b00001111, 0b00111111}

# ---- assumptions (not in the firmware) ----
SENSOR_PITCH_MM = 12.0      # spacing between IR sensors
SENSOR_AHEAD_MM = 70.0      # sensor bar ahead of the wheel axle
WHEEL_BASE_MM = 110.0
MM_PER_S_AT_255 = 900.0     # wheel speed at full PWM
DT = 0.002                  # loop period, s (8 ADC reads + maths on a 16 MHz AVR)
MOTOR_TAU = 0.05            # gearmotor speed lag, s: a wheel cannot change speed in one 2 ms loop
LINE_WIDTH_MM = 25
FIELD = (1400, 1000)        # track canvas, mm (1 px = 1 mm)


def make_track():
    """Closed track: straights, a hairpin, an S-bend and two 90-degree corners."""
    pts = []

    def arc(cx, cy, r, a0, a1, n=80):
        for a in np.linspace(math.radians(a0), math.radians(a1), n):
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))

    pts += [(250, 150), (900, 150)]
    arc(900, 350, 200, -90, 90)                 # hairpin on the right
    pts += [(900, 550), (750, 550)]
    for t in np.linspace(0, 1, 60):             # S-bend heading left
        pts.append((750 - 300 * t, 550 + 90 * math.sin(2 * math.pi * t)))
    pts += [(450, 550), (450, 850), (250, 850), (250, 150)]  # two sharp 90-degree corners
    return pts


def render_track(pts):
    img = Image.new("L", FIELD, 0)
    d = ImageDraw.Draw(img)
    d.line([(round(x), round(y)) for x, y in pts], fill=255, width=LINE_WIDTH_MM, joint="curve")
    return np.array(img) > 0


class Robot:
    def __init__(self, x, y, heading):
        self.x, self.y, self.th = x, y, heading
        self.prev_error = 0.0
        self.line_position = CENTER
        self.direction = "straight"
        self.vl = self.vr = 0.0

    def sensor_points(self):
        c, s = math.cos(self.th), math.sin(self.th)
        bx, by = self.x + SENSOR_AHEAD_MM * c, self.y + SENSOR_AHEAD_MM * s
        pts = []
        for i in range(8):
            # sensor 0 is the robot's left: the firmware treats high bits (0b1111_0000) as "left"
            off = (3.5 - i) * SENSOR_PITCH_MM
            pts.append((bx + off * s, by - off * c))   # robot-left is (sin, -cos) when image y points down
        return pts

    def read_black_line(self, track):
        digital, total, weight, bits = [], 0, 0, 0
        for i, (px, py) in enumerate(self.sensor_points()):
            ix, iy = int(round(px)), int(round(py))
            on = 0 <= iy < track.shape[0] and 0 <= ix < track.shape[1] and track[iy, ix]
            d = 1 if on else 0
            digital.append(d)
            total += d
            weight += d * WEIGHTS[i]
            bits += d * BIT_WEIGHT[7 - i]
        return digital, total, weight, bits

    def drive(self, lpwm, rpwm, dt=DT):
        lpwm, rpwm = max(-255, min(255, lpwm)), max(-255, min(255, rpwm))
        a = min(1.0, dt / MOTOR_TAU)
        self.vl += a * (lpwm / 255 * MM_PER_S_AT_255 - self.vl)
        self.vr += a * (rpwm / 255 * MM_PER_S_AT_255 - self.vr)
        v, w = (self.vl + self.vr) / 2, (self.vr - self.vl) / WHEEL_BASE_MM
        # image y grows downward, so a positive w (right wheel faster) turns left on screen
        self.th -= w * dt
        self.x += v * math.cos(self.th) * dt
        self.y += v * math.sin(self.th) * dt
        return lpwm, rpwm


def pd_step(robot, track):
    """One pass of PID_Controller(): returns (lpwm, rpwm, error, bits, digital)."""
    digital, total, weight, bits = robot.read_black_line(track)
    if total > 0:
        robot.line_position = weight // total          # integer division, as on the AVR
    error = CENTER - robot.line_position
    if bits in LEFT_PATTERNS:
        robot.direction = "left"
    elif bits in RIGHT_PATTERNS:
        robot.direction = "right"
    if bits == 0 and robot.direction != "straight":   # line lost after a side pattern: spin
        sign = 1 if robot.direction == "right" else -1
        robot.drive(0, 0, 0.1)                        # delay_before_turn = 100 ms (coasting ignored)
        for _ in range(3000):
            robot.drive(sign * TURN_SPEED, -sign * TURN_SPEED)
            if robot.read_black_line(track)[0][4] == 1:
                break
        robot.direction = "straight"
    derivative = error - robot.prev_error
    corr = error * KP + derivative * KD
    robot.prev_error = error
    lpwm, rpwm = robot.drive(BASE_SPEED - corr, BASE_SPEED + corr)
    return lpwm, rpwm, error, bits, digital


def run(seconds, track):
    pts = make_track()
    r = Robot(pts[0][0] + 40, pts[0][1], 0.0)
    log = []
    for _ in range(int(seconds / DT)):
        lpwm, rpwm, err, bits, dig = pd_step(r, track)
        log.append((r.x, r.y, r.th, lpwm, rpwm, err, dig))
    return log


def off_track_fraction(log, track):
    """Share of steps where the axle centre is more than 40 mm from any line pixel."""
    ys, xs = np.nonzero(track)
    line = np.stack([xs, ys], 1)[::7]
    from scipy.spatial import cKDTree
    tree = cKDTree(line)
    d, _ = tree.query(np.array([(x, y) for x, y, *_ in log[::10]]))
    return float(np.mean(d > 40))


def make_gif(log, track, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    xs = np.array([p[0] for p in log]); ys = np.array([p[1] for p in log])
    err = np.array([p[5] for p in log]); lp = np.array([p[3] for p in log]); rp = np.array([p[4] for p in log])
    t = np.arange(len(log)) * DT
    step = 40                                          # one frame every 80 ms of robot time
    frames = range(0, len(log), step)

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(9, 5.2), dpi=80)
    ax = fig.add_axes([0.02, 0.05, 0.56, 0.88]); ax2 = fig.add_axes([0.66, 0.56, 0.31, 0.34]); ax3 = fig.add_axes([0.66, 0.1, 0.31, 0.34])
    ax.imshow(track, cmap="gray", origin="upper"); ax.set_axis_off()
    ax.set_title("Firmware control law: Kp 8, Kd 100, base PWM 255", fontsize=10)
    trail, = ax.plot([], [], color="#00d4ff", lw=1.5)
    body, = ax.plot([], [], color="#ff9f1c", lw=3)
    sens = ax.scatter([], [], s=14)
    ax2.set_xlim(0, t[-1]); ax2.set_ylim(-40, 40); ax2.set_title("error = 45 - line position", fontsize=9); ax2.tick_params(labelsize=7)
    e_line, = ax2.plot([], [], color="#00d4ff", lw=1)
    ax3.set_xlim(0, t[-1]); ax3.set_ylim(-270, 270); ax3.set_title("motor PWM (left / right)", fontsize=9); ax3.tick_params(labelsize=7)
    l_line, = ax3.plot([], [], color="#ff9f1c", lw=1, label="left"); r_line, = ax3.plot([], [], color="#7bd389", lw=1, label="right")
    ax3.legend(fontsize=7, loc="lower right")
    fig.text(0.02, 0.005, "Simulation. Robot size, motor speed and track are assumptions; the control law is the firmware's.", fontsize=7, color="#aaaaaa")

    def frame(k):
        x, y, th, *_ , dig = log[k]
        trail.set_data(xs[max(0, k - 1500):k:5], ys[max(0, k - 1500):k:5])
        c, s = math.cos(th), math.sin(th)
        hw = WHEEL_BASE_MM / 2
        body.set_data([x + hw * s, x - hw * s], [y - hw * c, y + hw * c])
        r = Robot(x, y, th)
        sp = np.array(r.sensor_points())
        sens.set_offsets(sp); sens.set_color(["#ff3b3b" if d else "#555555" for d in dig])
        e_line.set_data(t[:k], err[:k]); l_line.set_data(t[:k], lp[:k]); r_line.set_data(t[:k], rp[:k])
        return trail, body, sens, e_line, l_line, r_line

    anim = FuncAnimation(fig, frame, frames=frames, blit=True)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    anim.save(out, writer=PillowWriter(fps=12))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="run the self-check only")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()
    track = render_track(make_track())
    log = run(a.seconds, track)
    off = off_track_fraction(log, track)
    print(f"simulated {a.seconds:.1f} s, off-track share {off:.1%}")
    assert off < 0.05, "robot left the track: the port or the assumptions are wrong"
    if not a.check:
        out = os.path.join(os.path.dirname(__file__), "..", "docs", "media", "pid_simulation.gif")
        make_gif(log, track, os.path.normpath(out))
        print("wrote", os.path.normpath(out))
