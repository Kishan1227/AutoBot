#!/usr/bin/env python3
"""Pi 4 red track follower. Run python3 robot_turn.py --help for options.
ESP32 UART: signed left,right newline -> OK newline, 500 ms firmware watchdog.
R manual, T track, WASD move, space stop/manual, Q or Ctrl+C quit.
Use --dry-run to test tracking with no UART or motor commands.
"""
import argparse
import os
import select
import subprocess
import sys
import termios
import threading
import time
import tty
from evdev import InputDevice, ecodes, list_devices
from contextlib import contextmanager

import cv2
import numpy as np
import serial

clock = time.monotonic
# Capture at full HD. Keep the same aspect ratio for the control image.
W, H = 640, 360
CENTER = 320
ROTATE_180 = False
MIRROR = False
LEFT_GAIN, RIGHT_GAIN = 0.70, 0.70
SWAP_MOTORS = False
BASE, CURVE, MANUAL = 150, 130, 160
GAP_PWM = 145
RAMP = 710  # maximum PWM change per second before motor gain
STEERING = 0.68  # curve response per pixel
# Example only. Measure speed in cm/s at GAP_PWM on your floor.
GAP_CM, SPEED_CM_S = 10.0, 25.0
MIN_AREA = 90
MIN_SAT, MIN_VALUE = 100, 60
MANUAL_INNER = 100
MANUAL_PIVOT = 100
CENTER_NOISE = 1.5  # pixels in the 640-wide tracking image
STALE = 0.32
KERNEL = np.ones((3, 3), np.uint8)
ZERO = (0, 0)
KEYS = dict(w=(MANUAL, MANUAL), s=(-MANUAL, -MANUAL),
            a=(-MANUAL_PIVOT, MANUAL_PIVOT), d=(MANUAL_PIVOT, -MANUAL_PIVOT))


def clip(x, limit):
    return max(-limit, min(limit, x))


def vision(frame, previous=()):
    img = cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA)
    if ROTATE_180:
        img = cv2.flip(img, -1)
    if MIRROR:
        img = cv2.flip(img, 1)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, MIN_SAT, MIN_VALUE), (10, 255, 255))
    mask |= cv2.inRange(hsv, (170, MIN_SAT, MIN_VALUE), (179, 255, 255))
    mask[:24] = 0
    mask = cv2.medianBlur(mask, 3)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    keep = (stats[:, 4] >= MIN_AREA) & (stats[:, 2] >= 5) & (stats[:, 3] >= 5)
    keep[0] = False
    mask = keep[labels]
    # Follow one plausible strip in each horizontal band, starting nearby.
    # Separate runs are never averaged into an imaginary line between them.
    points = []
    ref = CENTER
    slope = 0.0
    corner = 0
    typical = 0
    for bottom in range(H, 24, -28):
        band = mask[bottom-28:bottom]
        active = np.count_nonzero(band, axis=0) >= 3
        edges = np.flatnonzero(np.diff(np.r_[False, active, False]))
        runs = [(a, b) for a, b in edges.reshape(-1, 2) if b-a >= 5]
        if not runs:
            continue
        y = bottom - 14
        if not points:
            ref = min(previous, key=lambda p: abs(p[1]-y))[0] if previous else CENTER
            reach = 125 if previous else 160
        else:
            dy = points[-1][1]-y
            ref = points[-1][0] + clip(slope*dy, 95)
            reach = min(155, 36+0.85*dy)
        # Reject jumps to unrelated red objects. Permit a larger offset
        # when there are several blank bands between successive dashes.
        runs = [(int(a),int(b)) for a,b in runs if b-a < 0.87*W
                and max(a-ref,ref-b,0) <= reach]
        if not runs:
            continue
        a, b = min(runs, key=lambda q: max(q[0]-ref, ref-q[1], 0)
                   - 0.12 * min(90, q[1]-q[0]))
        a, b = int(a), int(b)
        y = bottom - 14
        # A wide lateral arm near the incoming path suggests an L corner.
        if (b-a >= max(125, 1.55*typical) and y >= 108 and not corner
                and (points or b-a > 190)):
            delta = (b-ref) - (ref-a)
            if abs(delta) > 85 and a-100 <= ref <= b+100:
                corner = 1 if delta > 0 else -1
        if not typical:
            typical = b-a
        ref = (a+b-1)/2
        if points:
            slope = 0.5*slope + 0.5*clip((ref-points[-1][0])/dy, 1.7)
        points.append((ref, y, b-a))
    return img, points, corner


class Tracker:
    def __init__(self, gap):
        self.gap = gap
        self.last = None
        self.streak = 0
        self.path = ()
        self.pending = 0
        self.error = self.steer = 0
        self.trim = 0.0
        self.output = ZERO
        self.updated = None

    def step(self, points, arm, now):
        # Limit changes in each wheel speed. Stops always take priority.
        desired, label = self.plan(points, arm, now)
        dt = 0.04 if self.updated is None else now-self.updated
        self.updated = now
        if desired == ZERO:
            self.output = ZERO
        else:
            step = max(1, round(RAMP * min(0.065, dt)))
            # Preserve the desired arc while accelerating from rest.
            if min(desired) > 0 and max(self.output)+step < max(desired):
                scale = (max(self.output)+step)/max(desired)
                desired = tuple(round(v*scale) for v in desired)
            self.output = tuple(max(0, a+clip(b-a, step))
                                for a,b in zip(self.output, desired))
        return self.output, label

    def plan(self, points, arm, now):
        if not points:
            self.pending = 0
            if self.last is not None and self.streak >= 2 and now-self.last < self.gap:
                # Carry the arc across one short gap, gradually reducing it.
                fraction = (now-self.last)/self.gap
                d = round(clip(self.steer*(1-0.45*fraction), 60))
                return (GAP_PWM+d, GAP_PWM-d), "GAP"
            self.__init__(self.gap)
            return ZERO, "WAIT FOR RED"

        dt = 0.04 if self.last is None else min(0.12, max(0.01, now-self.last))
        self.last = now
        self.path = points
        self.streak += 1
        # Sample the same three distances even as the visible dashes change.
        # Interpolate across gaps, and never extrapolate beyond the last strip.
        ys = [p[1] for p in reversed(points)]
        xs = [p[0] for p in reversed(points)]
        near, mid, far = np.interp([290, 200, 95], ys, xs) - CENTER
        offset = 0.57*near + 0.30*mid + 0.13*far
        heading = clip(far-near, 170)
        raw = offset + 0.24*heading
        if self.streak == 1:
            self.error = raw
            self.pending = arm
            return ZERO, "CONFIRM RED"

        # A corner must persist and reach the middle of the image.
        # Steer toward it in a forward arc without reversing either side.
        sharp = arm and arm == self.pending and any(
            y >= 150 and width >= 125 and (x-CENTER)*arm > 35
            for x,y,width in points)
        self.pending = arm
        old = self.error
        self.error += dt/(0.042+dt)*(raw-old)
        e = self.error - clip(self.error, CENTER_NOISE)
        if abs(heading) < 22 and abs(e) < 32:
            self.trim = clip(self.trim + 0.18*e*dt, 10)
        else:
            self.trim *= 0.9
        # Small sustained offsets correct wheel mismatch. Damping limits wobble.
        gain = STEERING + 0.36*max(0, 1-abs(e)/50)
        aim = gain*e + self.trim + clip(0.012*(self.error-old)/dt, 15)
        aim = clip(aim, 103)
        if sharp:
            aim = arm*119
        tau = 0.032 if abs(aim)<abs(self.steer) or aim*self.steer<0 else 0.056
        self.steer += dt/(tau+dt)*(aim-self.steer)
        if abs(self.steer)<0.45:
            self.steer = 0
        d = self.steer
        speed = max(CURVE, BASE-0.25*abs(d))
        cmd = (int(round(min(235,speed+d))), int(round(min(235,speed-d))))
        label = "LEFT" if d < -0.5 else "RIGHT" if d > 0.5 else "FORWARD"
        return cmd, label


class Camera(threading.Thread):
    """Read continuously so a slow camera cannot block keys or motor stops."""
    def __init__(self, index, size):
        super().__init__(daemon=True)
        self.index, self.size = index, size
        self.latest = None
        self.done = threading.Event()

    def run(self):
        while not self.done.is_set():
            cap = None
            try:
                cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
                if not cap.isOpened():
                    raise OSError("Cannot open camera")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
                cap.set(cv2.CAP_PROP_FPS, 30)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                first = True
                while not self.done.is_set():
                    ok, frame = cap.read()
                    if not ok or frame is None:
                        raise OSError("Camera frame failed")
                    if first:
                        print("Actual capture size", frame.shape[1], "x", frame.shape[0])
                        first = False
                    self.latest = (clock(), frame)
            except (cv2.error, OSError) as exc:
                print("Camera retry:", exc)
            finally:
                self.latest = None
                if cap is not None:
                    cap.release()
            self.done.wait(1)


@contextmanager
def keyboard(path):
    if not path:
        matches = []
        for name in list_devices():
            with InputDevice(name) as dev:
                if {ecodes.KEY_W, ecodes.KEY_A, ecodes.KEY_S, ecodes.KEY_D,
                    ecodes.KEY_R, ecodes.KEY_T}.issubset(dev.capabilities().get(ecodes.EV_KEY, [])):
                    matches.append(name)
        if len(matches) != 1:
            raise RuntimeError("Select your local keyboard with --keyboard /dev/input/eventN: " + str(matches))
        path = matches[0]
    with InputDevice(path) as dev:
        print("Hold-to-drive keyboard:", dev.name, path)
        mapping = {getattr(ecodes, "KEY_" + k.upper()): k for k in "wasdrtq"}
        mapping[ecodes.KEY_SPACE] = " "
        previous = set(dev.active_keys())
        def read():
            nonlocal previous
            # Drain events and query actual held keys, not terminal auto-repeat.
            try:
                list(dev.read())
            except BlockingIOError:
                pass
            current = set(dev.active_keys())
            edges = ''.join(mapping[k] for k in current - previous if k in mapping)
            previous = current
            held = {mapping[k] for k in current if k in mapping}
            return edges, held
        yield read


def preview_available():
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        return False
    # Probe in a separate process because some GUI backends abort on bad DISPLAY.
    try:
        result = subprocess.run([sys.executable, "-c",
            "import cv2; cv2.namedWindow('Probe'); cv2.destroyAllWindows()"],
            timeout=6, stderr=subprocess.DEVNULL)
        return result.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def send(link, cmd):
    l, r = cmd
    l, r = round(clip(l*LEFT_GAIN, 255)), round(clip(r*RIGHT_GAIN, 255))
    if SWAP_MOTORS:
        l, r = r, l
    link.write(f"{l},{r}\n".encode("ascii"))
    reply = link.readline().strip()
    if reply != b"OK":
        raise OSError(f"Expected OK, received {reply!r}")


def disconnect(link):
    if link is not None:
        try:
            link.write(b"0,0\n")
        except OSError:
            pass
        finally:
            link.close()


class Controls:
    def __init__(self):
        self.auto = False
        self.held = set()
        self.armed = False

    def key(self, k, now):
        if k in ("r", " ", "t"):
            self.auto = k == "t"
            self.armed = False
            return True
        return False

    def manual(self, now):
        movement = self.held.intersection(KEYS)
        if " " in self.held:
            self.armed = False
            return ZERO
        if not movement:
            self.armed = True
            return ZERO
        if not self.armed:
            return ZERO
        if len(movement) == 1:
            return KEYS[next(iter(movement))]
        if movement == {"w", "a"}:
            return (MANUAL_INNER, MANUAL)
        if movement == {"w", "d"}:
            return (MANUAL, MANUAL_INNER)
        if movement == {"s", "a"}:
            return (-MANUAL, -MANUAL_INNER)
        if movement == {"s", "d"}:
            return (-MANUAL_INNER, -MANUAL)
        return ZERO


def main():
    p = argparse.ArgumentParser(description=__doc__)
    default_port = next((path for path in ("/dev/serial0", "/dev/ttyAMA0", "/dev/ttyS0")
                         if os.path.exists(path)), "/dev/serial0")
    p.add_argument("--port", default=default_port, help="Pi GPIO UART device")
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--resolution", choices=["1920x1080","1280x720","640x360"], default="1920x1080")
    p.add_argument("--gap", type=float, default=GAP_CM/SPEED_CM_S,
                   help="maximum blind driving seconds, 0 to 1")
    p.add_argument("--headless", action="store_true")
    p.add_argument("--dry-run", action="store_true", help="never open UART")
    p.add_argument("--keyboard", help="Local Linux keyboard /dev/input/eventN")
    args = p.parse_args()
    if not 0 <= args.gap <= 1:
        p.error("--gap must be between 0 and 1")
    show = not args.headless and preview_available()
    print("R manual | T track | WASD move (combine W/S with A/D) | Space stop | Q or Ctrl+C quit")
    print("DRY RUN" if args.dry_run else args.port, "Preview", show, "Gap", args.gap)
    camera = Camera(args.camera, tuple(map(int, args.resolution.split("x"))))
    print("Press R for manual or T for tracking. Start with wheels lifted.")
    camera.start()
    link = None
    control = Controls()
    tracker = Tracker(args.gap)
    retry = report = stamp = 0
    cmd, action = ZERO, "STOP"
    img = np.zeros((H,W,3), np.uint8)
    points = []
    try:
        with keyboard(args.keyboard) as read:
            while True:
                keys, held = read()
                control.held = held
                if show:
                    try:
                        cv2.waitKey(1)
                    except cv2.error:
                        show = False
                if "q" in keys:
                    break
                if " " in held:
                    keys = " "
                now = clock()
                for k in keys:
                    if control.key(k, now):
                        tracker = Tracker(args.gap)
                        cmd, action = ZERO, "STOP"
                        stamp = 0
                if not args.dry_run and link is None:
                    if now >= retry:
                        try:
                            link = serial.Serial(args.port, 9600, timeout=0.12,
                                                 write_timeout=0.12, exclusive=True)
                            link.reset_input_buffer()
                            send(link, ZERO)
                            print("ESP32 OK. Press T to track or use WASD.")
                        except OSError as exc:
                            print("UART retry:", exc)
                            disconnect(link)
                            link = None
                            retry = clock()+1
                    control = Controls()
                    cmd, action = ZERO, "UART WAIT"
                sample = camera.latest
                now = clock()
                if sample is None or now-sample[0] > STALE:
                    if stamp:
                        tracker = Tracker(args.gap)
                    stamp, points = 0, []
                    img.fill(0)
                    if control.auto:
                        cmd, action = ZERO, "CAMERA WAIT"
                elif stamp != sample[0]:
                    if stamp and sample[0]-stamp > STALE:
                        tracker = Tracker(args.gap)
                    stamp, frame = sample
                    try:
                        img, points, arm = vision(frame, tracker.path if control.auto else ())
                        if control.auto:
                            cmd, action = tracker.step(points, arm, stamp)
                    except cv2.error as exc:
                        print("Vision error:", exc)
                        tracker = Tracker(args.gap)
                        cmd, action = ZERO, "VISION ERROR"
                if not control.auto:
                    cmd, action = control.manual(clock()), "MANUAL"
                elif (clock()-stamp > STALE or
                      (action == "GAP" and clock()-tracker.last >= args.gap)):
                    cmd, action = ZERO, "WAIT"
                if link is not None:
                    try:
                        send(link, cmd)
                    except OSError as exc:
                        print("UART lost, returning to manual:", exc)
                        disconnect(link)
                        link = None
                        retry = clock()+1
                        control = Controls()
                        tracker = Tracker(args.gap)
                        cmd, action = ZERO, "UART WAIT"
                if link is None and not args.dry_run:
                    cmd, action = ZERO, "UART WAIT"
                status = f"{action}  L {cmd[0]}  R {cmd[1]}  bands {len(points)}"
                if now >= report:
                    print(status, flush=True)
                    report = now + 0.3
                if show:
                    try:
                        view = img.copy()
                        cv2.line(view,(CENTER,24),(CENTER,H-1),(255,160,0),1)
                        for x,y,_ in points:
                            cv2.circle(view,(round(x),y),4,(0,255,255),-1)
                        cv2.rectangle(view,(0,0),(W,23),(0,0,0),-1)
                        cv2.putText(view,status,(5,17),cv2.FONT_HERSHEY_SIMPLEX,
                                    0.5,(0,255,0),1)
                        cv2.imshow("Red track",view)
                        if cv2.getWindowProperty("Red track",cv2.WND_PROP_VISIBLE) < 1:
                            show = False
                    except cv2.error:
                        show = False
                    if not show:
                        control = Controls()
                if control.auto:
                    time.sleep(0.014)
                else:
                    # Non-motion pacing only; no fixed-duration key commands.
                    select.select([], [], [], 0.01)
    except KeyboardInterrupt:
        pass
    finally:
        disconnect(link)
        camera.done.set()
        camera.join(timeout=0.6)
        if show:
            cv2.destroyAllWindows()
        print("Control ended")


if __name__ == "__main__":
    main()
