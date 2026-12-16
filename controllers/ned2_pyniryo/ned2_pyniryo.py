"""A simulated Niryo Ned2 for PyNiryo programs.

Webots starts this file together with the world. It moves the simulated arm and answers the same commands
as the real robot, so a student's program runs here and on the Ned2 with only the IP address changed:

    robot = NiryoRobot("127.0.0.1")

controllerArgs of the robot in Webots:  --port 40001   --everyone (accept other computers as well)
"""
import sys
import traceback
from math import cos, pi, sin, tan

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(f"The simulator needs PyNiryo. Open a terminal, run\n    {sys.executable} -m pip install pyniryo\n"
             "and reload the world (Ctrl+Shift+R, on a Mac Cmd+Shift+R).\n"
             "Or choose another Python in Webots' preferences, under Python command.")

import kinematics as arm
from controller import Keyboard, Supervisor
from conveyor import PINS, Conveyor
from mirror import Mirror
from network import Server
from panel import Panel, address
from scene import Scene
from niryo_vision.enums import ObjectColor, ObjectShape
from niryo_vision.image_processing import MarkersNotFoundError, NoShapeFoundError, detect_object, post_process

HOME = [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]
OPEN, CLOSED = 0.0100, -0.0100          # finger positions in metres
FINGER_SPEED = 0.02                     # m/s
GRIP_FORCE = 6.0                        # newton
HELP = """Click into the 3D view, then use these keys:
  1 to 9   put this part on the first sheet, at a random place
  0        take all parts off the sheets
  G        put the last part between the jaws (gripper down at the table)
  S        push the first sheet a few millimetres, as if somebody bumped it; press again to put it back
  P        open the control panel in the web browser
  B        put the next part on the start of the conveyor belt, when there is one"""


class RobotError(Exception):
    """Sent to the student's program as NiryoRobotException."""


class Ned2(Supervisor):
    Error = RobotError

    def __init__(self):
        super().__init__()
        self.dt = int(self.getBasicTimeStep())
        self.panel = None
        self.motors = [self.getDevice(f"joint_{n}") for n in range(1, 7)]
        self.sensors = [self.getDevice(f"joint_{n}_sensor") for n in range(1, 7)]
        self.fingers = [self.getDevice(f"finger_{n}") for n in (1, 2)]
        self.finger_sensors = [self.getDevice(f"finger_{n}_sensor") for n in (1, 2)]
        for sensor in self.sensors + self.finger_sensors:
            sensor.enable(self.dt)
        self.camera = self.getDevice("camera")
        self.camera_period = max(self.dt, 64 // self.dt * self.dt)
        self.camera.enable(self.camera_period)
        self.led = self.getDevice("led_ring")
        self.keys = self.getKeyboard()
        self.keys.enable(self.dt * 4)
        self.random = np.random.default_rng()
        self.last_part = 1
        self.sheets_pushed = {}                     # sheet number: its place before somebody pushed it
        self.taught = {}                            # workspace name: where it was taught, ("sheet", 1) or ("belt", 1)

        self.speed = 100
        self.tcp = arm.matrix(*arm.GRIPPER_TCP)
        self.tcp_values = list(arm.GRIPPER_TCP)
        self.tcp_on = True
        self.home = list(HOME)
        self.collision = False
        self.learning_mode = False
        self.picture_settings = [1.0, 1.0, 1.0]     # brightness, contrast, saturation
        self.inputs = {f"DI{n}": False for n in range(1, 6)}
        self.outputs = {f"DO{n}": False for n in range(1, 5)}
        self.analog = {"AI1": 0.0, "AI2": 0.0, "AO1": 0.0, "AO2": 0.0}
        self.poses, self.trajectories, self.workspaces, self.frames = {}, {}, {}, {}

        self.belts = {}
        self.mirror = Mirror()
        self.step(self.dt)
        self.goal = np.array([sensor.getValue() for sensor in self.sensors])
        self.scene = Scene(self)
        self.teach_all()
        self.follow([self.goal, HOME])
        self.move_fingers(OPEN)
        self.table_changed()
        self.commands = {name[4:].upper(): getattr(self, name) for name in dir(self) if name.startswith("cmd_")}

    # ------------------------------------------------------------------ time and movement
    def tick(self):
        if self.step(self.dt) == -1:
            sys.exit(0)
        if self.belts:
            spots, tool = self.part_spots(), self.tool_place()
            for belt in self.belts.values():
                belt.step(spots, tool)
        real = self.mirror.latest()
        if real:                            # following a real robot: show its joint angles
            self.goal = np.clip(real, [low for low, _ in arm.LIMITS], [high for _, high in arm.LIMITS])
            for motor, value in zip(self.motors, self.goal):
                motor.setPosition(float(value))
        if self.panel:
            self.panel.poll()

    def wait(self, seconds):
        end = self.getTime() + seconds
        while self.getTime() < end:
            self.tick()

    def joints(self):
        return np.array([sensor.getValue() for sensor in self.sensors])

    def tool_place(self):
        """Where the tool tip is in the world."""
        at = arm.forward(self.joints(), self.tcp)[:3, 3]
        return np.array(self.getSelf().getOrientation()).reshape(3, 3) @ at + self.getSelf().getPosition()

    def follow(self, points):
        """Move through these joint positions without stopping. Raises RobotError when something is in the way."""
        duration, at = arm.timed_path(points, self.speed)
        start, stuck = self.getTime(), 0.0
        while True:
            t = self.getTime() - start
            before, self.goal = self.goal, at(t)
            for motor, value in zip(self.motors, self.goal):
                motor.setPosition(float(value))
            self.tick()
            behind = np.abs(self.joints() - before).max()
            stuck = stuck + self.dt / 1000 if behind > 0.025 else 0.0
            if stuck > 0.1:
                self.goal = self.joints()
                for motor, value in zip(self.motors, self.goal):
                    motor.setPosition(float(value))
                self.collision = True
                raise RobotError("Command has been aborted due to a collision or a motor not able to follow the "
                                 "given trajectory")
            if t >= duration and (behind < 0.001 or t > duration + 0.5):
                return

    def check_free(self):
        """May the arm be moved from the panel now?"""
        if self.collision:
            raise RobotError("The arm has hit something. Clear the collision first.")
        if self.mirror.on:
            raise RobotError(f"The simulator is following the real robot at {self.mirror.ip}, so it takes no moves. "
                             "Stop following in the control panel first.")

    def drive(self, joints_at, rate, held):
        """Move steadily for as long as `held()` says so: the panel's buttons while they are pressed.

        `joints_at(s)` gives the joint angles after s metres (or radians) of the way, or None where the arm
        cannot go. `rate` is the speed along the way. Returns why it stopped early, or None.
        """
        self.check_free()
        dt = self.dt / 1000
        fastest = arm.MAX_SPEED * 0.5 * dt          # per step, as in a programmed move at 100 %
        gain = rate * dt / 0.2                      # reaches full speed in 0.2 s, brakes in 0.1 s
        s = speed = stuck = 0.0
        while True:
            speed = min(rate, speed + gain) if held() else speed - 2 * gain
            if speed <= 0:
                return None
            step = speed * dt
            joints = joints_at(s + step)
            if joints is not None:
                over = (np.abs(joints - self.goal) / fastest).max()
                if over > 1:                        # near a singularity the joints would have to race: go slower
                    step /= over
                    joints = joints_at(s + step) if over < 20 else None
            if joints is None:
                return "The arm cannot go further this way: end of its reach or a joint at its limit."
            s += step
            stuck = self.one_step(joints, stuck)

    def one_step(self, joints, stuck):
        """Send the joints there and let one simulation step pass. `stuck`: for how long the arm has been behind."""
        before, self.goal = self.goal, joints
        for motor, value in zip(self.motors, self.goal):
            motor.setPosition(float(value))
        self.tick()
        stuck = stuck + self.dt / 1000 if np.abs(self.joints() - before).max() > 0.025 else 0.0
        if stuck > 0.1:
            self.goal = self.joints()
            for motor, value in zip(self.motors, self.goal):
                motor.setPosition(float(value))
            self.collision = True
            raise RobotError("The arm has hit something and stopped.")
        return stuck

    def chase(self, wanted, blocked):
        """Follow a place that keeps changing: the gripper while it is dragged in the 3D view.

        `wanted()` gives the pose to go to and whether it is the last one, or None to stop. Where the arm cannot go
        straight to it, it slides along the edge of its reach. `blocked(True)` is called while it cannot get closer.
        """
        self.check_free()
        dt = self.dt / 1000
        fastest = arm.MAX_SPEED * 0.5 * dt          # per step, as in a programmed move at 100 %
        here = arm.forward(self.goal, self.tcp)
        speed, spin = np.zeros(3), np.zeros(3)      # m/s and rad/s
        stuck = waiting = idle = 0.0
        nearest = 9.0                               # after the mouse was let go: the shortest way that was left

        def limited(now, want, most, gain):
            want = want * min(1.0, most / max(np.linalg.norm(want), 1e-9))
            change = want - now
            return now + change * min(1.0, gain * dt / max(np.linalg.norm(change), 1e-9))

        def joints_to(shift, turn):
            """Joint angles for this small step, and the pose after it. None where the arm cannot go."""
            for _ in range(3):
                place, angle = here.copy(), np.linalg.norm(turn)
                place[:3, 3] += shift
                if angle > 1e-9:
                    place[:3, :3] = axis_turn(turn, angle) @ here[:3, :3]
                if any(not arm.BOX[a][0] <= v <= arm.BOX[a][1] for a, v in zip("xyz", place[:3, 3])):
                    return None
                joints = arm.inverse(place, self.goal, self.tcp, only_near=True)
                over = 99 if joints is None else (np.abs(joints - self.goal) / fastest).max()
                if over <= 1:
                    return joints, place
                if over > 20:                       # out of reach, or the arm would have to turn itself over
                    return None
                shift, turn = shift / (over * 1.05), turn / (over * 1.05)       # near a singularity: go slower
            return None

        while True:
            target, last = wanted() or (None, True)
            way = turn = np.zeros(3)
            if target is not None:
                way, turn = target[:3, 3] - here[:3, 3], arm._turn(target[:3, :3] @ here[:3, :3].T)
            left = np.linalg.norm(way) + 0.1 * np.linalg.norm(turn)
            if not last:
                nearest, idle = 9.0, 0.0
            elif left < nearest - 0.001:
                nearest, idle = left, 0.0
            else:
                idle += dt
            if idle > 0.25:                         # there, or as near as the arm gets
                way = turn = np.zeros(3)
            speed, spin = limited(speed, 5 * way, 0.25, 1.5), limited(spin, 5 * turn, 1.2, 8.0)
            if last and (target is None or idle > 0.25) and np.linalg.norm(speed) < 0.002 and np.linalg.norm(spin) < 0.01:
                return
            out = np.array([here[0, 3], here[1, 3], 0.0]) / max(np.hypot(here[0, 3], here[1, 3]), 1e-6)
            flat = speed * (1, 1, 0)
            ways = [(speed, spin), (speed, 0 * spin), (flat - out * (flat @ out) + (0, 0, speed[2]), 0 * spin),
                    (flat - out * (flat @ out), 0 * spin), (np.array([0, 0, speed[2]]), 0 * spin), (0 * speed, spin)]
            found = None
            for n, (along, round_) in enumerate(ways):
                if n and np.linalg.norm(along) < 1e-4 and np.linalg.norm(round_) < 1e-3:
                    continue
                found = joints_to(along * dt, round_ * dt)
                if found:
                    break
            joints = self.goal
            if found:
                joints, here = found
                if n:
                    speed, spin = along.astype(float), round_.astype(float)
            else:
                speed, spin = np.zeros(3), np.zeros(3)
            waiting = waiting + dt if not found or n else 0.0
            blocked(waiting > 0.05)
            stuck = self.one_step(joints, stuck)

    def check_joints(self, joints):
        if len(joints) != 6:
            raise RobotError("Six joint angles are needed")
        for n, (value, (low, high)) in enumerate(zip(joints, arm.LIMITS), 1):
            if not low <= value <= high:
                raise RobotError(f"joint_{n} not in range ({low:.2f}, {high:.2f}), {value:.3f} provided")

    def check_pose(self, target):
        for axis, value in zip("xyz", target[:3, 3]):
            low, high = arm.BOX[axis]
            if not low <= value <= high:
                hint = " Positions are in metres, not millimetres." if abs(value) > 5 else ""
                raise RobotError(f"{axis} not in range ( {low} , {high} ), {value:.3f} provided.{hint}")

    def solve(self, target, start):
        self.check_pose(target)
        joints = arm.inverse(target, start, self.tcp)
        if joints is None:
            x, y, z, roll, pitch, yaw = arm.pose(target)
            raise RobotError(f"The arm cannot reach x {x:.3f}, y {y:.3f}, z {z:.3f} with roll {roll:.2f}, pitch "
                             f"{pitch:.2f}, yaw {yaw:.2f}. It is too far away, too close, or the direction of the "
                             "gripper is not possible there.")
        return joints

    def go(self, where, linear=False):
        """`where` is a 4x4 pose or a list of six joint angles."""
        if self.collision:
            raise RobotError("The arm has hit something. Call robot.clear_collision_detected() first.")
        if self.mirror.on:
            raise RobotError(f"The simulator is following the real robot at {self.mirror.ip}, so it takes no moves. "
                             "Stop following in the control panel first.")
        if not isinstance(where, np.ndarray) or where.shape != (4, 4):
            self.check_joints(where)
            self.follow([self.goal, where])
        elif not linear:
            self.follow([self.goal, self.solve(where, self.goal)])
        else:
            self.follow(self.straight_line(where))

    def straight_line(self, target):
        self.check_pose(target)
        start = arm.forward(self.goal, self.tcp)
        turn = arm._turn(target[:3, :3] @ start[:3, :3].T)
        angle = np.linalg.norm(turn)
        pieces = int(max(np.linalg.norm(target[:3, 3] - start[:3, 3]) / 0.004, angle / 0.04, 1)) + 1
        points = [self.goal]
        for n in range(1, pieces + 1):
            part = n / pieces
            m = np.eye(4)
            m[:3, :3] = axis_turn(turn, angle * part) @ start[:3, :3]
            m[:3, 3] = start[:3, 3] + part * (target[:3, 3] - start[:3, 3])
            joints = arm.inverse(m, points[-1], self.tcp, only_near=True)
            if joints is None or np.abs(joints - points[-1]).max() > 0.5:
                raise RobotError(f"No straight line to this position: the arm gets stuck after {100 * part:.0f} % of "
                                 "the way (end of its reach, a joint limit, or a singularity). Try linear=False.")
            points.append(joints)
        return points

    # ------------------------------------------------------------------ gripper
    def finger_positions(self):
        return np.array([sensor.getValue() for sensor in self.finger_sensors])

    def move_fingers(self, position):
        """Both jaws move together until they arrive or press on something."""
        for finger in self.fingers:
            finger.setAvailableForce(GRIP_FORCE)
            finger.setVelocity(FINGER_SPEED)
            finger.setPosition(position)
        end, still = self.getTime() + 3.0, 0
        last = self.finger_positions()
        while self.getTime() < end and still < 12:
            self.tick()
            now = self.finger_positions()
            still = still + 1 if np.abs(now - last).max() < 2e-6 else 0
            last = now
        if np.abs(last - position).max() > 0.0005 and position < 0:
            # The real jaws share one motor, so they can't be pushed aside: one holds its place, the other presses.
            self.fingers[0].setAvailableForce(20)
            self.fingers[0].setPosition(float(last[0]))
        self.wait(0.15)

    def grasp(self):
        self.move_fingers(CLOSED)

    def release(self):
        self.move_fingers(OPEN)

    def pick(self, where):
        above = self.above(where)
        self.release()
        self.go(above)
        self.go(where)
        self.grasp()
        self.go(above)

    def place(self, where):
        above = self.above(where)
        self.go(above)
        self.go(where)
        self.release()
        self.go(above)

    def above(self, where):
        m = where.copy() if isinstance(where, np.ndarray) else arm.forward(where, self.tcp)
        m[2, 3] += 0.05
        return m

    # ------------------------------------------------------------------ poses, frames and the sheet
    def frame(self, name):
        if name in ("", "world", "base_link", None):
            return np.eye(4)
        if name == "TCP":
            return arm.forward(self.goal, self.tcp)
        if name not in self.frames:
            raise RobotError(f"There is no frame called {name!r}. Known: {sorted(self.frames)}")
        return self.frames[name]["matrix"]

    def read_pose(self, d):
        if isinstance(d, (list, tuple)):
            return arm.matrix(*map(float, d[:6]))
        info = d.get("metadata", {})
        m = arm.matrix(*(float(d[key]) for key in ("x", "y", "z", "roll", "pitch", "yaw")))
        if info.get("length_unit") == "MILLIMETERS":
            m[:3, 3] /= 1000
        return self.frame(info.get("frame", "")) @ m

    def read_place(self, d):
        """A joint position or a pose, as PyNiryo sends it."""
        if isinstance(d, dict) and (d.get("obj_type") == "JOINTS" or "joint_0" in d or "joint_1" in d):
            return [float(d[key]) for key in sorted(key for key in d if key.startswith("joint_"))]
        return self.read_pose(d)

    @staticmethod
    def frame_from_points(origin, on_x, on_y):
        origin, x, y = np.array(origin, float), np.subtract(on_x, origin), np.subtract(on_y, origin)
        z = np.cross(x, y)
        if np.linalg.norm(z) < 1e-9:
            raise RobotError("Frame can't be created because 3 points are aligned")
        y = np.cross(z, x)
        m = np.eye(4)
        m[:3, :3] = np.stack([v / np.linalg.norm(v) for v in (x, y, z)]).T
        m[:3, 3] = origin
        return m

    def save_workspace(self, name, points):
        points = [list(map(float, point[:3])) for point in points]
        self.workspaces[name] = points
        self.frames[name] = {"matrix": self.frame_from_points(points[0], points[3], points[1]), "text": "",
                             "workspace": True}

    def first_sheet(self):
        if not self.scene.nodes["sheet"]:
            raise RobotError("There is no sheet on the table.")
        return min(self.scene.nodes["sheet"])

    def teach(self, kind, n, name=None, points=None):
        """Save the four markers of a sheet or of a conveyor as its workspace. Without `points` the simulator takes their
        true places, as if somebody had touched them perfectly. A new name replaces the old one."""
        scene = self.scene
        if name and name != scene.name(kind, n):
            self.check_name(kind, n, name)
            scene.names.pop((kind, n), None)
            if name != scene.name(kind, n):
                scene.names[kind, n] = name
        name = scene.name(kind, n)
        for old in [old for old, target in self.taught.items() if target == (kind, n) and old != name]:
            self.forget_workspace(old)
        self.save_workspace(name, points or scene.markers(kind, n))
        self.taught[name] = (kind, n)
        if kind == "sheet":
            self.sheets_pushed.pop(n, None)

    def check_name(self, kind, n, name):
        """Raise an error when this sheet or conveyor can't have this name for its workspace."""
        scene = self.scene
        if name in [scene.name(*other) for other in scene.targets() if other != (kind, n)]:
            raise RobotError(f"Another object on the table has the workspace {name} already. Choose another name.")
        if name in (f"{letter}{k}" for letter in "WC" for k in range(1, 5)) and name != f"{'W' if kind == 'sheet' else 'C'}{n}":
            raise RobotError(f"{name} is the usual name of another object. Choose another name.")

    def teach_all(self):
        for target in self.scene.targets():
            self.teach(*target)

    def forget_workspace(self, name):
        for known in (self.workspaces, self.frames, self.taught):
            known.pop(name, None)

    def workspace_error(self, name):
        """How far the workspace is from the nearest four markers on the table, in mm (the worst marker), or None."""
        points = np.array(self.workspaces[name])
        far = [np.linalg.norm(points - np.array(self.scene.markers(*target)), axis=1).max() for target in self.scene.targets()]
        return round(float(min(far)) * 1000, 1) if far and min(far) < 0.10 else None

    def workspace(self, name):
        if name not in self.workspaces:
            raise RobotError(f"There is no workspace called {name!r}. Known: {sorted(self.workspaces)}")
        return [np.array(point) for point in self.workspaces[name]]

    def spot_on_sheet(self, name, height, x, y, turn):
        p = self.workspace(name)
        place = self.frames[name]["matrix"] @ arm.matrix(np.linalg.norm(p[3] - p[0]) * y,
                                                         np.linalg.norm(p[1] - p[0]) * x, 0, 0, 0, -turn)
        roll, pitch, yaw = arm.pose(place)[3:]
        middle = np.mean(p, axis=0)
        centre = 0.0
        if abs(middle[1]) > abs(middle[0]) and abs(middle[1]) > 0.05:
            centre = pi / 2 if middle[1] > 0 else -pi / 2
        yaw += pi if yaw < centre - pi / 2 else -pi if yaw > centre + pi / 2 else 0
        at = place[:3, 3]
        # The gripper points straight down: 1.5708, as in the robot's own software
        return [*map(float, at + place[:3, 2] * height), roll, pitch + 1.5708, yaw]

    # ------------------------------------------------------------------ camera
    def picture(self):
        self.wait(2.1 * self.camera_period / 1000)          # a fresh picture, not one from before the stop
        return self.picture_now()

    def picture_now(self):
        data = np.frombuffer(self.camera.getImage(), np.uint8)
        image = data.reshape(self.camera.getHeight(), self.camera.getWidth(), 4)[:, :, :3].copy()
        return post_process(image, *self.picture_settings)

    def look_for(self, name, shape, color):
        p = self.workspace(name)
        ratio = np.linalg.norm(p[1] - p[0]) / np.linalg.norm(p[3] - p[0])
        picture = self.picture()
        seen = [self.scene.name(*target) for target, count in self.markers_in_view().items() if count]
        if len(seen) > 1:                   # Niryo's image processing takes any markers it finds, see niryo_vision/markers.py
            self.say(f"Camera: markers of {' and '.join(seen)} are in the picture, and the image processing mixes them up. "
                     "Look from a place where the camera sees one workspace only.")
        try:
            found = detect_object(picture, ObjectColor[color], ObjectShape[shape], ratio)
        except MarkersNotFoundError:
            self.say("Camera: not all four markers of the workspace are visible.")
        except NoShapeFoundError:
            self.say(f"Camera: the workspace is visible, but no part fits (shape {shape}, color {color}).")
        else:
            return found
        return None

    def say(self, text):
        """For the person at the computer: in Webots' console, and in the panel while a program runs there."""
        print(text)
        if self.panel:
            self.panel.hint(text)

    def camera_place(self, joints=None):
        """Where the camera is, seen from the base (4 x 4; it looks along its x axis), now or for other joint angles."""
        node, now = self.getFromDevice(self.camera._tag), np.eye(4)
        now[:3, :3] = self.scene.base.T @ np.array(node.getOrientation()).reshape(3, 3)
        now[:3, 3] = self.scene.base.T @ (np.array(node.getPosition()) - self.scene.spot)
        if joints is None:
            return now
        hand = lambda q: arm.forward([*q[:5], 0.0], np.eye(4))      # the camera sits on the wrist, in front of joint 6
        return hand(joints) @ np.linalg.inv(hand(self.joints())) @ now

    def markers_in_view(self, place=None, edge=0):
        """("sheet", 1) or ("belt", 1): how many of its markers are in the camera's picture, at least `edge` pixels from its border."""
        back = np.linalg.inv(self.camera_place() if place is None else place)
        half_width, half_height = self.camera.getWidth() / 2, self.camera.getHeight() / 2
        scale, seen = half_width / tan(self.camera.getFov() / 2), {}
        for target in self.scene.targets():
            points = [(back @ [*marker, 1.0])[:3] for marker in self.scene.markers(*target)]
            seen[target] = sum(bool(x > 0.01 and abs(y / x) * scale < half_width - edge and abs(z / x) * scale < half_height - edge)
                               for x, y, z in points)
        return seen

    def view_of(self, target):
        """Joint angles from which the camera sees all four of these markers and none of the others, or None."""
        x, y, z = np.mean(self.scene.markers(*target), axis=0)
        far, way = np.hypot(x, y), np.arctan2(y, x)
        tries = sorted(((back, side, z + height) for back in (0.04, 0.08, 0.12, 0.16, 0.20) for side in (0.0, 0.05, -0.05, 0.10, -0.10)
                        for height in (0.35, 0.30, 0.25, 0.22)),
                       key=lambda t: abs(t[0] - 0.12) + abs(t[1]) + abs(t[2] - z - 0.35))
        for back, side, height in tries:
            at = np.array([[cos(way), -sin(way)], [sin(way), cos(way)]]) @ [far - back, side]
            q = arm.inverse(arm.matrix(*at, height, 0.0, 1.5708, way), self.goal, self.tcp)
            if q is None:
                continue
            place = self.camera_place(q)
            if self.markers_in_view(place, 25)[target] == 4 and not any(
                    count for other, count in self.markers_in_view(place, -15).items() if other != target):
                return q
        return None

    def target(self, kind, n):
        """Check that there is such an object with markers on the table."""
        if (kind, self.scene.number(kind, n)) not in self.scene.targets():
            raise RobotError(f"Conveyor {n} has no markers. Clip them on first.")
        return kind, n

    def look_at(self, kind, n):
        """Move the arm to where the camera sees these four markers and no others. Returns the pose."""
        joints = self.view_of(self.target(kind, n))
        if joints is None:
            raise RobotError(f"Found no place from which the camera sees all four markers of {self.scene.name(kind, n)} and no others. "
                             "Move the workspaces further apart, or this one closer to the robot.")
        self.go(joints)
        try:
            detect_object(self.picture(), ObjectColor.ANY, ObjectShape.ANY, 1.0)
        except MarkersNotFoundError:
            raise RobotError(f"The camera can't find all four markers of {self.scene.name(kind, n)}. Is a part lying on one of them?") from None
        except NoShapeFoundError:
            pass
        return arm.pose(arm.forward(joints, self.tcp))

    def part_on_sheet(self, name, height, shape, color):
        found = self.look_for(name, shape, color)
        return found, found and self.spot_on_sheet(name, height, found.x, found.y, found.yaw)

    # ------------------------------------------------------------------ the table, changed by the "hand" of the user
    def table_changed(self):
        """Something was added, moved or removed: see scene.py."""
        belts = self.scene.nodes["belt"]
        self.belts = {n: self.belts[n] if n in self.belts and self.belts[n].node is node else Conveyor(self, n)
                      for n, node in belts.items()}
        for belt in self.belts.values():
            belt.moved()
        for n, pin in PINS.items():
            if n not in belts:
                self.inputs[pin] = False            # nothing is connected there
        targets = self.scene.targets()
        for name in [name for name, target in self.taught.items() if target not in targets]:
            self.forget_workspace(name)

    def part_spots(self):
        return {n: np.array(node.getPosition()) for n, node in self.scene.nodes["part"].items()}

    def next_part(self):
        """The part after the last one, leaving out parts that lie on a belt."""
        on_belt = {n for belt in self.belts.values() for n, _, _ in belt.parts_on_belt(self.part_spots())}
        free = [n for n in sorted(self.scene.nodes["part"]) if n not in on_belt]
        if not free:
            raise RobotError("There is no other part. Add one, or take one from the belt.")
        return next((n for n in free if n > self.last_part), free[0])

    def put_part(self, n, x, y, turn):
        self.scene.put("part", self.scene.number("part", n), x, y, np.degrees(turn))
        self.last_part = n

    def clear_sheet(self):
        """Park all parts in a row on the table, away from sheets and belts."""
        parts = sorted(self.scene.nodes["part"])
        for n, spot in zip(parts, self.scene.free_spots(len(parts), parts)):
            self.put_part(n, *spot, 0.0)
        self.last_part = parts[0] if parts else 1

    def part_at_random(self, n, sheet=None):
        p = self.scene.markers("sheet", sheet or self.first_sheet())
        others = [self.scene.place("part", other)[:2] for other in self.scene.nodes["part"] if other != n]
        for _ in range(200):
            x, y = self.random.uniform(0.15, 0.85, 2)
            at = p[0] + x * (p[1] - p[0]) + y * (p[3] - p[0])
            if all(np.hypot(*np.subtract(at[:2], other)) > 0.05 for other in others):
                break
        self.put_part(n, at[0], at[1], self.random.uniform(-pi, pi))

    def part_between_jaws(self, n):
        at = arm.pose(arm.forward(self.joints(), self.tcp))
        if at[2] > self.scene.surface(*at[:2]) + 0.02 or self.finger_positions().min() < 0.005:
            raise RobotError("Open the gripper and move it down first, to less than 2 cm above the table, sheet or belt.")
        self.put_part(n, at[0], at[1], at[5])

    def push_sheet(self, n=None):
        """The robot does not notice this: its workspace stays where it was taught."""
        n = n or self.first_sheet()
        back = self.sheets_pushed.pop(n, None)
        if back:
            self.scene.put("sheet", n, *back)
        else:
            x, y, _, turn = self.scene.place("sheet", n)
            direction, length = self.random.uniform(-pi, pi), self.random.uniform(0.006, 0.012)
            self.scene.put("sheet", n, x + length * cos(direction), y + length * sin(direction), turn)
            self.sheets_pushed[n] = (x, y, turn)
        print("The sheet is back in its place." if back else "Somebody pushed the sheet.")

    def read_keys(self):
        key = self.keys.getKey()
        if key == -1 or key == getattr(self, "held_key", None):
            self.held_key = key
            return
        self.held_key = key
        if key & Keyboard.KEY and chr(key & Keyboard.KEY) in "0123456789GSBP" and key < 128:
            try:
                self.key_pressed(chr(key))
            except RobotError as error:
                print(error)

    def key_pressed(self, name):
        if name == "0":
            self.clear_sheet()
        elif name == "G":
            self.part_between_jaws(self.last_part)
        elif name == "S":
            self.push_sheet()
        elif name == "P":
            import webbrowser
            webbrowser.open(address(self.getName()))
        elif name == "B":
            if not self.belts:
                raise RobotError("There is no conveyor belt on the table. Add one in the control panel, under Table.")
            self.belts[min(self.belts)].put_part(self.next_part())
        else:
            self.part_at_random(self.scene.number("part", int(name)))

    # ------------------------------------------------------------------ the robot's commands
    def cmd_handshake(self, version):
        return [{}]

    def cmd_calibrate(self, mode):
        pass

    def cmd_get_learning_mode(self):
        return [self.learning_mode]

    def cmd_set_learning_mode(self, on):
        self.learning_mode = on == "TRUE"

    def cmd_set_arm_max_velocity(self, percent):
        if not 0 < percent <= 100:
            raise RobotError("The speed must be between 1 and 100 percent")
        self.speed = percent

    def cmd_set_jog_control(self, on):
        pass

    def cmd_get_collision_detected(self):
        return [self.collision]

    def cmd_clear_collision_detected(self):
        self.collision = False

    # moving
    def cmd_get_joints(self):
        return [float(v) for v in self.joints()]

    def cmd_get_pose(self):
        return arm.pose(arm.forward(self.joints(), self.tcp))

    def cmd_get_pose_quat(self):
        m = arm.forward(self.joints(), self.tcp)
        turn = arm._turn(m[:3, :3])
        angle = np.linalg.norm(turn)
        axis = turn / angle if angle > 1e-9 else np.zeros(3)
        return [float(v) for v in (*m[:3, 3], *(axis * sin(angle / 2)), cos(angle / 2))]

    def cmd_move(self, place, linear="FALSE"):
        place = self.read_place(place)
        if linear == "TRUE" and not isinstance(place, np.ndarray):
            raise RobotError("The robot can only do a linear move with a pose, not with joints")
        self.go(place, linear == "TRUE")

    def cmd_move_joints(self, *joints):
        self.go([float(v) for v in joints])

    def cmd_move_pose(self, *values):
        self.go(self.frame(values[6] if len(values) > 6 else "") @ self.read_pose(values[:6]))

    def cmd_move_linear_pose(self, *values):
        self.go(self.frame(values[6] if len(values) > 6 else "") @ self.read_pose(values[:6]), True)

    def cmd_shift_pose(self, axis, value, linear="FALSE"):
        now = arm.pose(arm.forward(self.goal, self.tcp))
        now[["X", "Y", "Z", "ROLL", "PITCH", "YAW"].index(axis)] += float(value)
        self.go(arm.matrix(*now), linear == "TRUE")

    def cmd_shift_linear_pose(self, axis, value):
        self.cmd_shift_pose(axis, value, "TRUE")

    def cmd_move_relative(self, offset, frame="world", linear=False):
        base = self.frame(frame)
        now = arm.pose(np.linalg.inv(base) @ arm.forward(self.goal, self.tcp))
        self.go(base @ arm.matrix(*np.add(now, offset)), linear)

    def cmd_move_linear_relative(self, offset, frame="world"):
        self.cmd_move_relative(offset, frame, True)

    def cmd_jog(self, shift, frame="world"):
        if isinstance(shift, dict) and shift.get("obj_type") == "JOINTS":
            self.cmd_jog_joints(*(shift[key] for key in sorted(key for key in shift if key.startswith("joint_"))))
        else:
            self.cmd_move_relative([float(shift[key]) for key in ("x", "y", "z", "roll", "pitch", "yaw")], frame)

    def cmd_jog_joints(self, *shift):
        self.go([float(v) for v in self.goal + np.array(shift, float)])

    def cmd_jog_pose(self, *shift):
        self.cmd_move_relative([float(v) for v in shift])

    def cmd_move_to_home_pose(self):
        self.go(self.home)

    def cmd_get_home_pose(self):
        return list(self.home)

    def cmd_set_home_pose(self, place):
        self.home = self.read_place(place)

    def cmd_reset_home_pose(self):
        self.home = list(HOME)

    def cmd_forward_kinematics(self, joints):
        x, y, z, roll, pitch, yaw = arm.pose(arm.forward(self.read_place(joints), self.tcp))
        return [pose_dict([x, y, z, roll, pitch, yaw])]

    def cmd_inverse_kinematics(self, target):
        joints = self.solve(self.read_pose(target), self.goal)
        return [{**{f"joint_{n}": float(v) for n, v in enumerate(joints)}, "metadata": {"version": 1}}]

    # saved poses and trajectories (kept until the world is closed or reloaded)
    def cmd_get_pose_saved(self, name):
        return [pose_dict(self.saved(self.poses, name, "pose"))]

    def cmd_save_pose(self, name, *values):
        self.poses[name] = arm.pose(self.read_pose(values[0] if len(values) == 1 else values))

    def cmd_delete_pose(self, name):
        self.saved(self.poses, name, "pose")
        del self.poses[name]

    def cmd_get_saved_pose_list(self):
        return [sorted(self.poses)]

    @staticmethod
    def saved(where, name, kind):
        if name not in where:
            raise RobotError(f"There is no {kind} called {name!r}. Known: {sorted(where)}")
        return where[name]

    def cmd_execute_trajectory(self, places, smoothing=0.0):
        for place in [self.read_place(place) for place in places]:
            self.go(place)

    def cmd_execute_trajectory_from_poses(self, poses, smoothing=0.0):
        self.cmd_execute_trajectory(poses)

    def cmd_execute_trajectory_from_poses_and_joints(self, places, kinds, smoothing=0.0):
        for place, kind in zip(places, kinds):
            self.go([float(v) for v in place] if kind == "joints" else self.read_pose(place))

    def cmd_save_trajectory(self, points, name, text=""):
        self.trajectories[name] = [p if isinstance(p, list) else self.read_place(p) for p in points]

    def cmd_get_trajectory_saved(self, name):
        return [[{**{f"joint_{n}": v for n, v in enumerate(p)}, "metadata": {"version": 1}}
                 for p in self.saved(self.trajectories, name, "trajectory")]]

    def cmd_get_saved_trajectory_list(self):
        return [sorted(self.trajectories)]

    def cmd_execute_registered_trajectory(self, name):
        points = self.saved(self.trajectories, name, "trajectory")
        self.go(points[0])
        self.follow(points)

    def cmd_delete_trajectory(self, name):
        self.saved(self.trajectories, name, "trajectory")
        del self.trajectories[name]

    def cmd_clean_trajectory_memory(self):
        self.trajectories.clear()

    # frames
    def cmd_get_saved_dynamic_frame_list(self):
        return [sorted(self.frames), [self.frames[name]["text"] for name in sorted(self.frames)]]

    def cmd_get_saved_dynamic_frame(self, name):
        frame = self.saved(self.frames, name, "frame")
        return [name, frame["text"], frame["matrix"].tolist()]

    def cmd_save_dynamic_frame_from_poses(self, name, text, origin, on_x, on_y, of_workspace="FALSE"):
        points = [self.read_pose(p)[:3, 3] for p in (origin, on_x, on_y)]
        self.frames[name] = {"matrix": self.frame_from_points(*points), "text": text, "workspace": False}

    def cmd_save_dynamic_frame_from_points(self, name, text, origin, on_x, on_y, of_workspace="FALSE"):
        self.frames[name] = {"matrix": self.frame_from_points(origin, on_x, on_y), "text": text, "workspace": False}

    def cmd_edit_dynamic_frame(self, name, new_name, text):
        self.saved(self.frames, name, "frame")
        self.frames[new_name] = {**self.frames.pop(name), "text": text}

    def cmd_delete_dynamic_frame(self, name, of_workspace="FALSE"):
        if self.saved(self.frames, name, "frame")["workspace"]:
            raise RobotError("Can't remove a dynamic frame which belong to a workspace")
        del self.frames[name]

    # gripper
    def cmd_update_tool(self):
        pass

    def cmd_get_current_tool_id(self):
        return ["GRIPPER_1"]

    def cmd_grasp_with_tool(self):
        self.grasp()

    def cmd_release_with_tool(self):
        self.release()

    def cmd_open_gripper(self, *speed_and_force):
        self.release()

    def cmd_close_gripper(self, *speed_and_force):
        self.grasp()

    def cmd_control_gripper(self, position, *speed_and_force):
        if not 800 <= position <= 2000:
            raise RobotError("The position of this gripper goes from 800 (closed) to 2000 (open)")
        self.move_fingers(CLOSED + (position - 800) / 1200 * (OPEN - CLOSED))

    def cmd_get_current_tool_position(self):
        return [int(800 + 1200 * (self.finger_positions().mean() - CLOSED) / (OPEN - CLOSED))]

    def cmd_tool_reboot(self):
        pass

    def set_tool_point(self):
        self.tcp = arm.matrix(*self.tcp_values) if self.tcp_on else np.eye(4)

    def cmd_enable_tcp(self, on):
        self.tcp_on = on == "TRUE"
        self.set_tool_point()

    def cmd_set_tcp(self, *values):
        self.tcp_values, self.tcp_on = [float(v) for v in values], True
        self.set_tool_point()

    def cmd_reset_tcp(self):
        self.cmd_set_tcp(*arm.GRIPPER_TCP)

    def cmd_get_tcp(self):
        return list(self.tcp_values)

    def cmd_pick(self, place):
        self.pick(self.read_place(place))

    def cmd_place(self, place):
        self.place(self.read_place(place))

    def cmd_pick_from_pose(self, *values):
        self.pick(self.read_pose(values))

    def cmd_place_from_pose(self, *values):
        self.place(self.read_pose(values))

    def cmd_pick_and_place(self, pick, place, smoothing=0.0):
        pick, place = self.read_place(pick), self.read_place(place)
        self.pick(pick)
        self.place(place)

    # inputs and outputs: remembered, nothing is connected to them
    def pin(self, pins, name):
        if name not in pins:
            raise RobotError(f"There is no pin {name!r} here. Known: {sorted(pins)}")
        return name

    def cmd_set_pin_mode(self, pin, mode):
        pass

    def cmd_digital_write(self, pin, state):
        self.outputs[self.pin(self.outputs, pin)] = state == "HIGH"

    def cmd_digital_read(self, pin):
        pins = {**self.inputs, **self.outputs}
        return ["HIGH" if pins[self.pin(pins, pin)] else "LOW"]

    def cmd_get_digital_io_state(self):
        return sorted([[name, 1, int(value)] for name, value in self.inputs.items()] +
                      [[name, 0, int(value)] for name, value in self.outputs.items()])

    def cmd_analog_write(self, pin, volts):
        self.analog[self.pin(self.analog, pin)] = float(volts)

    def cmd_analog_read(self, pin):
        return [self.analog[self.pin(self.analog, pin)]]

    def cmd_get_analog_io_state(self):
        return [[name, 1 if name.startswith("AI") else 0, value] for name, value in sorted(self.analog.items())]

    def cmd_custom_button_state(self):
        return [False]

    def cmd_get_hardware_status(self):
        names = [f"Stepper Axis {n}" for n in (1, 2, 3)] + [f"Servo Axis {n}" for n in (4, 5, 6)]
        return [40.0, "ned2", True, "''", False, False, names, ["simulated"] * 6, [35] * 6, [12.0] * 6, [0] * 6]

    def belt(self, conveyor_id):
        """A belt the program has activated, by its ID."""
        n = {"ID_1": 1, "-1": 1, "ID_2": 2, "-2": 2}.get(str(conveyor_id))
        if not self.belts:
            raise RobotError("There is no conveyor belt on the table. Add one in the control panel, under Table.")
        if n not in self.belts or not self.belts[n].connected:
            raise RobotError("The conveyor is not activated. Call robot.set_conveyor() first and use the ID it returns.")
        return self.belts[n]

    def cmd_get_connected_conveyors_id(self):
        return [[f"ID_{n}" for n, belt in sorted(self.belts.items()) if belt.connected]]

    def cmd_set_conveyor(self):
        new = [n for n, belt in sorted(self.belts.items()) if not belt.connected]
        if not new:
            return ["NONE"]                 # PyNiryo then asks for the conveyors that are already known
        self.belts[new[0]].connected = True
        return [f"ID_{new[0]}"]

    def cmd_unset_conveyor(self, conveyor_id):
        belt = self.belt(conveyor_id)
        belt.running = belt.connected = False

    def cmd_control_conveyor(self, conveyor_id, on, speed, direction):
        self.belt(conveyor_id).control(on in (True, "TRUE", "True", 1), speed, -1 if str(direction) in ("BACKWARD", "-1") else 1)

    def cmd_get_conveyors_feedback(self):
        return [{"conveyor_id": f"ID_{n}", "direction": belt.direction, "connection_state": True, "running": belt.running,
                 "speed": belt.speed} for n, belt in sorted(self.belts.items()) if belt.connected]

    def cmd_sim_put_part_on_belt(self, n, belt=1):
        if int(belt) not in self.belts:
            raise RobotError("There is no such conveyor belt on the table.")
        self.belts[int(belt)].put_part(int(n))

    # camera and sheet
    def cmd_get_image_compressed(self):
        return [], self.jpeg(self.picture())

    @staticmethod
    def jpeg(picture, quality=90):
        return cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()

    def cmd_set_image_brightness(self, factor):
        self.picture_settings[0] = float(factor)

    def cmd_set_image_contrast(self, factor):
        self.picture_settings[1] = float(factor)

    def cmd_set_image_saturation(self, factor):
        self.picture_settings[2] = float(factor)

    def cmd_get_image_parameters(self):
        return list(self.picture_settings)

    def cmd_get_camera_intrinsics(self):
        w, h = self.camera.getWidth(), self.camera.getHeight()
        f = w / 2 / tan(self.camera.getFov() / 2)
        return [[f, 0, w / 2, 0, f, h / 2, 0, 0, 1], [0.0] * 5]

    def cmd_get_target_pose_from_rel(self, name, height, x, y, turn):
        return [self.spot_on_sheet(name, float(height), float(x), float(y), float(turn))]

    def cmd_get_target_pose_from_cam(self, name, height, shape, color):
        found, place = self.part_on_sheet(name, height, shape, color)
        return [True, place, found.shape.name, found.color.name] if found else [False, [], "", ""]

    def cmd_detect_object(self, name, shape, color):
        found = self.look_for(name, shape, color)
        if not found:
            return [False, 0, 0, 0, "", ""]
        return [True, float(found.x), float(found.y), float(found.yaw), found.shape.name, found.color.name]

    def cmd_vision_pick(self, name, height, shape, color, look_from=None):
        if look_from is not None:
            self.go(self.read_place(look_from))
        found, place = self.part_on_sheet(name, height, shape, color)
        if not found:
            return [False, "", ""]
        self.pick(arm.matrix(*place))
        return [True, found.shape.name, found.color.name]

    def cmd_move_to_object(self, name, height, shape, color):
        found, place = self.part_on_sheet(name, height, shape, color)
        if not found:
            return [False, "", ""]
        self.go(arm.matrix(*place))
        return [True, found.shape.name, found.color.name]

    def cmd_save_workspace_from_poses(self, name, *poses):
        self.save_workspace(name, [self.read_pose(p)[:3, 3] for p in poses])

    def cmd_save_workspace_from_points(self, name, *points):
        self.save_workspace(name, points)

    def cmd_delete_workspace(self, name):
        self.workspace(name)
        self.forget_workspace(name)

    def cmd_get_workspace_ratio(self, name):
        p = self.workspace(name)
        return [float(np.linalg.norm(p[1] - p[0]) / np.linalg.norm(p[3] - p[0]))]

    def cmd_get_workspace_list(self):
        return [sorted(self.workspaces)]

    def cmd_get_workspace_points(self, name):
        return [[float(v) for v in point] for point in self.workspace(name)]

    def cmd_get_workspace_poses(self, name):
        turn = arm.pose(self.frames[name]["matrix"])[3:] if self.workspace(name) else None
        return [pose_dict([*point, *turn]) for point in self.workspaces[name]]

    # light ring
    def light(self, color):
        r, g, b = (int(min(255, max(0, v))) for v in color[:3])
        self.led.set(r << 16 | g << 8 | b)

    def cmd_led_ring_solid(self, color, *rest):
        self.light(color)

    def cmd_led_ring_turn_off(self, *rest):
        self.light([0, 0, 0])

    cmd_led_ring_flash = cmd_led_ring_breath = cmd_led_ring_snake = cmd_led_ring_chase = cmd_led_ring_solid
    cmd_led_ring_wipe = cmd_led_ring_go_up = cmd_led_ring_go_up_down = cmd_led_ring_solid

    def cmd_led_ring_alternate(self, colors, *rest):
        self.light(colors[0])

    def cmd_led_ring_custom(self, colors):
        self.light(colors[0])

    def cmd_led_ring_set_led(self, led, color):
        self.light(color)

    def cmd_led_ring_rainbow(self, *rest):
        self.light([255, 255, 255])

    cmd_led_ring_rainbow_cycle = cmd_led_ring_rainbow_chase = cmd_led_ring_rainbow

    # sounds: shown as text, not played
    def cmd_get_sounds(self):
        return [[]]

    def cmd_play_sound(self, name, *rest):
        print(f"Sound: {name}")

    def cmd_say(self, text, language=0):
        print(f"The robot says: {text}")

    def cmd_stop_sound(self):
        pass

    def cmd_set_volume(self, percent):
        pass

    # things this simulator does not have
    def no_other_tool(self, *rest):
        raise RobotError("The simulated robot has the gripper, not the vacuum pump or the electromagnet.")

    cmd_pull_air_vacuum_pump = cmd_push_air_vacuum_pump = cmd_setup_electromagnet = no_other_tool
    cmd_activate_electromagnet = cmd_deactivate_electromagnet = no_other_tool

    # only in the simulator: what the keys do, for test programs
    def cmd_sim_put_part(self, n, x, y, turn=0.0, sheet=1):
        p = self.scene.markers("sheet", sheet)
        at = p[0] + x * (p[1] - p[0]) + y * (p[3] - p[0])
        self.put_part(n, at[0], at[1], turn)

    def cmd_sim_clear_sheet(self):
        self.clear_sheet()

    def cmd_sim_push_sheet(self):
        n = self.first_sheet()
        before = self.scene.place("sheet", n)
        self.push_sheet(n)
        after = self.scene.place("sheet", n)
        return [after[0] - before[0], after[1] - before[1]]

    def cmd_sim_part_between_jaws(self, n):
        self.part_between_jaws(n)

    def cmd_sim_parts(self):
        return [{str(n): [*place[:3], float(np.radians(place[3]))]
                 for n in self.scene.nodes["part"] for place in [self.scene.place("part", n)]}]

    def cmd_sim_look_at_sheet(self, n, kind="sheet"):
        return [self.look_at(kind, n), {self.scene.name(*target): count for target, count in self.markers_in_view().items()}]

    def cmd_sim_layout(self, layout=None):
        """The layout of the table; with a layout: make the table look like that and teach the sheets."""
        if layout:
            self.scene.load(layout)
            self.teach_all()
        return [self.scene.layout()]

    # ------------------------------------------------------------------ answering
    def answer(self, request):
        name, values = str(request.get("command", "")).upper(), request.get("param_list", [])
        reply, payload = {"status": "OK", "command": name, "list_ret_param": [], "payload_size": 0}, b""
        try:
            if name not in self.commands:
                raise RobotError(f"The simulator does not know the command {name}. It may still work on the real robot.")
            result = self.commands[name](*values)
            if isinstance(result, tuple):
                result, payload = result
            reply["list_ret_param"], reply["payload_size"] = result or [], len(payload)
        except RobotError as error:
            print(f"{name}: {error}")
            reply.update(status="KO", message=str(error))
        except (TypeError, ValueError, KeyError, IndexError) as error:
            print(f"{name}: wrong or missing values ({error!r})")
            reply.update(status="KO", message=f"Wrong or missing values for {name}: {error}")
        except Exception as error:          # a fault in the simulator itself must not end the simulation
            traceback.print_exc()
            reply.update(status="KO", message=f"The simulator has a fault in {name}: {error!r}")
        return reply, payload


def axis_turn(turn, angle):
    """Rotation matrix for a turn by `angle` about the direction of `turn`."""
    length = np.linalg.norm(turn)
    if length < 1e-9:
        return np.eye(3)
    x, y, z = turn / length
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + sin(angle) * k + (1 - cos(angle)) * k @ k


def pose_dict(values):
    d = dict(zip(("x", "y", "z", "roll", "pitch", "yaw"), map(float, values)))
    d["metadata"] = {"version": 2, "frame": "", "length_unit": "METERS"}
    return d


def main():
    words = sys.argv[1:]
    port = int(words[words.index("--port") + 1]) if "--port" in words else 40001
    robot = Ned2()
    try:
        server = Server(port, "--everyone" in words)
    except OSError:
        sys.exit(f"Port {port} is already in use. Is a second simulator open? Close it and reload the world.")
    print(f'The simulated Ned2 is ready. In your program: NiryoRobot("127.0.0.1"){"" if port == 40001 else f", port {port}"}')
    print(HELP)
    print(f"Control panel: press P in the 3D view, or right-click the robot > Show Robot Window, or open {address(robot.getName())}")
    robot.panel = Panel(robot, port, RobotError)
    while True:
        robot.tick()
        robot.read_keys()
        robot.panel.work()
        if not server.jobs.empty():
            request, send = server.jobs.get()
            send(robot.answer(request))


if __name__ == "__main__":
    main()
