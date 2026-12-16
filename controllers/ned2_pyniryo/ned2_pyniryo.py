"""A simulated Niryo Ned2 for PyNiryo programs.

Webots starts this file together with the world. It moves the simulated arm and answers the same commands
as the real robot, so a student's program runs here and on the Ned2 with only the IP address changed:

    robot = NiryoRobot("127.0.0.1")

controllerArgs of the robot in Webots:  --port 40001   --everyone (accept other computers as well)
"""
import sys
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
from conveyor import Conveyor
from mirror import Mirror
from network import Server
from panel import Panel, address
from niryo_vision.enums import ObjectColor, ObjectShape
from niryo_vision.image_processing import MarkersNotFoundError, NoShapeFoundError, detect_object, post_process

HOME = [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]
PART_NUMBERS = range(1, 7)
OPEN, CLOSED = 0.0100, -0.0100          # finger positions in metres
LYING = 0.006                           # height of a part's middle on the table
FINGER_SPEED = 0.02                     # m/s
GRIP_FORCE = 6.0                        # newton
HELP = """Click into the 3D view, then use these keys:
  1 to 6   put this part on the sheet, at a random place
  0        take all parts off the sheet
  G        put the last part between the jaws (gripper down at the table)
  S        push the sheet a few millimetres, as if somebody bumped it; press again to put it back
  P        open the control panel in the web browser
  B        put the next part on the start of the conveyor belt (in the world with a conveyor)"""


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
        self.sheet_pushed = None                    # its place before somebody pushed it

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

        self.conveyor = None
        self.mirror = Mirror()
        self.step(self.dt)
        self.goal = np.array([sensor.getValue() for sensor in self.sensors])
        self.teach_sheet()
        self.follow([self.goal, HOME])
        self.move_fingers(OPEN)
        self.parts_at_start = {n: self.part_place(n) for n in PART_NUMBERS if self.getFromDef(f"PART_{n}")}
        self.conveyor = Conveyor(self)
        self.commands = {name[4:].upper(): getattr(self, name) for name in dir(self) if name.startswith("cmd_")}

    # ------------------------------------------------------------------ time and movement
    def tick(self):
        if self.step(self.dt) == -1:
            sys.exit(0)
        if self.conveyor:
            self.conveyor.step()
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

    def drive(self, joints_at, rate, held):
        """Move steadily for as long as `held()` says so: the panel's buttons while they are pressed.

        `joints_at(s)` gives the joint angles after s metres (or radians) of the way, or None where the arm
        cannot go. `rate` is the speed along the way. Returns why it stopped early, or None.
        """
        if self.collision:
            raise RobotError("The arm has hit something. Clear the collision first.")
        if self.mirror.on:
            raise RobotError(f"The simulator is following the real robot at {self.mirror.ip}, so it takes no moves. "
                             "Stop following in the control panel first.")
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
            before, self.goal = self.goal, joints
            for motor, value in zip(self.motors, self.goal):
                motor.setPosition(float(value))
            self.tick()
            stuck = stuck + dt if np.abs(self.joints() - before).max() > 0.025 else 0.0
            if stuck > 0.1:
                self.goal = self.joints()
                for motor, value in zip(self.motors, self.goal):
                    motor.setPosition(float(value))
                self.collision = True
                raise RobotError("The arm has hit something and stopped.")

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

    def sheet_markers(self):
        """Where the four markers really are, seen from the robot's base. None in a world without a sheet."""
        sheet = self.getFromDef("SHEET")
        if sheet is None:
            return None
        # Marker centres, measured in the picture of the sheet (metres from its middle)
        corners = [(0.08724, 0.08726), (0.08725, -0.08702), (-0.08701, -0.08702), (-0.08701, 0.08726)]
        turn, at = np.array(sheet.getOrientation()).reshape(3, 3), np.array(sheet.getPosition())
        base, spot = np.array(self.getSelf().getOrientation()).reshape(3, 3), np.array(self.getSelf().getPosition())
        points = [base.T @ (turn @ np.array([x, y, 0]) + at - spot) for x, y in corners]
        return [np.array([p[0], p[1], 0.0]) for p in points]

    def teach_sheet(self, name="W1"):
        """Save the four markers as a workspace, as if somebody had shown them to the robot."""
        points = self.sheet_markers()
        if points:
            self.save_workspace(name, points)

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
        data = np.frombuffer(self.camera.getImage(), np.uint8)
        image = data.reshape(self.camera.getHeight(), self.camera.getWidth(), 4)[:, :, :3].copy()
        return post_process(image, *self.picture_settings)

    def look_for(self, name, shape, color):
        p = self.workspace(name)
        ratio = np.linalg.norm(p[1] - p[0]) / np.linalg.norm(p[3] - p[0])
        try:
            found = detect_object(self.picture(), ObjectColor[color], ObjectShape[shape], ratio)
        except MarkersNotFoundError:
            print("Camera: not all four markers of the sheet are visible.")
        except NoShapeFoundError:
            print(f"Camera: the sheet is visible, but no part fits (shape {shape}, color {color}).")
        else:
            return found
        return None

    def part_on_sheet(self, name, height, shape, color):
        found = self.look_for(name, shape, color)
        return found, found and self.spot_on_sheet(name, height, found.x, found.y, found.yaw)

    # ------------------------------------------------------------------ parts, moved by the "hand" of the user
    def part_place(self, n):
        node = self.getFromDef(f"PART_{n}")
        return node.getField("translation").getSFVec3f(), node.getField("rotation").getSFRotation()

    def put_part(self, n, x, y, z, turn):
        node = self.getFromDef(f"PART_{n}")
        base = np.array(self.getSelf().getOrientation()).reshape(3, 3)
        at = base @ [x, y, z] + self.getSelf().getPosition()
        node.getField("translation").setSFVec3f([float(v) for v in at])
        node.getField("rotation").setSFRotation([0, 0, 1, float(turn)])
        node.resetPhysics()
        self.last_part = n

    def clear_sheet(self):
        """Park all parts in a row on the table, away from the sheet."""
        steps = [0.05 * n for n in range(len(self.parts_at_start))]
        rows = [[(0.10 + d, y) for d in steps] for y in (0.22, -0.22, 0.34, -0.34)] + [[(-0.22, d - 0.125) for d in steps]]
        markers = self.sheet_markers()
        middle = np.mean(markers, axis=0)[:2] if markers else np.array([9.0, 9.0])
        belt = self.conveyor.footprint() if self.conveyor and self.conveyor.exists else None
        if belt:                            # the belt lies along x: stay away from its strip of the table
            rows = [row for row in rows if all(abs(y - belt[0][1]) > 0.14 or abs(x - belt[0][0]) > belt[1] + 0.03
                                               for x, y in row)]
        row = next((row for row in rows if all(np.hypot(*np.subtract(spot, middle)) > 0.17 for spot in row)), rows[0])
        for n, (x, y) in zip(self.parts_at_start, row):
            self.put_part(n, x, y, LYING, 0)
        self.last_part = 1

    def part_at_random(self, n):
        p = self.sheet_markers()
        others = [self.part_place(other)[0][:2] for other in self.parts_at_start if other != n]
        for _ in range(200):
            x, y = self.random.uniform(0.15, 0.85, 2)
            at = p[0] + x * (p[1] - p[0]) + y * (p[3] - p[0])
            if all(np.hypot(*np.subtract(at[:2], other)) > 0.05 for other in others):
                break
        self.put_part(n, at[0], at[1], LYING, self.random.uniform(-pi, pi))

    def part_between_jaws(self, n):
        at = arm.pose(arm.forward(self.joints(), self.tcp))
        if at[2] > 0.02 or self.finger_positions().min() < 0.005:
            print("The gripper must be open and down at the table before the part can go between the jaws.")
            return
        self.put_part(n, at[0], at[1], LYING, at[5])

    def push_sheet(self):
        """The robot does not notice this: its workspace W1 stays where it was taught."""
        place = self.getFromDef("SHEET").getField("translation")
        if self.sheet_pushed:
            x, y, z = self.sheet_pushed
            self.sheet_pushed = None
        else:
            self.sheet_pushed = place.getSFVec3f()
            direction, length = self.random.uniform(-pi, pi), self.random.uniform(0.006, 0.012)
            x, y, z = self.sheet_pushed
            x, y = x + length * cos(direction), y + length * sin(direction)
        place.setSFVec3f([float(x), float(y), float(z)])
        print("The sheet is back in its place." if self.sheet_pushed is None else "Somebody pushed the sheet.")

    def read_keys(self):
        key = self.keys.getKey()
        if key == -1 or key == getattr(self, "held_key", None):
            self.held_key = key
            return
        self.held_key = key
        if key & Keyboard.KEY and chr(key & Keyboard.KEY) in "0123456789GSBP" and key < 128:
            name = chr(key)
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
                try:
                    self.conveyor.put_part(self.last_part % len(self.parts_at_start) + 1)
                except RobotError as error:
                    print(error)
            elif int(name) in self.parts_at_start:
                self.part_at_random(int(name))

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

    def cmd_get_connected_conveyors_id(self):
        return [["ID_1"] if self.conveyor.connected else []]

    def cmd_set_conveyor(self):
        if not self.conveyor.exists or self.conveyor.connected:
            return ["NONE"]                 # PyNiryo then asks for the conveyors that are already known
        self.conveyor.connected = True
        return ["ID_1"]

    def cmd_unset_conveyor(self, conveyor_id):
        self.conveyor.running = self.conveyor.connected = False

    def cmd_control_conveyor(self, conveyor_id, on, speed, direction):
        if str(conveyor_id) not in ("ID_1", "-1"):
            raise RobotError(f"There is no conveyor {conveyor_id}. The simulator has one: ConveyorID.ID_1.")
        self.conveyor.control(on in (True, "TRUE", "True", 1), speed, -1 if str(direction) in ("BACKWARD", "-1") else 1)

    def cmd_get_conveyors_feedback(self):
        c = self.conveyor
        return [{"conveyor_id": "ID_1", "direction": c.direction, "connection_state": True, "running": c.running,
                 "speed": c.speed}] if c.connected else []

    def cmd_sim_put_part_on_belt(self, n):
        self.conveyor.put_part(int(n))

    # camera and sheet
    def cmd_get_image_compressed(self):
        return [], cv2.imencode(".jpg", self.picture(), [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()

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
        del self.workspaces[name], self.frames[name]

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
    def cmd_sim_put_part(self, n, x, y, turn=0.0):
        p = self.sheet_markers()
        at = p[0] + x * (p[1] - p[0]) + y * (p[3] - p[0])
        self.put_part(n, at[0], at[1], LYING, turn)

    def cmd_sim_clear_sheet(self):
        self.clear_sheet()

    def cmd_sim_push_sheet(self):
        before = self.getFromDef("SHEET").getField("translation").getSFVec3f()
        self.push_sheet()
        after = self.getFromDef("SHEET").getField("translation").getSFVec3f()
        return [after[0] - before[0], after[1] - before[1]]

    def cmd_sim_part_between_jaws(self, n):
        self.part_between_jaws(n)

    def cmd_sim_parts(self):
        return [{str(n): [*map(float, (*self.part_place(n)[0], self.part_place(n)[1][3] * self.part_place(n)[1][2]))]
                 for n in self.parts_at_start}]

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
