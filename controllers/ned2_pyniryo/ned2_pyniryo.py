"""A simulated Niryo Ned2 for PyNiryo programs.

Webots starts this file together with the world. It moves the simulated arm and answers the same commands
as the real robot, so a student's program runs here and on the Ned2 with only the IP address changed:

    robot = NiryoRobot("127.0.0.1")

controllerArgs of the robot in Webots:  --port 40001   --everyone (accept other computers as well)
"""
import sys
import time
from math import cos, pi, sin, tan

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit(f"The simulator needs PyNiryo. Open a terminal, run\n    {sys.executable} -m pip install pyniryo\n"
             "and reload the world (Ctrl+Shift+R, on a Mac Cmd+Shift+R).\n"
             "Or choose another Python in Webots' preferences, under Python command.")

import kinematics as arm
from commands import HAND, HOME, Commands, RobotError, axis_turn
from controller import Keyboard, Supervisor
from conveyor import PINS, Conveyor
from mirror import Mirror
from network import Server
from panel import Panel, address
from scene import LYING, Scene
from tool import D, GAP, TOOLS, arm_place, body_text, jaw_box, jaw_place, jaw_text
from niryo_vision.enums import ObjectColor, ObjectShape
from niryo_vision.image_processing import MarkersNotFoundError, NoShapeFoundError, detect_object, post_process

GRIP_FORCE = 6.0                        # newton
HELP = """Click into the 3D view, then use these keys:
  1 to 9   put this part on the first sheet, at a random place
  0        take all parts off the sheets
  G        put the last part between the jaws (gripper down at the table)
  S        push the first sheet a few millimetres, as if somebody bumped it; press again to put it back
  P        open the control panel in the web browser
  B        put the next part on the start of the conveyor belt, when there is one"""


class Ned2(Commands, Supervisor):
    def __init__(self):
        Supervisor.__init__(self)
        self.dt = int(self.getBasicTimeStep())
        self.panel = None
        self.cycle = None                                   # the times of the program that runs: see answer()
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
        self.lens = self.camera.getWidth(), self.camera.getHeight(), self.camera.getFov()
        self.held, self.hand_before = None, None    # the part on the cup or the magnet: (number, its place seen from the hand)
        self.switch_on()

        self.belts = {}
        self.mirror = Mirror()
        self.step(self.dt)
        self.goal = np.array([sensor.getValue() for sensor in self.sensors])
        self.scene = Scene(self)
        self.teach_all()
        self.follow([self.goal, HOME])
        self.move_fingers(self.tool.widest())
        self.table_changed()

    # ------------------------------------------------------------------ time and movement
    def tick(self):
        if self.step(self.dt) == -1:
            sys.exit(0)
        if self.held:
            self.carry()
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
                self.spent["moves"] += self.getTime() - start
                return

    def check_free(self, how="Clear the collision first."):
        """May the arm be moved now?"""
        if self.collision:
            raise RobotError(f"The arm has hit something. {how}")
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

    # ------------------------------------------------------------------ tool
    def change_tool(self, key):
        """Put another tool on the arm. The robot believes at once that its tip is where this tool has it."""
        tool = TOOLS[key]
        if tool is self.tool:
            return
        self.go(self.home)                          # away from the table: the new tool may be longer
        self.held, self.holding, self.magnet_pin = None, False, None
        me = self.getSelf()
        for name, texts in (("tool", body_text(tool)), ("jaw1", jaw_text(tool, 1)), ("jaw2", jaw_text(tool, 2))):
            field = me.getField(name)
            while field.getCount():
                field.removeMF(-1)
            for text in texts:
                field.importMFNodeFromString(-1, text)
        self.tool = tool
        for name, value in (("jawSize", tool.jaw_size), ("bodyAt", tool.body_at), ("bodySize", tool.body_size)):
            me.getField(name).setSFVec3f([float(v) for v in value])
        self.draw_tool(self.finger_positions().mean())
        self.cmd_reset_tcp()
        self.move_fingers(tool.widest() if tool.kind == "jaws" else 0.0)

    def draw_tool(self, position):
        """The jaws of the large grippers move on an arc, and arms carry them. The motors only slide: the rest is done here."""
        tool, me = self.tool, self.getSelf()
        for n, side in ((1, 1), (2, -1)):
            me.getField(f"jaw{n}At").setSFVec3f([float(v) for v in jaw_box(tool, side, position)])
            if tool.swing:
                me.getField(f"jaw{n}").getMFNode(0).getField("translation").setSFVec3f([float(v) for v in jaw_place(tool, side, position)[0]])
        for k in range(2 * len(tool.arms)):
            at, turn, stretch = arm_place(tool, tool.arms[k // 2], 1 - k % 2 * 2, position)
            node = me.getField("tool").getMFNode(1 + k)
            node.getField("translation").setSFVec3f([float(v) for v in at])
            node.getField("rotation").setSFRotation([1, 0, 0, float(turn)])
            node.getField("scale").setSFVec3f([1, 1, float(stretch)])

    def finger_positions(self):
        return np.array([sensor.getValue() for sensor in self.finger_sensors])

    def move_fingers(self, position):
        """Both jaws move together until they arrive or press on something."""
        for finger in self.fingers:
            finger.setAvailableForce(GRIP_FORCE)
            finger.setVelocity(self.tool.speed)
            finger.setPosition(position)
        begin, still = self.getTime(), 0
        first = last = self.finger_positions()
        while self.getTime() < begin + 3.0 and still < 12:
            self.tick()
            now = self.finger_positions()
            still = still + 1 if np.abs(now - last).max() < 2e-6 else 0
            last = now
            if self.tool.swing and not still:
                self.draw_tool(now.mean())
        if np.abs(last - position).max() > 0.0005 and position < first.mean():
            # The real jaws share one motor, so they can't be pushed aside: one holds its place, the other presses.
            self.fingers[0].setAvailableForce(20)
            self.fingers[0].setPosition(float(last[0]))
        self.wait(0.15)
        self.spent["tool"] += self.getTime() - begin

    def hold(self, on):
        """Close the jaws, pull air or switch the magnet on. Or the opposite."""
        self.holding = on
        if self.tool.kind == "jaws":
            self.move_fingers(self.tool.closed if on else self.tool.widest())
            return
        begin = self.getTime()
        if not on:
            self.held = None
        self.wait(0.3)
        if on and not self.held:
            self.held, self.hand_before, why = self.part_under_tool()
            if why:
                self.say(why)
        self.wait(0.3)
        self.spent["tool"] += self.getTime() - begin

    def hand(self):
        """The frame the tool is drawn in, in the world."""
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = self.scene.base, self.scene.spot
        return m @ arm.forward(self.joints(), HAND)

    def part_under_tool(self):
        """The part that the cup or the magnet takes hold of, the hand's place, and what to tell when there is none."""
        tool, hand, name = self.tool, self.hand(), self.tool.name.lower()
        back, near = np.linalg.inv(hand), None
        for n, node in self.scene.nodes["part"].items():
            seen = back @ np.array(node.getPose()).reshape(4, 4)
            up = seen[:3, 2] * (-1 if seen[2, 2] > 0 else 1)                  # out of the part's face that looks at the tool
            face = seen[:3, 3] + up * LYING
            beside, gap = float(np.hypot(*face[:2])), float(face[2] - D - tool.tcp)     # gap below 0: the tool is pressed into the part
            if beside < 0.03 and abs(gap) < 0.03 and (near is None or beside < near[0]):
                near = beside, gap, up[2] < -0.96, n, seen
        if near is None:
            return None, hand, f"The {name} has no part under it."
        beside, gap, flat, n, seen = near
        beyond, before = tool.squash
        if gap < -beyond:
            return None, hand, (f"The {name} is {-1000 * gap:.0f} mm too low for this part, it would be pressed into it. Go to the part's upper side: "
                                "parts are 12 mm high.")
        if gap > before:
            return None, hand, f"The {name} is {1000 * gap:.0f} mm above the part, it has to touch it."
        if beside > tool.beside or not flat:
            return None, hand, f"The {name} does not sit on the part's flat side: it is {1000 * beside:.0f} mm from its middle."
        return (n, seen), hand, None

    def carry(self):
        """The part on the cup or the magnet goes where the hand goes. When something holds it back, it is lost."""
        n, seen = self.held
        node, hand, dt = self.scene.nodes["part"].get(n), self.hand(), self.dt / 1000
        if node is None:
            self.held = None
            return
        now, wanted, before = np.array(node.getPose()).reshape(4, 4), hand @ seen, self.hand_before @ seen
        off, turned = wanted[:3, 3] - now[:3, 3], arm._turn(wanted[:3, :3] @ now[:3, :3].T)
        along = hand[:3, 2] @ off                                       # the soft cup may be pressed down a little further
        if np.linalg.norm(off - along * hand[:3, 2]) > 0.004 or along < -0.004 or along > 0.004 + self.tool.squash[0] or np.linalg.norm(turned) > 0.35:
            self.held = None
            self.say(f"The {self.tool.name.lower()} has lost the part: something was in its way.")
            return
        self.hand_before = hand
        push = (wanted[:3, 3] - before[:3, 3]) / dt + 0.4 * off / dt + np.array([0, 0, 9.81 * dt])
        spin = arm._turn(wanted[:3, :3] @ before[:3, :3].T) / dt + 0.4 * turned / dt
        node.setVelocity([float(v) for v in (*push, *spin)])

    # ------------------------------------------------------------------ camera
    def picture(self):
        self.wait(2.1 * self.camera_period / 1000)          # a fresh picture, not one from before the stop
        self.spent["camera"] += 2.1 * self.camera_period / 1000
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

    def snapshot(self):
        """Everything plan.py needs to know to work out where a program would move the arm."""
        eye = np.linalg.inv(arm.forward([*self.joints()[:5], 0.0], np.eye(4))) @ self.camera_place()
        return {"layout": self.scene.layout(), "heights": {n: round(self.scene.place("part", n)[2], 4) for n in self.scene.nodes["part"]},
                "belts": {n: belt.state() for n, belt in self.belts.items()}, "tool": self.tool.key, "magnet_pin": self.magnet_pin,
                "tcp": self.tcp_values, "tcp_on": self.tcp_on, "speed": self.speed, "home": [float(v) for v in self.home], "joints": [float(v) for v in self.goal],
                "jaws": float(self.finger_positions().mean()), "holding": self.holding, "collision": self.collision,
                "workspaces": self.workspaces, "taught": self.taught, "poses": self.poses,
                "trajectories": {name: [[float(v) for v in joints] for joints in points] for name, points in self.trajectories.items()},
                "frames": {name: {**frame, "matrix": frame["matrix"].tolist()} for name, frame in self.frames.items()},
                "inputs": self.inputs, "outputs": self.outputs, "eye": eye.tolist(), "lens": self.lens}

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
        """Put this part where the tool can take it."""
        at = arm.pose(arm.forward(self.joints(), self.tcp))
        above = at[2] - self.scene.surface(*at[:2])
        if self.tool.kind != "jaws":
            if not 2 * LYING - self.tool.squash[0] < above < 0.05:
                raise RobotError(f"Move the {self.tool.name.lower()} down first, to about 2 cm above the table, sheet or belt.")
        elif above > 0.02 or self.finger_positions().min() + GAP < 0.0153:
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
            self.panel.open_page()
        elif name == "B":
            if not self.belts:
                raise RobotError("There is no conveyor belt on the table. Add one in the control panel, under Table.")
            self.belts[min(self.belts)].put_part(self.next_part())
        else:
            self.part_at_random(self.scene.number("part", int(name)))

    def cmd_custom_button_state(self):
        return [False]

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

    def cmd_get_camera_intrinsics(self):
        w, h = self.camera.getWidth(), self.camera.getHeight()
        f = w / 2 / tan(self.camera.getFov() / 2)
        return [[f, 0, w / 2, 0, f, h / 2, 0, 0, 1], [0.0] * 5]

    # light ring
    def light(self, color):
        r, g, b = (int(min(255, max(0, v))) for v in color[:3])
        self.led.set(r << 16 | g << 8 | b)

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

    def answer(self, request):
        """Carries out a command, and keeps the time for the cycle time: the simulation's while the robot works, the clock's between two commands."""
        name = str(request.get("command", "")).upper()
        if name == "HANDSHAKE":
            self.cycle = None                               # another program
        if name == "HANDSHAKE" or name.startswith("SIM_"):
            return super().answer(request)
        now, begin = time.monotonic(), self.getTime()
        if self.cycle is None:
            self.cycle = {"before": dict(self.spent), "inside": 0.0, "between": 0.0, "last": now}
        self.cycle["between"] += now - self.cycle["last"]
        try:
            return super().answer(request)
        finally:
            if self.cycle:
                self.cycle["inside"] += self.getTime() - begin
                self.cycle["last"] = time.monotonic()

    def cmd_sim_spent(self):
        return [self.spent]

    def cmd_sim_snapshot(self):
        return [self.snapshot()]

    def cmd_sim_change_tool(self, key):
        if key not in TOOLS:
            raise RobotError(f"The simulator has these tools: {', '.join(TOOLS)}")
        self.change_tool(key)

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
