"""The control panel: the web page in plugins/robot_windows/ned2_panel talks to the robot through this file.

Webots carries text between the page and the controller. Both sides send JSON packed as base64,
so that quotes and line breaks in a student's program arrive unchanged.
"""
import base64
import json
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
from math import cos, radians, sin

import numpy as np

import kinematics as arm

AXES = ("x", "y", "z", "roll", "pitch", "yaw")
MOVES = ("jog_joint", "jog_pose", "home", "gripper", "go_to_pose", "go_to_saved", "point_down")    # dropped while the arm is still moving


def address(robot_name):
    """The panel's web address. Webots serves it on its own port, which is the name of its temporary folder."""
    folder = os.path.basename(os.environ.get("WEBOTS_INSTANCE_PATH", "").rstrip("/\\"))
    port = folder if folder.isdigit() else "1234"
    return f"http://localhost:{port}/robot_windows/ned2_panel/ned2_panel.html?name={robot_name}"


class Panel:
    def __init__(self, robot, port, error_type):
        self.robot, self.port, self.RobotError = robot, port, error_type
        self.todo = []
        self.heard = 0.0                    # when the page last said hello
        self.held, self.held_at = None, 0.0  # the jog button that is held down, and when the page last said so
        self.sent = 0.0
        self.frame = ""                     # the frame the page wants the pose in
        self.working = False
        self.program = None
        self.output = queue.Queue()
        self.killed = set()
        self.folder = tempfile.mkdtemp(prefix="ned2_program_")

    # ------------------------------------------------------------------ talking to the page
    def send(self, kind, **values):
        text = json.dumps({"kind": kind, **values})
        self.robot.wwiSendText(base64.b64encode(text.encode()).decode())

    def poll(self):
        """Called in every simulation step, also while the arm moves."""
        while True:
            text = self.robot.wwiReceiveText()
            if not text:
                break
            try:
                message = json.loads(base64.b64decode(text))
            except ValueError:
                continue                    # Webots' own "init robot window"
            self.heard = time.time()
            what = message.get("do")
            if what == "hello":
                self.frame = message.get("frame", "")
            elif what == "stop":
                self.stop_program()
            elif what == "hold":            # a jog button is being held: sent again and again until it is let go
                key = (message.get("joint"), message.get("axis"), message.get("sign"))
                if key == self.held:
                    self.held_at = time.time()
                elif not (self.working or self.todo):
                    self.held, self.held_at = key, time.time()
                    self.todo.append(message)
            elif what == "release":
                self.held = None
            elif what in MOVES and (self.working or self.todo):
                pass                        # a held button must not pile up moves
            else:
                self.todo.append(message)
        while not self.output.empty():
            self.send("output", text=self.output.get())
        now = time.time()
        if now - self.sent > 0.5 and now - self.heard >= 3:
            self.sent = now
            self.send("ready")              # sign of life: an open page answers this with "hello"
        elif now - self.sent > 0.1 and now - self.heard < 3:
            self.sent = now
            self.send("state", **self.state())

    def state(self):
        robot = self.robot
        joints = robot.joints()
        tool = arm.forward(joints, robot.tcp)
        try:
            frame = robot.frame(self.frame)
        except self.RobotError:
            self.frame, frame = "", np.eye(4)
        sheet = self.sheet()
        return {
            "joints": [float(v) for v in joints],
            "limits": [[float(low), float(high)] for low, high in arm.LIMITS],
            "pose": arm.pose(np.linalg.inv(frame) @ tool),
            "frame": self.frame,
            "frames": sorted(robot.frames),
            "workspaces": sorted(robot.workspaces),
            "poses": sorted(robot.poses),
            "speed": robot.speed,
            "collision": robot.collision,
            "open": bool(robot.finger_positions().min() > 0.005),
            "moving": self.working,
            "running": self.program is not None and self.program.poll() is None,
            "parts": sorted(robot.parts_at_start),
            "sheet": sheet,
            "port": self.port,
            "conveyor": robot.conveyor.state() if robot.conveyor.exists else None,
            "mirror": {"on": robot.mirror.on, "ip": robot.mirror.ip, "text": robot.mirror.text},
        }

    # ------------------------------------------------------------------ doing what the page asks
    def work(self):
        """Called between the robot's commands: do what was clicked."""
        while self.todo:
            message = self.todo.pop(0)
            self.working = True
            try:
                getattr(self, "do_" + str(message.get("do")))(message)
            except self.RobotError as error:
                self.send("error", text=str(error))
            except (AttributeError, TypeError, ValueError, KeyError) as error:
                self.send("error", text=f"The simulator could not do this: {error!r}")
            finally:
                self.working = False

    def do_jog_joint(self, m):
        target = [float(v) for v in self.robot.goal]
        target[int(m["joint"])] += float(m["by"])
        self.robot.go(target)

    def do_jog_pose(self, m):
        shift = [0.0] * 6
        shift[AXES.index(m["axis"])] = float(m["by"])
        self.robot.cmd_move_relative(shift, m.get("frame") or "world")

    def do_hold(self, m):
        """Keep moving while the button is held. Without news from the page for 0.4 s the arm stops."""
        robot, key, sign = self.robot, self.held, 1.0 if float(m["sign"]) > 0 else -1.0
        held = lambda: self.held == key and time.time() - self.held_at < 0.4
        start = np.array(robot.goal, float)
        if m.get("joint") is not None:
            n = int(m["joint"])
            low, high = arm.LIMITS[n]
            rate = min(float(m["rate"]), 0.8)                       # rad/s

            def joints_at(s):
                joints = start.copy()
                joints[n] += sign * s
                return joints if low <= joints[n] <= high else None
        else:
            axis = AXES.index(m["axis"])
            rate = min(float(m["rate"]), 0.15 if axis < 3 else 0.8)  # m/s or rad/s
            base = robot.frame(m.get("frame") or "")
            first = arm.pose(np.linalg.inv(base) @ arm.forward(start, robot.tcp))
            last = [start]

            def joints_at(s):
                now = list(first)
                now[axis] += sign * s
                target = base @ arm.matrix(*now)
                if any(not arm.BOX[a][0] <= v <= arm.BOX[a][1] for a, v in zip("xyz", target[:3, 3])):
                    return None
                joints = arm.inverse(target, last[0], robot.tcp, only_near=True)
                if joints is None or np.abs(joints - last[0]).max() > 0.3:
                    return None
                last[0] = joints
                return joints
        try:
            why = robot.drive(joints_at, rate, held)
        finally:
            self.held = None
        if why:
            at_limit = [str(n + 1) for n, (q, (low, high)) in enumerate(zip(robot.goal, arm.LIMITS))
                        if min(q - low, high - q) < 0.02]
            if at_limit:
                why = (f"Joint {' and '.join(at_limit)} is at its limit, so the arm cannot go further this way. "
                       "Move that joint away from its limit, or click once: a single step may find another way round.")
            self.send("note", text=why)

    def do_point_down(self, m):
        x, y, z, _, _, yaw = arm.pose(arm.forward(self.robot.goal, self.robot.tcp))
        self.robot.go(arm.matrix(x, y, z, 0.0, 1.5708, yaw))

    def do_go_to_pose(self, m):
        self.robot.go(self.robot.frame(m.get("frame", "")) @ arm.matrix(*map(float, m["pose"])))

    def do_go_to_saved(self, m):
        self.robot.go(arm.matrix(*self.robot.saved(self.robot.poses, m["name"], "pose")))

    def do_home(self, m):
        self.robot.go(self.robot.home)

    def do_gripper(self, m):
        self.robot.release() if m["open"] else self.robot.grasp()

    def do_speed(self, m):
        self.robot.cmd_set_arm_max_velocity(float(m["percent"]))

    def do_clear_collision(self, m):
        self.robot.collision = False

    def do_save_pose(self, m):
        name = self.name(m)
        self.robot.poses[name] = arm.pose(arm.forward(self.robot.joints(), self.robot.tcp))
        self.send("note", text=f'Saved. In a program: robot.move(robot.get_pose_saved("{name}"))')

    def do_delete_pose(self, m):
        self.robot.poses.pop(m["name"], None)

    def do_part(self, m):
        self.robot.part_at_random(int(m["n"]))

    def do_belt_part(self, m):
        robot = self.robot
        on_belt = {n for n, _, _ in robot.conveyor.parts_on_belt()}
        free = [n for n in sorted(robot.parts_at_start) if n not in on_belt]
        n = int(m["part"]) if m.get("part") else next((n for n in free if n > robot.last_part), free[0] if free else 0)
        if not n:
            raise self.RobotError("All parts are on the belt already.")
        robot.conveyor.put_part(n)

    def do_belt(self, m):
        belt = self.robot.conveyor
        belt.connected = True               # the panel's buttons work like the buttons on the real conveyor box
        belt.control(bool(m.get("on")), int(m.get("speed", belt.speed)), -1 if m.get("backward") else 1)

    def do_mirror(self, m):
        ip = str(m.get("ip", "")).strip()
        if not m.get("on"):
            self.robot.mirror.stop()
        elif not ip or any(c not in "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.-:" for c in ip):
            raise self.RobotError("Type the real robot's IP address first, for example 10.10.10.10")
        else:
            self.robot.mirror.start(ip)

    def do_clear_sheet(self, m):
        self.robot.clear_sheet()

    def do_between_jaws(self, m):
        tool = arm.pose(arm.forward(self.robot.joints(), self.robot.tcp))
        if tool[2] > 0.02 or self.robot.finger_positions().min() < 0.005:
            raise self.RobotError("Open the gripper and move it down to the table first (z below 0.02).")
        self.robot.part_between_jaws(int(m.get("n") or self.robot.last_part))

    def do_push_sheet(self, m):
        self.robot.push_sheet()

    # the sheet and its workspace
    def sheet(self):
        """Where the sheet really lies, seen from the robot: x, y in metres and its turn in degrees."""
        node = self.robot.getFromDef("SHEET")
        if node is None:
            return None
        base = np.array(self.robot.getSelf().getOrientation()).reshape(3, 3)
        at = base.T @ (np.array(node.getPosition()) - self.robot.getSelf().getPosition())
        turn = base.T @ np.array(node.getOrientation()).reshape(3, 3)
        return {"x": float(at[0]), "y": float(at[1]), "turn": float(np.degrees(np.arctan2(turn[1, 0], turn[0, 0]))),
                "pushed": self.robot.sheet_pushed is not None}

    def do_move_sheet(self, m):
        robot, node = self.robot, self.robot.getFromDef("SHEET")
        x, y, turn = float(m["x"]), float(m["y"]), radians(float(m["turn"]))
        if not (-0.19 <= x <= 0.49 and -0.29 <= y <= 0.29):
            raise self.RobotError("The sheet must stay on the table: x between -0.19 and 0.49 m, y between -0.29 and 0.29 m.")
        if np.hypot(x, y) < 0.20:
            raise self.RobotError("That is under the robot's base. Keep the middle of the sheet 0.20 m or more away from it.")
        base = np.array(robot.getSelf().getOrientation()).reshape(3, 3)
        height = node.getField("translation").getSFVec3f()[2]
        at = base @ [x, y, 0] + robot.getSelf().getPosition()
        way = base @ [cos(turn), sin(turn), 0]
        node.getField("translation").setSFVec3f([float(at[0]), float(at[1]), float(height)])
        node.getField("rotation").setSFRotation([0, 0, 1, float(np.arctan2(way[1], way[0]))])
        robot.sheet_pushed = None
        robot.tick()
        robot.clear_sheet()
        if m.get("teach"):
            self.do_teach_sheet(m)

    def do_teach_sheet(self, m):
        name = self.name(m)
        self.robot.sheet_pushed = None
        self.robot.teach_sheet(name)
        self.send("note", text=f'The robot now knows the sheet as workspace "{name}".')

    def do_delete_workspace(self, m):
        if m["name"] == "W1":
            raise self.RobotError("W1 is the standard workspace and stays. Teach the sheet again to change it.")
        self.robot.workspaces.pop(m["name"], None)
        self.robot.frames.pop(m["name"], None)

    def name(self, m):
        name = str(m.get("name", "")).strip()
        if not name or not all(c.isalnum() or c in "_-" for c in name):
            raise self.RobotError("Give it a name: letters, digits, _ or -, no spaces.")
        return name

    # ------------------------------------------------------------------ the student's program
    def do_run(self, m):
        self.stop_program(quiet=True)
        path = os.path.join(self.folder, "program.py")
        with open(path, "w", encoding="utf-8") as file:
            file.write(m["code"])
        command = [sys.executable, "-u", path]
        if self.port != 40001:              # tell PyNiryo this simulator's port without touching the program
            command = [sys.executable, "-u", "-c", "import runpy, sys, pyniryo.api.tcp_client as c\n"
                       f"c.TCP_PORT = {self.port}\nrunpy.run_path(sys.argv[1], run_name='__main__')", path]
        env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
        for key in ("WEBOTS_CONTROLLER_URL", "WEBOTS_ROBOT_NAME"):
            env.pop(key, None)
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self.program = subprocess.Popen(command, cwd=m.get("folder") or self.folder, env=env, stdin=subprocess.DEVNULL,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, creationflags=flags)
        self.send("output", text="", clear=True)
        threading.Thread(target=self.read_output, args=(self.program,), daemon=True).start()

    def read_output(self, program):
        seen = ""
        for line in program.stdout:
            text = line.decode("utf-8", "replace")
            seen += text
            self.output.put(text.replace(self.folder + os.sep, ""))
        code = program.wait()
        if "No module named 'pyniryo'" in seen:
            self.output.put(f"\nPyNiryo is missing. In a terminal:  {sys.executable} -m pip install pyniryo\n")
        if program in self.killed:
            self.killed.discard(program)
        else:
            self.output.put("\n[finished]\n" if code == 0 else "\n[ended with an error: read the last lines above]\n")

    def stop_program(self, quiet=False):
        if self.program is not None and self.program.poll() is None:
            self.killed.add(self.program)
            self.program.kill()
            if not quiet:
                self.output.put("\n[stopped by you]\n")
