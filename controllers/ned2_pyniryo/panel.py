"""The control panel: the web page in plugins/robot_windows/ned2_panel talks to the robot through this file.

Webots carries text between the page and the controller. Both sides send JSON packed as base64,
so that quotes and line breaks in a student's program arrive unchanged.
"""
import base64
import hmac
import json
import os
import queue
import re
import secrets
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import webbrowser
from pathlib import Path

import numpy as np

import kinematics as arm
from planner import Planner
from real_link import RealLink
from scene import MOST, overlap
from tool import GAP, TOOLS

AXES = ("x", "y", "z", "roll", "pitch", "yaw")
MOVES = ("jog_joint", "jog_pose", "home", "gripper", "go_to_pose", "go_to_saved", "point_down", "tool")    # dropped while the arm is still moving
TABLE = ("place", "add", "remove", "layout", "layout_open", "clear_sheet", "between_jaws", "push_sheet", "part", "belt_part", "clips", "sensor", "copy_cell",
         "teach", "touch_start")

if "WEBOTS_ORIGINAL_LD_LIBRARY_PATH" in os.environ:         # Linux: Webots puts its own libraries before the system's. The browser,
    os.environ["LD_LIBRARY_PATH"] = os.environ["WEBOTS_ORIGINAL_LD_LIBRARY_PATH"]     # started from here, would load them and fail.


def address(robot_name):
    """The panel's web address. Webots serves it on its own port, which is the name of its temporary folder."""
    folder = os.path.basename(os.environ.get("WEBOTS_INSTANCE_PATH", "").rstrip("/\\"))
    port = folder if folder.isdigit() else "1234"
    return f"http://localhost:{port}/robot_windows/ned2_panel/ned2_panel.html?name={robot_name}"


def panel_key():
    """The key every order from the page must carry. Webots' port is open to the whole network and to any web page in the
    browser, and the page can run Python programs: without a key anybody could do that on this computer.
    It is kept in the home folder, so that a browser has to be given it only once."""
    file = Path.home() / ".ned2-simulator-key"
    try:
        key = file.read_text().strip()
        if re.fullmatch("[0-9a-f]{32}", key):
            return key
    except (OSError, ValueError):
        pass
    key = secrets.token_hex(16)
    try:
        file.touch(mode=0o600)
        file.chmod(0o600)
        file.write_text(key)
    except OSError:
        pass                                # then it is the key for this run only
    return key


def programs_folder():
    """Where the students' programs are kept: a folder in Documents, or in the home folder when there is none."""
    wanted = os.environ.get("NED2_PROGRAMS")
    home = Path.home()
    for folder in ([Path(wanted)] if wanted else []) + [home / "Documents" / "Ned2 programs", home / "Ned2 programs"]:
        try:
            if folder.parent.is_dir():
                folder.mkdir(exist_ok=True)
                os.listdir(folder)          # macOS asks the user about Documents; after a no the folder can be seen but not read
                return folder
        except OSError:
            continue
    return Path(tempfile.mkdtemp(prefix="ned2_programs_"))


def page_sum(*names):
    """A short sum over the panel's page, so that a browser with an older copy notices it. Same sum as in the page.
    With names: over these files beside the page."""
    total, folder = 0, Path(__file__).resolve().parents[2] / "plugins" / "robot_windows" / "ned2_panel"
    for name in names or ("ned2_panel.html",):
        for byte in (folder / name).read_bytes():
            total = (total * 31 + byte) % 1000003
    return str(total)


class Panel:
    def __init__(self, robot, port, error_type):
        self.robot, self.port, self.RobotError = robot, port, error_type
        self.todo = []
        self.heard = 0.0                    # when the page last said hello
        self.held, self.held_at = None, 0.0  # the jog button that is held down, and when the page last said so
        self.sent = 0.0
        self.drag = None                    # the gripper is being dragged in the 3D view: the page's last message
        self.drag_at, self.drag_start, self.blocked = 0.0, None, False
        self.watched, self.seen, self.seen_at, self.seen_sent = 0.0, None, 0.0, 0.0     # the 3D view: when it last said so, what it was sent
        self.camera_at = 0.0
        self.browser = bool(os.environ.get("NED2_BROWSER"))         # started without Webots' window: the page opens by itself
        self.started, self.opened = time.time(), False
        # For the end without a window: seconds since the last hello (None: no page yet), what the last page said it does, when poll() last ran
        self.silent, self.leaving, self.asleep, self.polled = None, False, False, 0.0
        self.key = panel_key()
        self.refused_at, self.invited_at, self.invited = 0.0, 0.0, 0        # pages without the key: see refuse()
        self.asked = {}                     # frames in which an open page shows the pose, and when it last said so
        self.working = False
        self.program = None
        self.output = queue.Queue()
        self.killed = set()
        self.folder = tempfile.mkdtemp(prefix="ned2_program_")
        self.programs = programs_folder()
        self.layouts = self.programs / "Table layouts"
        self.examples = Path(__file__).resolve().parents[2] / "examples"
        self.touch = None                   # teaching a workspace by touching its markers: {"kind", "n", "name", "points"}
        self.real, self.on_real, self.follows = RealLink(self), False, False
        self.page, self.view_sum = page_sum(), page_sum("view3d/view3d.js", "view3d/model.json")
        self.filmed = 0.0                       # when a page last asked for the camera picture
        self.planner = Planner(self.send)
        self.custom_until, self.custom_asked = 0.0, 0.0             # the CUSTOM button: pressed until then; when a program last asked for it
        self.first_table = self.table()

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
            except (ValueError, RecursionError):
                continue                    # Webots' own "init robot window"
            if not isinstance(message, dict):
                continue
            if not hmac.compare_digest(str(message.get("key")).encode(), self.key.encode()):
                self.refuse(message)
                continue
            self.heard = time.time()
            what = message.get("do")
            if what == "hello":
                self.silent, self.leaving, self.asleep = 0.0, False, False
                # Several pages can be open, each with its own choices. So nothing here is switched off, it only runs out.
                if message.get("frame"):
                    self.asked[str(message["frame"])] = time.time()
                if message.get("view"):
                    self.watched = time.time()
                if message.get("camera"):
                    self.filmed = time.time()
            elif what == "stop":
                self.stop_program()
            elif what == "bye":             # a page was closed, or it is only loading again
                self.leaving = True
            elif what == "asleep":          # the browser puts a tab to sleep that nobody has looked at for long
                self.asleep = True
            elif what == "quit":            # only offered when Webots was started without its window
                self.quit()
            elif what == "try":             # something is being dragged in the plan of the table: may it lie there?
                self.try_place(message)
            elif what in ("step", "continue", "pause"):     # for a running program: see run_program.py
                self.tell_program(what[0])
            elif what == "hold":            # a jog button is being held: sent again and again until it is let go
                key = (message.get("joint"), message.get("axis"), message.get("sign"))
                if key == self.held:
                    self.held_at = time.time()
                elif not (self.working or self.todo):
                    self.held, self.held_at = key, time.time()
                    self.todo.append(message)
            elif what == "release":
                self.held = None
            elif what == "drag":            # the gripper is being dragged in the 3D view: sent again and again
                if self.drag is not None or not (self.working or self.todo):
                    if self.drag is None:
                        self.todo.append({"do": "chase"})
                    self.drag, self.drag_at = message, time.time()
            elif what in MOVES and (self.working or self.todo):
                pass                        # a held button must not pile up moves
            else:
                self.todo.append(message)
        self.real.poll()
        self.planner.poll()
        if (self.on_real or self.follows) and not (self.on_real and self.program_runs()):
            self.on_real = False
            if self.follows:                # the arm was shown for this run only
                self.follows = False
                self.robot.mirror.stop()
        while not self.output.empty():
            news = self.output.get()
            news = news() if callable(news) else news
            if isinstance(news, dict):
                self.send("line", **news)
            else:
                self.send("output", text=news)
        now = time.time()
        if self.browser and self.silent is not None:
            # Webots without a window ends with its last page: 8 s after it said goodbye (a page that only loads again is back
            # by then), or after a minute without a word, because a browser that is quit often loses the goodbye.
            # Only time in which this runs counts: after a long calculation, or when the computer has slept, an open page
            # must first get its chance to speak.
            self.silent += min(now - self.polled, 0.2)
            if self.silent > 8 and self.leaving or self.silent > 60 and not self.asleep:
                self.silent = None
                self.quit()
        self.polled = now
        if self.browser and not self.opened and now - self.started > 6:
            self.opened = True              # Webots opens the page by itself, unless somebody closed it there; an old page has answered by now
            if not self.heard:
                self.open_page()
        if now - self.watched < 3:
            if now - self.seen_at > 0.03:
                self.seen_at, news = now, self.view()
                if news != self.seen or now - self.seen_sent > 1:
                    self.seen, self.seen_sent = news, now
                    self.send("view3d", **news)
            if now - self.filmed < 3 and now - self.camera_at > 0.13:
                self.camera_at = now
                self.send("camera", picture=base64.b64encode(self.robot.jpeg(self.robot.picture_now(), 80)).decode())
        if now - self.sent > 0.5 and now - self.heard >= 3:
            self.sent = now
            self.send("ready")              # sign of life: an open page answers this with "hello"
        elif now - self.sent > 0.1 and now - self.heard < 3:
            self.sent = now
            self.send("state", **self.state())

    def open_page(self):
        """Open the page in this computer's browser, with the key. Never print this address: Webots sends whatever the
        controller prints to everybody who is connected to its port."""
        webbrowser.open(address(self.robot.getName()) + "#key=" + self.key)

    def refuse(self, message):
        """An order without the right key. It is not carried out. Our own page gets the key when it asks: the browser on
        this computer is then opened with it. Whoever asks from elsewhere only opens a tab here, and not many of them."""
        now = time.time()
        if message.get("do") == "ask":
            if now - self.invited_at > 5 and self.invited < 10:
                self.invited_at, self.invited, self.opened = now, self.invited + 1, True
                self.open_page()
        elif now - self.refused_at > 0.05:
            self.refused_at = now
            self.send("locked", me=str(message.get("me"))[:20], page=self.page)

    def quit(self):
        """End Webots. A table with other sheets, conveyors or parts than at the start is kept as the layout "Last table"."""
        self.stop_program(quiet=True)
        if self.table() != self.first_table:
            try:
                self.write_layout(self.layouts / "Last table.json")
            except OSError:
                pass
        self.robot.simulationQuit(0)

    def table(self):
        """Where the sheets and belts are, and which parts exist. Not where the parts are: every program moves those."""
        layout = self.robot.scene.layout()
        return {**layout, "parts": [part["n"] for part in layout["parts"]], "tool": self.robot.tool.key}

    def view(self):
        """What moves in the 3D view. Sent about 30 times a second while the view is open and something moves."""
        robot = self.robot
        me = np.eye(4)
        me[:3, :3], me[:3, 3] = robot.scene.base, robot.scene.spot
        back = np.linalg.inv(me)
        poses = {n: back @ np.array(node.getPose()).reshape(4, 4) for n, node in robot.scene.nodes["part"].items()}
        return {"q": [round(float(v), 4) for v in robot.joints()], "fingers": [round(float(v), 4) for v in robot.finger_positions()],
                "parts": {n: [round(float(v), 4) for v in pose[:3].T.reshape(-1)] for n, pose in poses.items()},
                "belts": {n: round(belt.travelled, 3) for n, belt in robot.belts.items()},
                "led": robot.led.get(), "blocked": self.blocked}

    def state(self):
        robot = self.robot
        joints = robot.joints()
        tool = arm.forward(joints, robot.tcp)
        in_frame = {}
        for name, when in list(self.asked.items()):
            try:
                if time.time() - when > 3:
                    raise self.RobotError("nobody asks for it any more")
                in_frame[name] = arm.pose(np.linalg.inv(robot.frame(name)) @ tool)
            except self.RobotError:
                del self.asked[name]
        table = robot.scene.layout()
        for row in table["sheets"]:
            row["pushed"] = row["n"] in robot.sheets_pushed
        for row in table["belts"]:
            row.update(robot.belts[row["n"]].state())
        for kind in ("sheet", "belt"):
            for row in table[kind + "s"]:
                row["workspace"] = robot.scene.name(kind, row["n"])
        for row in table["parts"]:
            row["z"] = round(robot.scene.place("part", row["n"])[2], 3)
        at = arm.pose(tool)
        if self.touch and (self.touch["kind"], self.touch["n"]) not in robot.scene.targets():
            self.touch = None
        return {
            "page": self.page,
            "time": round(robot.getTime(), 2),
            "browser": self.browser,
            "view": self.view_sum,
            "touch": self.touch and self.touch_state(),
            "real": self.real.state(),
            "joints": [float(v) for v in joints],
            "limits": [[float(low), float(high)] for low, high in arm.LIMITS],
            "pose": at,
            "in_frame": in_frame,
            "frames": sorted(robot.frames),
            "workspaces": sorted(robot.workspaces),
            "poses": sorted(robot.poses),
            "saved": robot.poses,
            "speed": robot.speed,
            "collision": robot.collision,
            "open": bool(robot.finger_positions().min() + GAP > 0.015) if robot.tool.kind == "jaws" else not robot.holding,
            "mounted": robot.tool.key,
            "custom": time.time() - self.custom_asked < 5,
            "moving": self.working,
            "running": self.program_runs(),
            "on_real": self.on_real and self.program_runs(),
            "table": table,
            "taught": {name: [[round(v, 4) for v in point] for point in points] for name, points in robot.workspaces.items()},
            "off": {name: robot.workspace_error(name) for name in robot.workspaces},
            "tcp": [round(v, 5) for v in arm.pose(robot.tcp)],
            "tool": [round(at[0], 4), round(at[1], 4), round(at[2], 4), round(at[5], 3)],
            "port": self.port,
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
                self.send("error", text=str(error), table=message.get("do") in TABLE)
            except (AttributeError, TypeError, ValueError, KeyError) as error:
                self.send("error", text=f"The simulator could not do this: {error!r}", table=message.get("do") in TABLE)
            except Exception as error:      # a fault in the simulator itself must not end the simulation
                traceback.print_exc()
                self.send("error", text=f"The simulator has a fault here: {error!r}", table=message.get("do") in TABLE)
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

    def do_chase(self, m):
        """The gripper follows the mouse. When it is let go, the arm finishes the short rest of the way."""
        robot, shown = self.robot, None

        def wanted():
            nonlocal shown
            m, silent = self.drag, time.time() - self.drag_at
            if silent > (8.0 if m.get("last") else 0.6):            # the page is gone, or the arm does not get there
                return None
            if m.get("id") != shown:                                # taken hold of (again): turns count from here
                shown, self.drag_start = m.get("id"), arm.forward(robot.goal, robot.tcp)
            x, y, z = map(float, m["at"])
            target = self.drag_start.copy()
            target[:3, :3] = arm.rotation(0, 0, float(m.get("turn", 0))) @ target[:3, :3]
            target[:3, 3] = x, y, max(z, 0.001)                     # not into the table
            return target, bool(m.get("last"))

        def blocked(now):
            self.blocked = now
        try:
            robot.chase(wanted, blocked)
        finally:
            self.drag, self.blocked = None, False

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
        self.robot.hold(not m["open"])

    def do_tool(self, m):
        """Put another tool on the arm."""
        if m.get("tool") not in TOOLS:
            raise self.RobotError("The simulator does not have this tool.")
        if self.program_runs():
            raise self.RobotError("A program is running. Stop it before you change the tool.")
        self.robot.change_tool(m["tool"])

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

    # the table
    def try_place(self, m):
        try:
            why = self.robot.scene.problem(m["kind"], m.get("n"), float(m["x"]), float(m["y"]), float(m["turn"]))
        except (KeyError, TypeError, ValueError):
            return
        self.send("tried", seq=m.get("seq"), why=why)

    def do_place(self, m):
        robot, kind, n = self.robot, str(m["kind"]), int(m["n"])
        robot.scene.move(kind, n, float(m["x"]), float(m["y"]), float(m["turn"]))
        if kind == "sheet":
            robot.sheets_pushed.pop(n, None)
        if m.get("teach") and (kind, n) in robot.scene.targets():
            robot.teach(kind, n)

    def do_add(self, m):
        robot, kind = self.robot, str(m["kind"])
        place = [float(m[key]) for key in ("x", "y", "turn")] if m.get("x") is not None else []
        n = robot.scene.add(kind, *place, **({"colour": m["colour"], "shape": m["shape"]} if kind == "part" else {}))
        if (kind, n) in robot.scene.targets():
            robot.teach(kind, n)
        self.send("added", what=kind, n=n)

    def do_remove(self, m):
        self.robot.scene.remove(str(m["kind"]), int(m["n"]))

    def do_layout(self, m):
        """Make the table look like this layout. Without `taught` every workspace is taught where it lies."""
        robot = self.robot
        robot.scene.load(m["layout"])
        robot.sheets_pushed.clear()
        taught = m.get("taught") or {}
        for kind, n in robot.scene.targets():       # undo: the robot believes again what it believed then
            points = taught.get(robot.scene.name(kind, n))
            robot.teach(kind, n, points=points and [list(map(float, point)) for point in points])

    def do_layout_save(self, m):
        name = self.file_name(m, ".json")
        path = self.layouts / name
        if m.get("new") and path.exists():
            raise self.RobotError(f"There is a layout called {path.stem} already. Choose another name, or open that one first.")
        try:
            self.write_layout(path)
        except OSError as error:
            raise self.RobotError(f"The layout could not be saved in {self.layouts}: {error.strerror or error}")
        self.send("layout_saved", name=path.stem, folder=str(self.layouts))
        self.do_files(m)

    def write_layout(self, path):
        layout = self.robot.scene.layout()
        rows = f'"tool": "{self.robot.tool.key}",\n' + ",\n".join(f'"{kind}": [\n  ' + ",\n  ".join(map(json.dumps, rows)) + "\n ]" for kind, rows in layout.items())
        self.layouts.mkdir(exist_ok=True)
        path.write_text("{" + rows + "}\n", encoding="utf-8")

    def do_layout_open(self, m):
        path = (self.examples / "layouts" if m.get("example") else self.layouts) / self.file_name(m, ".json")
        try:
            layout = json.loads(path.read_text(encoding="utf-8"))
            if layout.get("tool") in TOOLS:
                self.do_tool(layout)
            self.do_layout({"layout": layout})
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            raise self.RobotError(f"{path.name} can't be read as a layout.") from None
        self.send("layout_opened", name=path.stem, example=bool(m.get("example")))

    def do_look_at(self, m):
        """Move the arm to where the camera sees all four markers of this sheet or conveyor."""
        kind, n = str(m["kind"]), int(m["n"])
        pose, name = self.robot.look_at(kind, n), self.robot.scene.name(kind, n)
        self.send("view", what=kind, n=n, name=name,
                  line=f"robot.move(PoseObject({', '.join(f'{v:.3f}' for v in pose)}))      # the camera sees {name}")

    def do_clips(self, m):
        """Clip the four markers onto a conveyor, or take them off."""
        robot, n = self.robot, int(m["n"])
        robot.scene.set_clips(n, bool(m.get("on")))
        robot.scene.settle()
        if m.get("on"):
            robot.teach("belt", n)

    def do_sensor(self, m):
        """Slide the IR sensor along the belt. The clips go with it, so the workspace has to be taught again."""
        robot, n = self.robot, int(m["n"])
        robot.scene.set_sensor(n, float(m["at"]))
        robot.scene.settle()
        if m.get("teach") and ("belt", n) in robot.scene.targets():
            robot.teach("belt", n)

    # teaching by touching: what is done on the real robot with its calibration pin
    def touch_state(self):
        robot, touch = self.robot, self.touch
        markers = robot.scene.markers(touch["kind"], touch["n"])
        k = len(touch["points"])
        off = [round(float(np.linalg.norm(np.subtract(point, marker))) * 1000, 1) for point, marker in zip(touch["points"], markers)]
        return {"kind": touch["kind"], "n": touch["n"], "name": touch["name"], "k": k, "off": off,
                "marker": [round(float(v), 5) for v in markers[min(k, 3)]],
                "tip": [round(float(v), 5) for v in arm.forward(robot.joints(), robot.tcp)[:3, 3]]}

    def do_touch_start(self, m):
        robot, (kind, n) = self.robot, self.robot.target(str(m["kind"]), int(m["n"]))
        robot.check_name(kind, n, self.name(m))
        self.touch = {"kind": kind, "n": n, "name": self.name(m), "points": []}
        if robot.tool.kind == "jaws":       # closed jaws end in one point, which is the tip that touches
            robot.grasp()
        self.do_touch_near(m)

    def do_touch_near(self, m):
        """Bring the tip near the next marker: up to a centimetre beside it and about two above, as a hand does in freedrive."""
        robot, touch = self.robot, self.touch
        if not touch or len(touch["points"]) > 3:
            return
        x, y, z = robot.scene.markers(touch["kind"], touch["n"])[len(touch["points"])]
        way, off = robot.random.uniform(-np.pi, np.pi), robot.random.uniform(0.005, 0.010)
        x, y, z = x + off * np.cos(way), y + off * np.sin(way), z + robot.random.uniform(0.015, 0.022)
        now = arm.pose(arm.forward(robot.goal, robot.tcp))
        yaw = float(np.arctan2(y, x))
        if now[2] < z + 0.03:               # up first, then across
            robot.go(arm.matrix(*now[:2], z + 0.03, *now[3:]))
        robot.go(arm.matrix(x, y, z + 0.03, 0.0, 1.5708, yaw))
        robot.go(arm.matrix(x, y, z, 0.0, 1.5708, yaw))

    def do_touch_save(self, m):
        robot, touch = self.robot, self.touch
        if not touch:
            return
        k = len(touch["points"])
        markers = robot.scene.markers(touch["kind"], touch["n"])
        tip = arm.forward(robot.joints(), robot.tcp)[:3, 3]
        far = [float(np.linalg.norm(tip - marker)) for marker in markers]
        if int(np.argmin(far)) != k and min(far) < 0.03:
            raise self.RobotError(f"The tip is at marker {int(np.argmin(far)) + 1}, but marker {k + 1} is next. The order matters: clockwise, seen from above.")
        if far[k] > 0.03:
            raise self.RobotError(f"The tip is {far[k] * 1000:.0f} mm away from marker {k + 1}. Move it onto the marker first.")
        touch["points"].append([float(v) for v in tip])
        if k < 3:
            self.do_touch_near(m)
            return
        off = self.touch_state()["off"]
        robot.teach(touch["kind"], touch["n"], touch["name"], touch["points"])
        self.touch = None
        self.send("touched", what=touch["kind"], n=touch["n"], name=touch["name"], off=off)
        robot.go(robot.home)

    def do_touch_back(self, m):
        if self.touch and self.touch["points"]:
            self.touch["points"].pop()
            self.do_touch_near(m)

    def do_touch_cancel(self, m):
        self.touch = None
        self.robot.go(self.robot.home)

    # the real robot, see real_link.py
    def do_real(self, m):
        what = str(m["what"])
        if what not in ("about", "close", "tool", "freedrive", "point", "touch_start", "touch_save", "touch_back", "touch_cancel", "pose", "take_pose"):
            raise self.RobotError(f"The panel does not know {what!r}.")
        if what not in ("about", "close") and not self.real.info:
            raise self.RobotError("Check the robot first (step 1).")
        getattr(self.real, what)(m)

    def do_copy_cell(self, m):
        """Put sheets and conveyors where the real robot has its workspaces. What lies there already makes room."""
        robot, scene = self.robot, self.robot.scene
        if not self.real.info:
            raise self.RobotError("Check the robot first (step 1).")
        known, layout, taught = self.real.info["workspaces"], scene.layout(), dict(robot.workspaces)
        rows, letters = {"sheet": layout["sheets"], "belt": layout["belts"]}, {"sheet": "W", "belt": "C"}
        usual = [f"{letter}{n}" for letter in "WC" for n in range(1, 5)]
        name_of = lambda kind, row: row.get("name") or f"{letters[kind]}{row['n']}"
        copied, left_out, most = [], [], 0.0
        for name in m.get("names") or sorted(known):
            row = name in known and scene.fit(name, known[name])
            if not row:
                left_out.append(f"{name}: its size fits neither a sheet nor the markers of a conveyor")
                continue
            kind, error = row.pop("kind"), row.pop("error")
            place = row["x"], row["y"], row["turn"]
            me, why = scene.box(kind, *place), scene.off_table(kind, *place)
            if any(overlap(me, other) for _, _, _, other in copied):
                why = "it lies on another workspace that was just copied"
            same = next((old for old in rows[kind] if name_of(kind, old) == name), None)
            stay = {other: [old for old in olds if old is not same and name_of(other, old) != name
                            and not overlap(me, scene.box(other, old["x"], old["y"], old["turn"]))] for other, olds in rows.items()}
            free = [n for n in range(1, MOST[kind] + 1) if n not in [old["n"] for old in stay[kind]]]
            n = same["n"] if same else int(name[1]) if name in usual and name[0] == letters[kind] and int(name[1]) in free else next(iter(free), None)
            if n is None:
                why = f"there is no room for another {'sheet' if kind == 'sheet' else 'conveyor'}"
            elif name in usual and name != f"{letters[kind]}{n}":
                why = "in the simulator this name belongs to another object"
            if why:
                left_out.append(f"{name}: {why}")
                continue
            row = {"n": n, **{key: round(value, 4) if isinstance(value, float) else value for key, value in row.items()}}
            if name != name_of(kind, row):
                row["name"] = name
            rows = {**stay, kind: [*stay[kind], row]}
            copied.append((name, kind, place, me))
            taught[name], most = known[name], max(most, error)
        if copied:
            for _, kind, place, _ in copied:
                if kind == "belt":                  # parts in its way are put aside first
                    scene.make_room(*place)
            self.do_layout({"layout": {"sheets": rows["sheet"], "belts": rows["belt"], "parts": scene.layout()["parts"]}, "taught": taught})
        self.send("copied", names=[name for name, *_ in copied], error=most, left_out=left_out)

    def hint(self, text):
        if self.program_runs():
            self.output.put(f"[{text}]\n")

    def do_part(self, m):
        self.robot.part_at_random(self.robot.scene.number("part", int(m["n"])), m.get("sheet"))

    def do_belt_part(self, m):
        self.belt(m).put_part(int(m.get("part") or self.robot.next_part()))

    def do_belt(self, m):                   # works like the buttons on the real conveyor box, also without a program
        belt = self.belt(m)
        belt.control(bool(m.get("on")), int(m.get("speed", belt.speed)), -1 if m.get("backward") else 1)
        belt.to_sensor = bool(m.get("to_sensor"))

    def belt(self, m):
        return self.robot.belts[self.robot.scene.number("belt", int(m.get("n") or 1))]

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
        self.robot.part_between_jaws(self.robot.scene.number("part", int(m.get("n") or self.robot.last_part)))

    def do_push_sheet(self, m):
        self.robot.push_sheet(self.robot.scene.number("sheet", int(m["n"])))

    def do_teach(self, m):
        """Teach a workspace at once, with the true places of its markers."""
        kind, n, name = str(m["kind"]), int(m["n"]), self.name(m)
        self.robot.teach(*self.robot.target(kind, n), name)
        self.send("note", text=f'The robot now knows {"this sheet" if kind == "sheet" else "these four markers"} as workspace "{name}".')

    def do_delete_workspace(self, m):
        self.robot.forget_workspace(str(m["name"]))

    def name(self, m):
        name = str(m.get("name", "")).strip()
        if not name or not all(c.isalnum() or c in "_-" for c in name):
            raise self.RobotError("Give it a name: letters, digits, _ or -, no spaces.")
        return name

    # ------------------------------------------------------------------ the folder with the students' programs
    def file_name(self, m, ending=".py"):
        name = str(m.get("name", "")).strip()
        name = name[:-len(ending)] if name.lower().endswith(ending) else name
        if not name or not all(c.isalnum() or c in "_- " for c in name) or len(name) > 60:
            raise self.RobotError(f"Give the {'program' if ending == '.py' else 'layout'} a name: letters, digits, spaces, _ or -.")
        return name + ending

    def do_files(self, m=None):
        def names(folder, ending="*.py"):
            try:
                return sorted((f.name if ending == "*.py" else f.stem for f in folder.glob(ending)), key=str.lower)
            except OSError:
                return []
        self.send("files", folder=str(self.programs), mine=names(self.programs), examples=names(self.examples),
                  layouts=names(self.layouts, "*.json"), example_layouts=names(self.examples / "layouts", "*.json"))

    def do_file_open(self, m):
        name = self.file_name(m)
        folder = self.examples if m.get("example") else self.programs
        try:
            text = (folder / name).read_text(encoding="utf-8", errors="replace")
        except OSError as error:
            raise self.RobotError(f"{name} could not be opened: {error.strerror or error}")
        self.send("file", name=name, text=text, example=bool(m.get("example")))

    def do_file_save(self, m):
        name = self.file_name(m)
        path = self.programs / name
        if m.get("new") and path.exists():
            raise self.RobotError(f"There is a program called {name} already. Choose another name, or open that one first.")
        try:
            with open(path, "w", encoding="utf-8", newline="\n") as file:
                file.write(str(m["text"]))
        except OSError as error:
            raise self.RobotError(f"{name} could not be saved in {self.programs}: {error.strerror or error}")
        self.send("saved", name=name, folder=str(self.programs))
        self.do_files()

    def do_show_folder(self, m):
        folder = str(self.programs)
        if sys.platform == "win32":
            os.startfile(folder)
        else:
            subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", folder])

    # ------------------------------------------------------------------ positions in a program, before it runs
    def do_check(self, m):
        """Can the arm reach the positions written in the program? Answers with one sentence per position that it can't."""
        robot, results = self.robot, []
        for item in m["items"][:80]:
            values, problem = [float(v) for v in item["values"]], ""
            if item["kind"] == "JointsPosition":
                for n, (value, (low, high)) in enumerate(zip(values, arm.LIMITS), 1):
                    if not low <= value <= high:
                        problem = f"Joint {n} turns from {low:.2f} to {high:.2f} rad. {value:g} is outside."
                        break
            else:
                for axis, value in zip("xyz", values):
                    low, high = arm.BOX[axis]
                    if not low <= value <= high:
                        problem = f"{axis} = {value:g} m is outside what the robot accepts ({low:g} to {high:g} m)."
                        break
                if not problem and arm.inverse(arm.matrix(*values), np.array(robot.goal, float), robot.tcp) is None:
                    problem = ("The arm cannot reach this position: it is too far away, too close to the base, or the "
                               "gripper cannot point this way there.")
            results.append({"key": item["key"], "problem": problem})
        self.send("checked", results=results)

    def do_custom(self, m):
        """The CUSTOM button: the page says twice a second that it is held. A short press lasts long enough for a program that looks ten times a second."""
        self.custom_until = time.time() + (1.0 if m["down"] else 0.3)

    def custom_button(self):
        self.custom_asked = time.time()
        return time.time() < self.custom_until

    def do_plan(self, m):
        """Where would this program move the arm, starting from here? The answer comes later: see planner.py."""
        path = os.path.join(str(self.programs), "program.py")               # the folder it would run in
        self.planner.ask({**self.robot.snapshot(), "code": str(m["code"]), "path": path}, m.get("about"))

    # ------------------------------------------------------------------ the student's program
    def program_runs(self):
        return self.program is not None and self.program.poll() is None

    def do_run(self, m):
        """Run the program in the simulator or, with `real`, the same program on the real robot."""
        self.stop_program(quiet=True)
        self.on_real, where = bool(m.get("real")), []
        if self.on_real:
            if not self.real.info:
                raise self.RobotError("Check the robot first (step 1).")
            if self.real.busy:
                raise self.RobotError("The robot is still busy with the last task.")
            where = [self.real.address, str(max(1, min(100, int(m.get("speed", 25)))))]
            if m.get("follow") and not self.robot.mirror.on:
                self.follows = True
                self.robot.mirror.start(self.real.address.partition(":")[0])
        path = os.path.join(self.folder, "program.py")
        with open(path, "w", encoding="utf-8", newline="\n") as file:
            file.write(m["code"])
        runner = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_program.py")
        command = [sys.executable, "-u", runner, path, str(self.port), "step" if m.get("step") else "run", *where]
        env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
        for key in ("WEBOTS_CONTROLLER_URL", "WEBOTS_ROBOT_NAME"):
            env.pop(key, None)
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self.program = subprocess.Popen(command, cwd=str(self.programs), env=env, stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, creationflags=flags)
        self.send("output", text="", clear=True)
        self.robot.cycle = None
        threading.Thread(target=self.read_output, args=(self.program, not self.on_real and not m.get("step")), daemon=True).start()

    def tell_program(self, letter):
        if self.program_runs():
            try:
                self.program.stdin.write(letter.encode() + b"\n")
                self.program.stdin.flush()
            except OSError:
                pass

    def read_output(self, program, timed):
        seen = ""
        for line in program.stdout:
            text = line.decode("utf-8", "replace")
            if "\x00" in text:                  # a message from run_program.py: which line comes next
                text, _, news = text.partition("\x00")
                try:
                    self.output.put(json.loads(news))
                except ValueError:
                    pass
                if not text:
                    continue
            seen += text
            self.output.put(text.replace(self.folder + os.sep, ""))
        code = program.wait()
        if "No module named 'pyniryo'" in seen:
            self.output.put(f"\nPyNiryo is missing. In a terminal:  {sys.executable} -m pip install pyniryo\n")
        if program in self.killed:
            self.killed.discard(program)
        else:
            if code == 0 and timed:
                self.output.put(self.cycle_time)
            self.output.put("\n[finished]\n" if code == 0 else "\n[ended with an error]\n")

    def cycle_time(self):
        """One line for the output: how long the program took, and what the time went into."""
        cycle = self.robot.cycle
        if not cycle:
            return ""                           # the program never spoke to the robot
        spent = {key: value - cycle["before"][key] for key, value in self.robot.spent.items()}
        total = cycle["inside"] + cycle["between"]
        parts = {"arm": spent["moves"], {"jaws": "gripper", "vacuum": "vacuum", "magnet": "magnet"}[self.robot.tool.kind]: spent["tool"],
                 "camera": spent["camera"], "waiting": max(0.0, total - sum(spent.values()))}
        return f"\nCycle time: {total:.1f} s (" + ", ".join(f"{name} {value:.1f} s" for name, value in parts.items() if value >= 0.05) + ")\n" if total >= 0.05 else ""

    def stop_program(self, quiet=False):
        if self.program_runs():
            self.killed.add(self.program)
            self.program.kill()
            self.send("sound", stop=True)
            if not quiet:
                self.output.put("\n[stopped by you]\n" + ("The robot still finishes the command it is in, then it stands still.\n" if self.on_real else ""))
