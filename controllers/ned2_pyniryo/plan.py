"""Works out where a program would move the arm, and how long that takes, without moving it: the planned path in the page.

The program runs here unchanged, but its robot is only calculated. Time passes only on paper, the camera "sees" what lies
on the table, and nothing may be changed on the computer. It is a plan, not the simulation: parts are never in the way,
and the camera is always exact.

    python plan.py          reads one line from its input (see Planner.ask in planner.py) and answers with one line

planner.py keeps one of these waiting, because starting Python and PyNiryo takes longest.
"""
import ast
import json
import os
import socket
import struct
import sys
import threading
import time
import traceback
import types
from math import cos, degrees, radians, sin

import numpy as np

import kinematics as arm
from commands import HAND, Commands, RobotError
from conveyor import PART_HALF, SPEED_AT_100, Conveyor
from niryo_vision.enums import Object, ObjectColor, ObjectShape
from scene import BAND, BELT_TOP, CLIPS, LYING, SENSOR_AT, Scene, flat_turn
from tool import D, GAP, TOOLS

LONGEST = 240                               # seconds of the program that are planned
MOST = 400                                  # moves
PATIENCE = 4                                # seconds this may calculate
DOWN_AND_UP = ("PICK", "PLACE", "PICK_FROM_POSE", "PLACE_FROM_POSE", "VISION_PICK", "PICK_AND_PLACE")     # their target is the lowest place
GOES_TO = {"move", "pick", "place", "pick_and_place", "pick_from_pose", "place_from_pose", "move_pose", "move_joints", "move_linear_pose"}


class Stop(BaseException):
    """The plan ends here. Not an Exception, so that the program's own `except Exception` does not catch it."""


class Table(Scene):
    """The same table as plain numbers: each object's place is x, y, z and turn."""

    def __init__(self, plan, layout, heights):
        self.robot = plan
        self.base, self.spot = np.eye(3), np.zeros(3)
        self.nodes = {kind: {row["n"]: [row["x"], row["y"], 0.0, row["turn"]] for row in layout[kind + "s"]} for kind in ("sheet", "belt", "part")}
        for n, z in heights.items():
            self.nodes["part"][int(n)][2] = z
        self.looks = {row["n"]: (row["colour"], row["shape"]) for row in layout["parts"]}
        self.clips = {row["n"]: CLIPS if row["markers"] is True else row["markers"] for row in layout["belts"] if row["markers"]}
        self.sensors = {row["n"]: row.get("sensor", SENSOR_AT) for row in layout["belts"]}
        self.heights = {row["n"]: row.get("height", 0.0) for row in layout["sheets"]}
        self.names = {(kind, row["n"]): row["name"] for kind in ("sheet", "belt") for row in layout[kind + "s"] if "name" in row}

    def place(self, kind, n):
        return tuple(self.nodes[kind][n])


class Belt(Conveyor):
    def __init__(self, plan, n, state):
        self.robot, self.n, self.pin, self.to_sensor = plan, n, state["pin"], False
        self.connected, self.running, self.speed, self.direction = (state[key] for key in ("connected", "running", "speed", "direction"))

    def along(self):
        """Where the parts on this belt are: (number, place along it)."""
        scene = self.robot.scene
        x, y, _, turn = scene.place("belt", self.n)
        c, s = cos(radians(turn)), sin(radians(turn))
        for n, (px, py, pz, _) in scene.nodes["part"].items():
            a, b = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
            if n != self.robot.held_part() and BAND[0] - PART_HALF <= a <= BAND[1] + PART_HALF and BAND[2] <= b <= BAND[3] and abs(pz - BELT_TOP - LYING) < 0.004:
                yield n, a

    def look(self):
        self.robot.inputs[self.pin] = not any(abs(a - self.robot.scene.sensors[self.n]) < PART_HALF for _, a in self.along())

    def carry(self, seconds):
        scene = self.robot.scene
        turn = radians(scene.place("belt", self.n)[3])
        way = SPEED_AT_100 * self.speed / 100 * self.direction * seconds
        for n, a in list(self.along()):
            part = scene.nodes["part"][n]
            part[0], part[1] = part[0] + way * cos(turn), part[1] + way * sin(turn)
            if not BAND[0] - PART_HALF <= a + way <= BAND[1] + PART_HALF:
                part[2] = LYING                             # it has fallen off the end
        self.look()


class Plan(Commands):
    def __init__(self, job):
        self.switch_on()
        self.path, self.now, self.asked, self.doing = job["path"], 0.0, 0, None
        self.steps, self.labels, self.sounds, self.moves = [], {}, {}, 0
        self.first, self.ended = None, 0.0                  # when the first command began and the last one ended
        self.scene = Table(self, job["layout"], job["heights"])
        self.belts = {int(n): Belt(self, int(n), state) for n, state in job["belts"].items()}
        self.tool, self.magnet_pin = TOOLS[job["tool"]], job["magnet_pin"]
        self.tcp_values, self.tcp_on = job["tcp"], job["tcp_on"]
        self.set_tool_point()
        self.speed, self.home, self.goal = job["speed"], job["home"], np.array(job["joints"], float)
        self.workspaces, self.poses, self.trajectories = job["workspaces"], job["poses"], job["trajectories"]
        self.frames = {name: {**frame, "matrix": np.array(frame["matrix"])} for name, frame in job["frames"].items()}
        self.taught = {name: tuple(target) for name, target in job["taught"].items()}
        self.inputs, self.outputs = job["inputs"], job["outputs"]
        self.eye, self.lens = np.array(job["eye"]), job["lens"]
        self.jaws, self.collision = job["jaws"], job["collision"]
        self.held = None                                    # (part, its place seen from the hand)
        if job["holding"]:
            self.holding = True
            self.take()
        for belt in self.belts.values():
            belt.look()

    # ------------------------------------------------------------------ time
    def wait(self, seconds):
        """Time passes: belts run on. A loop that only waits for something must come to an end here."""
        moving = [belt for belt in self.belts.values() if belt.running]
        while seconds > 0 and moving:
            piece = min(seconds, 0.02)
            for belt in moving:
                belt.carry(piece)
            self.now, seconds = self.now + piece, seconds - piece
        self.now += max(0.0, seconds)
        if self.now > LONGEST:
            raise Stop("pin" if self.doing in ("DIGITAL_READ", "CUSTOM_BUTTON_STATE", "GET_DIGITAL_IO_STATE", "ANALOG_READ") and not self.steps_lately() else "long")

    def steps_lately(self):
        return self.steps and self.steps[-1]["t"] > self.now - 60

    # ------------------------------------------------------------------ what the commands ask of the robot
    def tell(self, text):
        pass

    say = tell

    def joints(self):
        return self.goal

    def finger_positions(self):
        return np.array([self.jaws, self.jaws])

    def check_free(self, how=""):
        if self.collision:
            raise RobotError(f"The arm has hit something. {how}")

    def hand(self):
        return arm.forward(self.goal, HAND)

    def follow(self, points):
        duration, at = arm.timed_path(points, self.speed)
        step = self.step
        for n in range(1 + max(2, int(duration / 0.04))):
            spot = arm.forward(at(n * 0.04), self.tcp)[:3, 3] if n * 0.04 < duration else arm.forward(points[-1], self.tcp)[:3, 3]
            if not step["points"] or np.linalg.norm(spot - step["points"][-1]) > 0.006 or n * 0.04 >= duration:
                step["points"].append(spot)
            if spot[2] < -0.010 and spot[2] < step["points"][0][2]:
                raise Stop("table")
        self.goal = np.array(points[-1], float)
        step["ends"].append(arm.pose(arm.forward(self.goal, self.tcp)))
        step["moves"] += duration
        self.moves += 1
        if self.held:
            self.put_held()
        self.wait(duration + 0.016)
        if self.moves > MOST:
            raise Stop("long")

    def held_part(self):
        return self.held[0] if self.held else None

    def put_held(self):
        place = self.hand() @ self.held[1]
        self.scene.nodes["part"][self.held[0]][:] = [*map(float, place[:3, 3]), flat_turn(place)]

    def take(self):
        """The tool closes, sucks or pulls: is there a part? Returns half of the opening that the part leaves."""
        tool, back, best = self.tool, np.linalg.inv(self.hand()), None
        for n in self.scene.nodes["part"]:
            x, y, z, turn = self.scene.place("part", n)
            seen = back @ arm.matrix(x, y, z, 0, 0, radians(turn))
            a, b, c = seen[:3, 3] - (0, 0, D + tool.tcp)
            near = (abs(a) < 0.018 and abs(b) < tool.opening / 2 - 0.008 and -0.030 < c < LYING - 0.002) if tool.kind == "jaws" else \
                (np.hypot(a, b) < tool.beside and -tool.squash[0] < c - LYING < tool.squash[1])
            if near and (best is None or np.hypot(a, b) < best[0]):
                best = np.hypot(a, b), n, seen
        if best is None:
            return GAP + tool.closed
        _, n, seen = best
        if tool.kind == "jaws":
            seen[1, 3] = 0.0                                # the jaws push it to their middle
        self.held = n, seen
        return PART_HALF

    def move_fingers(self, position):
        if position < self.jaws:
            position = max(position, self.take() - GAP)
        elif self.held and position > self.jaws + 0.001:
            self.let_go()
        took = abs(position - self.jaws) / self.tool.speed + 0.26
        self.jaws = position
        self.step["tool"] += took
        self.wait(took)

    def hold(self, on):
        self.holding = on
        if self.tool.kind == "jaws":
            return self.move_fingers(self.tool.closed if on else self.tool.widest())
        if on and not self.held:
            self.take()
        elif not on and self.held:
            self.let_go()
        self.step["tool"] += 0.6
        self.wait(0.6)

    def let_go(self):
        self.put_held()
        part, self.held = self.scene.nodes["part"][self.held[0]], None
        part[2] = self.scene.surface(part[0], part[1]) + LYING
        for belt in self.belts.values():
            belt.look()

    def camera_place(self, joints=None):
        return arm.forward([*(self.goal if joints is None else joints)[:5], 0.0], np.eye(4)) @ self.eye

    def look_for(self, name, shape, color):
        """What the camera would find: the parts between the four markers that are in its picture."""
        self.workspace(name)
        self.step["camera"] += 0.134
        self.wait(0.134)
        seen = [target for target, count in self.markers_in_view().items() if count == 4]
        if not seen:
            return None
        p = self.scene.markers(*seen[0])
        right, down = p[1] - p[0], p[3] - p[0]
        eye, found = self.camera_place()[:3, 3], []
        for n, (x, y, z, turn) in self.scene.nodes["part"].items():
            at = np.array([x - p[0][0], y - p[0][1], 0.0])
            a, b = at @ right / (right @ right), at @ down / (down @ down)
            colour, form = self.scene.looks[n]
            if n == self.held_part() or not (0 < a < 1 and 0 < b < 1) or not -0.02 < z - p[0][2] < 0.02:
                continue
            if shape not in ("ANY", form.upper()) or color not in ("ANY", colour.upper()):
                continue
            angle = degrees(np.arctan2(down[1], down[0])) - turn        # seen from the workspace, as Niryo's image processing counts it
            angle = 0.0 if form == "circle" else (angle + 45) % 90 - 45
            found.append((form == "circle", np.linalg.norm(eye - (x, y, z)), Object(ObjectShape[form.upper()], ObjectColor[colour.upper()], a, b, radians(angle))))
        return min(found, key=lambda f: f[:2])[2] if found else None

    def light(self, color):
        pass

    def cmd_custom_button_state(self):
        return [self.now % 2.0 > 1.6]                       # somebody presses it every two seconds

    def cmd_get_image_compressed(self):
        raise Stop("picture")

    def cmd_get_camera_intrinsics(self):
        raise Stop("picture")

    def cmd_get_sounds(self):
        return [list(self.sounds)]

    def cmd_get_sound_duration(self, name):
        return [self.sounds.get(name, 1.0)]

    def cmd_play_sound(self, name, wait_end="TRUE", start=0, end=0):
        if wait_end == "TRUE":
            self.wait(max(0.0, (float(end) or self.sounds.get(name, 1.0)) - float(start)))
        return [1, "Success"]

    def cmd_say(self, text, language=0):
        self.wait(0.5 + 0.07 * len(str(text)))
        return [1, "Success"]

    def cmd_stop_sound(self):
        return [1, "Success"]

    def cmd_set_volume(self, percent):
        return [1, "Success"]

    # ------------------------------------------------------------------ one command of the program
    def running(self):
        """The lines of the student's program that are running: inside a function also the line that calls it."""
        frame, lines = sys._getframe(), []
        while frame:
            if frame.f_code.co_filename == self.path:
                lines.append(frame.f_lineno)
            frame = frame.f_back
        return lines or [0]

    def command(self, request):
        name = str(request.get("command", "")).upper()
        self.asked, self.doing = self.asked + 1, name
        if name != "HANDSHAKE" and self.first is None:
            self.first = self.now
        self.step = {"lines": self.running(), "t": self.now, "command": name, "points": [], "ends": [], "moves": 0.0, "tool": 0.0, "camera": 0.0}
        try:
            return self.answer(request)
        finally:
            if self.step["points"]:
                self.steps.append(self.step)
            self.wait(0.008)                                # as long as the simulator needs for an answer
            self.ended = self.now

    def result(self, **more):
        steps = []
        for step in self.steps:
            if not step["ends"]:
                step["ends"].append([*step["points"][-1], 0, 0, 0])
            low = min(step["ends"], key=lambda end: end[2]) if step["command"] in DOWN_AND_UP else step["ends"][-1]
            steps.append({"lines": step["lines"], "t": round(step["t"] - (self.first or 0.0), 1), "label": self.labels.get(step["lines"][0], ""),
                          "points": [[int(round(v * 1000)) for v in point] for point in step["points"]], "at": [round(float(v), 4) for v in low]})
        return {"steps": steps, "time": round(self.ended - (self.first or 0.0), 1), **more}


def labels_of(tree):
    """What the program calls the places it goes to: {line: name}."""
    found = {}
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
            continue
        what, name, first = node.func.attr, "", node.args[0] if node.args else None
        if what == "move_to_home_pose":
            name = "home"
        elif what in GOES_TO and first is not None:
            while isinstance(first, ast.Subscript):
                first = first.value
            if isinstance(first, ast.Name):
                name = first.id
            elif isinstance(first, ast.Attribute):
                name = first.attr
            elif isinstance(first, ast.Call) and isinstance(first.func, ast.Attribute) and first.func.attr == "get_pose_saved" and first.args \
                    and isinstance(first.args[0], ast.Constant):
                name = str(first.args[0].value)
        if name:
            for line in range(node.lineno, node.end_lineno + 1):
                found.setdefault(line, name)
    return found


class Wire:
    """Takes the place of PyNiryo's socket: what it sends is answered at once, by the plan."""
    plan = None

    def __init__(self, *_, **__):
        self.answers = b""

    def settimeout(self, *_):
        pass

    setsockopt = connect = shutdown = settimeout

    def close(self):
        pass

    def send(self, data):
        size = struct.unpack("@H", data[:2])[0]
        reply, payload = self.plan.command(json.loads(data[2:2 + size]))
        text = json.dumps(reply).encode()
        self.answers += struct.pack("@H", len(text)) + text + payload
        return len(data)

    sendall = send

    def recv(self, size):
        data, self.answers = self.answers[:size], self.answers[size:]
        return data


class Nowhere:
    """Swallows what the program prints."""
    encoding = "utf-8"

    def write(self, text):
        return len(text)

    def flush(self):
        pass

    def isatty(self):
        return False


def guard(event, values):
    """The plan runs while somebody is still typing. So the program must not write files, start programs or use the network here."""
    if event == "open":
        _, mode, flags = (*values, None, None)[:3]
        if isinstance(mode, str) and set(mode) & set("wax+") or not isinstance(mode, str) and isinstance(flags, int) and flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT):
            raise Stop("outside")
    elif event in ("subprocess.Popen", "socket.connect", "socket.bind", "webbrowser.open") or event.split(".")[0] == "shutil" \
            or event.startswith(("os.system", "os.exec", "os.spawn", "os.posix_spawn", "os.startfile", "os.fork", "os.remove", "os.rename", "os.mkdir", "os.rmdir", "os.kill",
                                 "os.truncate", "os.link", "os.symlink", "os.chmod")):
        raise Stop("outside")


def replace_the_world(plan):
    """PyNiryo talks to the plan, and the clock is the plan's."""
    import pyniryo.api.tcp_client as client
    began = time.time()
    Wire.plan = plan
    client.socket = types.SimpleNamespace(**{**vars(socket), "socket": Wire})

    def sleep(seconds):
        plan.wait(max(0.0, float(seconds)))

    def clock():
        plan.now += 0.0001                                  # a loop that only watches the clock gets on, too
        return plan.now

    time.sleep = sleep
    time.time = lambda: began + clock()
    time.monotonic = time.perf_counter = clock
    import builtins

    def asks(*_):
        raise Stop("input")

    builtins.input = asks
    cv2 = sys.modules.get("cv2")
    for name in ("imshow", "namedWindow", "destroyAllWindows", "destroyWindow"):
        if hasattr(cv2, name):
            setattr(cv2, name, lambda *_, **__: None)
    for name in ("waitKey", "waitKeyEx"):
        if hasattr(cv2, name):
            setattr(cv2, name, lambda *_, **__: -1)


def main():
    out = os.fdopen(os.dup(1), "w", encoding="utf-8")
    try:
        import pyniryo                                      # noqa: F401  (takes longest, so before there is something to do)
        import cv2                                          # noqa: F401
    except ImportError:
        pass
    text = sys.stdin.readline()
    if not text.strip():
        return
    job, lock = json.loads(text), threading.Lock()

    def finish(answer):
        lock.acquire()                                      # never released: the first answer is the only one
        out.write(json.dumps(answer) + "\n")
        out.flush()
        os._exit(0)

    path, source = job["path"], job["code"]
    try:
        tree = ast.parse(source)
        code = compile(source, path, "exec")
    except (SyntaxError, ValueError, RecursionError, MemoryError):
        finish({"steps": [], "time": 0, "unclear": True})   # somebody is in the middle of a line
    plan = Plan(job)
    plan.labels, plan.sounds = labels_of(tree), job["sounds"]
    sys.path[0] = os.path.dirname(path)                     # the program's own folder, not this one
    for name in ("commands", "conveyor", "kinematics", "niryo_vision", "niryo_vision.enums", "scene", "tool"):
        sys.modules.pop(name, None)                         # a program may have a file with one of these names
    sys.argv, sys.dont_write_bytecode = [path], True
    sys.stdout = sys.stderr = Nowhere()
    sys.stdin = open(os.devnull)
    late = threading.Timer(PATIENCE, lambda: finish(plan.result(stopped="slow", line=0)))
    late.daemon = True
    late.start()
    try:
        replace_the_world(plan)
    except ImportError:
        finish({"steps": [], "time": 0, "unclear": True})
    sys.addaudithook(guard)
    more = {}
    try:
        exec(code, {"__name__": "__main__", "__file__": path, "__builtins__": __builtins__})
    except SystemExit:
        pass
    except BaseException as error:
        text = str(error)
        more = {"stopped": text} if isinstance(error, Stop) else \
            {"stopped": "error", "text": text.split(" KO : ", 1)[-1] if "Niryo" in type(error).__name__ else f"{type(error).__name__}: {text}"}
        lines = [line for frame, line in traceback.walk_tb(error.__traceback__) if frame.f_code.co_filename == path]
        more["line"] = lines[-1] if lines else 0
    finish(plan.result(**more))


if __name__ == "__main__":
    main()
