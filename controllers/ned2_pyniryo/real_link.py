"""The control panel's link to a real Ned2: take the cell built in the simulator to the robot, and run the program there.

Every task starts real_robot.py as a program of its own and waits for its answer in the background, so the simulation
never stands still. The robot's PyNiryo port serves one program at a time: the link is open only during a task.

NOT TESTED ON A REAL ROBOT, only against a second simulator in its place.
"""
import json
import os
import queue
import subprocess
import sys
import threading

import numpy as np

import kinematics as arm

PATIENCE = {"above": 60, "save_workspace": 40}          # seconds; other tasks get 20
ABOVE = 0.03                                            # metres above a marker when the robot points at it


class RealLink:
    def __init__(self, panel):
        self.panel, self.robot = panel, panel.robot
        self.address, self.info = "", None              # what the robot last told about itself
        self.busy, self.text, self.bad = "", "", False
        self.touch = None                               # teaching by touching: {"name", "poses", "tool"}
        self.child, self.answers = None, queue.Queue()

    def state(self):
        touch = self.touch and {"name": self.touch["name"], "k": len(self.touch["poses"]), "tool": self.touch["tool"]}
        return {"address": self.address, "busy": self.busy, "text": self.text, "bad": self.bad, "info": self.info, "touch": touch}

    # ------------------------------------------------------------------ one task at a time
    def start(self, task, values=None, doing="", then=None):
        if self.busy:
            raise self.robot.Error("The robot is still busy with the last task.")
        if self.panel.on_real and self.panel.program_runs():
            raise self.robot.Error("Your program is running on the robot, and the robot listens to one program at a time. Stop it first.")
        command = [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "real_robot.py"),
                   self.address, task, json.dumps(values or {})]
        env = {key: value for key, value in os.environ.items() if not key.startswith("WEBOTS_")}
        self.child = subprocess.Popen(command, env=dict(env, PYTHONIOENCODING="utf-8"), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      stdin=subprocess.DEVNULL, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        self.busy, self.text, self.bad = task, doing or "Asking the robot…", False
        threading.Thread(target=self.wait, args=(self.child, PATIENCE.get(task, 20), then), daemon=True).start()

    def wait(self, child, seconds, then):
        try:
            out, _ = child.communicate(timeout=seconds)
            answer = json.loads(out.decode("utf-8", "replace").strip().splitlines()[-1])
        except subprocess.TimeoutExpired:
            child.kill()
            answer = {"ok": False, "text": f"No answer within {seconds} seconds. The robot serves one Python program at a time: is another "
                                           "one connected to it? Then end that program and try again."}
        except (ValueError, IndexError):
            answer = {"ok": False, "text": "The link to the robot ended without an answer."}
        self.answers.put((child, answer, then))

    def poll(self):
        """Called in every simulation step: has an answer arrived?"""
        while not self.answers.empty():
            child, answer, then = self.answers.get()
            if child is not self.child:
                continue                                # the link was closed meanwhile
            self.child, self.busy = None, ""
            self.text, self.bad = ("", False) if answer.pop("ok") else (answer["text"], True)
            if not self.bad:
                if "workspaces" in answer:
                    self.info = answer
                elif self.info:
                    self.info.update({key: answer[key] for key in ("freedrive", "tool") if key in answer})
                if then:
                    then(answer)

    # ------------------------------------------------------------------ what the page asks for
    def about(self, m):
        address = str(m.get("address", "")).strip()
        if not address or any(c not in "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ.-:" for c in address):
            raise self.robot.Error("Type the robot's IP address first, for example 10.10.10.10")
        if address != self.address:
            self.info, self.touch = None, None
        self.address = address
        self.start("about", doing=f"Asking the robot at {address}…")

    def close(self, m):
        if self.child:
            self.child.kill()
        self.child, self.busy, self.text, self.info, self.touch, self.bad = None, "", "", None, None, False

    def tool(self, m):
        self.start("scan_tool", doing="The robot looks for its tool…")

    def freedrive(self, m):
        on = bool(m.get("on"))
        self.start("freedrive", {"on": on}, doing="Switching freedrive " + ("on…" if on else "off…"))

    def point(self, m):
        """Point at one marker from above: where the robot has this workspace or, if it has none, where it lies in the simulator."""
        name, k = str(m["name"]), int(m["k"])
        points = self.places(name, m.get("simulator"))
        x, y, z = points[k]
        target = arm.matrix(x, y, z + ABOVE, 0.0, 1.5708, float(np.arctan2(y, x)))
        if arm.inverse(target, self.robot.home, self.robot.tcp) is None:
            raise self.robot.Error(f"The arm can't point at marker {k + 1} of {name}: it is out of reach.")
        self.start("above", {"pose": arm.pose(target)}, doing=f"The robot moves above marker {k + 1} of {name}. Keep your hands away from it.")

    def places(self, name, simulator=False):
        if self.info and name in self.info["workspaces"] and not simulator:
            return self.info["workspaces"][name]
        scene = self.robot.scene
        for target in scene.targets():
            if scene.name(*target) == name:
                return [[float(v) for v in point] for point in scene.markers(*target)]
        raise self.robot.Error(f"There is no workspace {name}, neither on the robot nor in the simulator.")

    # ---- teaching a workspace on the robot: bring the tip to the four markers by hand
    def touch_start(self, m):
        name = self.panel.name(m)
        if len(name) > 30:
            raise self.robot.Error("The robot takes workspace names of up to 30 characters.")
        self.touch = {"name": name, "poses": [], "tool": self.info["tool"]}
        self.start("begin_touch", doing="Closing the gripper and switching freedrive on…")

    def touch_save(self, m):
        def got(answer):
            self.touch["tool"] = answer["tool"]
            self.touch["poses"].append(answer["pose"])
            if len(self.touch["poses"]) < 4:
                return
            name, poses = self.touch["name"], self.touch["poses"]
            why = wrong_rectangle([pose[:3] for pose in poses])
            if why and answer["tool"] != "NONE":
                self.text, self.bad = why, True
                self.touch["poses"] = []
                return
            pin = answer["tool"] == "NONE"              # bare flange: the robot adds the length of its calibration pin itself
            self.start("save_workspace", {"name": name, "poses": poses} if pin else {"name": name, "points": [pose[:3] for pose in poses]},
                       doing=f"Saving the workspace {name} on the robot…", then=saved)

        def saved(answer):
            name, self.touch = self.touch["name"], None
            self.text = f"The robot now knows the workspace {name}."

        if not self.touch:
            raise self.robot.Error("Start with “Teach it on the robot” first.")
        self.start("read", doing="Reading where the arm is…", then=got)

    def touch_back(self, m):
        if self.touch and self.touch["poses"]:
            self.touch["poses"].pop()

    def touch_cancel(self, m):
        self.touch = None
        self.start("freedrive", {"on": False}, doing="Switching freedrive off…")

    def pose(self, m):
        """Copy a position saved in the simulator to the robot."""
        name = str(m["name"])
        self.start("save_pose", {"name": name, "pose": self.robot.saved(self.robot.poses, name, "pose")}, doing=f"Saving the position {name} on the robot…")


    def take_pose(self, m):
        """Copy a position saved on the robot into the simulator."""
        name = str(m["name"])

        def got(answer):
            self.robot.poses[name] = [float(v) for v in answer["pose"]]
            self.text = f"The simulator now knows the position {name}."

        self.start("saved_pose", {"name": name}, doing=f"Reading the position {name}…", then=got)


def wrong_rectangle(points):
    """Four touched markers that can't be the corners of a sheet, said in a sentence, or an empty text."""
    p = np.array(points, float)
    sides = [np.linalg.norm(p[(k + 1) % 4] - p[k]) for k in range(4)]
    if min(sides) < 0.03:
        return "Two of the markers were saved at almost the same place. Touch the four markers again, one after the other."
    if np.cross(p[1] - p[0], p[3] - p[0])[2] > 0:
        return "The markers were touched in the wrong direction. Start at marker 1 and go round clockwise, seen from above."
    if max(abs(sides[0] - sides[2]), abs(sides[1] - sides[3])) > 0.015 or abs(np.linalg.norm(p[2] - p[0]) - np.linalg.norm(p[3] - p[1])) > 0.02:
        return "The four touched points do not form a rectangle. One marker was missed by more than a centimetre. Touch them again."
    return ""
