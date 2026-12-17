"""Checks a running simulator: connect, move, plan a path, pick a part with the camera. Prints OK or what failed.

Start the simulator first, then:  python tools/selftest.py
For a simulator on another port:  python tools/selftest.py 40002
"""
import json
import socket
import struct
import sys
import tempfile
import time
from pathlib import Path

import pyniryo.api.tcp_client as tcp_client
from pyniryo import NiryoRobot, ObjectColor, ObjectShape, PoseObject

sys.dont_write_bytecode = True                              # files it left here would stay behind when the simulator is uninstalled
sys.path.append(str(Path(__file__).resolve().parents[1] / "controllers" / "ned2_pyniryo"))
from planner import Planner                                 # noqa: E402

PROGRAM = """from pyniryo import *
robot = NiryoRobot("127.0.0.1")
robot.move(PoseObject(0.18, -0.05, 0.32, 0.0, 1.57, 0.0))
robot.vision_pick("W1")
robot.place(PoseObject(0.0, -0.30, 0.01, 0.0, 1.57, -1.57))
"""
if len(sys.argv) > 1:
    tcp_client.TCP_PORT = int(sys.argv[1])


def sim(command, *values):
    """A command that only the simulator knows (PyNiryo has no function for it)."""
    with socket.create_connection(("127.0.0.1", tcp_client.TCP_PORT)) as s:
        text = json.dumps({"command": command, "param_list": list(values)}).encode()
        s.sendall(struct.pack("@H", len(text)) + text)
        size = struct.unpack("@H", s.recv(2))[0]
        data = b""
        while len(data) < size:
            data += s.recv(size - len(data))
        return json.loads(data)["list_ret_param"]


def plan(code):
    """The planned path of a program, as the control panel asks for it."""
    answers = []
    planner = Planner(lambda kind, **values: answers.append(values))
    planner.ask({**sim("SIM_SNAPSHOT")[0], "code": code, "path": str(Path(tempfile.gettempdir()) / "program.py")}, None)
    began = time.time()
    while not answers and time.time() - began < 60:
        planner.poll()
        time.sleep(0.05)
    if planner.spare:
        planner.spare.kill()
    return answers[0] if answers else {"steps": []}


def main():
    if sim("SIM_SNAPSHOT")[0]["tool"] != "GRIPPER_1":
        sys.exit("Put the standard gripper on the arm first: control panel, Robot, Tool.")
    robot = NiryoRobot("127.0.0.1")
    robot.calibrate_auto()
    robot.update_tool()
    sim("SIM_CLEAR_SHEET")
    sim("SIM_PUT_PART", 1, 0.4, 0.6, 0.3)
    robot.move(PoseObject(0.18, -0.05, 0.32, 0.0, 1.57, 0.0))
    picture = robot.get_img_compressed()
    print(f"1 connected, moved, camera picture of {len(picture)} bytes")
    x, y = sim("SIM_PARTS")[0]["1"][:2]
    steps = plan(PROGRAM)["steps"]
    if len(steps) != 3 or max(abs(steps[1]["at"][0] - x), abs(steps[1]["at"][1] - y)) > 0.003:
        sys.exit(f"FAILED: the planned path should go to the part at x {x:.3f}, y {y:.3f}. Its targets: {[step['at'] for step in steps]}")
    print("2 planned the path to the part")
    found, shape, color = robot.vision_pick("W1")
    part = next(row for row in sim("SIM_LAYOUT")[0]["parts"] if row["n"] == 1)
    if not (found and shape == ObjectShape[part["shape"].upper()] and color == ObjectColor[part["colour"].upper()]):
        sys.exit(f"FAILED: the camera should find the {part['colour']} {part['shape']}, it answered {found}, {shape}, {color}")
    print(f"3 the camera found the {part['colour']} {part['shape']}")
    robot.place(PoseObject(0.0, -0.30, 0.01, 0.0, 1.57, -1.57))
    x, y = sim("SIM_PARTS")[0]["1"][:2]
    robot.move_to_home_pose()
    robot.close_connection()
    if abs(x) > 0.02 or abs(y + 0.30) > 0.02:
        sys.exit(f"FAILED: the part should lie at x 0.00, y -0.30; it lies at x {x:.3f}, y {y:.3f}")
    print("4 picked and placed it\nOK: the simulator works on this computer")


if __name__ == "__main__":
    main()
