"""Checks a running simulator: connect, move, pick a part with the camera. Prints OK or what failed.

Start the simulator first, then:  python tools/selftest.py
For a simulator on another port:  python tools/selftest.py 40002
"""
import json
import socket
import struct
import sys

import pyniryo.api.tcp_client as tcp_client
from pyniryo import NiryoRobot, ObjectColor, ObjectShape, PoseObject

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


def main():
    robot = NiryoRobot("127.0.0.1")
    robot.calibrate_auto()
    robot.update_tool()
    sim("SIM_CLEAR_SHEET")
    sim("SIM_PUT_PART", 1, 0.4, 0.6, 0.3)
    robot.move(PoseObject(0.18, -0.05, 0.32, 0.0, 1.57, 0.0))
    picture = robot.get_img_compressed()
    print(f"1 connected, moved, camera picture of {len(picture)} bytes")
    found, shape, color = robot.vision_pick("W1")
    if not (found and shape == ObjectShape.SQUARE and color == ObjectColor.RED):
        sys.exit(f"FAILED: the camera should find the red square, it answered {found}, {shape}, {color}")
    print("2 the camera found the red square")
    robot.place(PoseObject(0.0, -0.30, 0.01, 0.0, 1.57, -1.57))
    x, y = sim("SIM_PARTS")[0]["1"][:2]
    robot.move_to_home_pose()
    robot.close_connection()
    if abs(x) > 0.02 or abs(y + 0.30) > 0.02:
        sys.exit(f"FAILED: the part should lie at x 0.00, y -0.30; it lies at x {x:.3f}, y {y:.3f}")
    print("3 picked and placed it\nOK: the simulator works on this computer")


if __name__ == "__main__":
    main()
