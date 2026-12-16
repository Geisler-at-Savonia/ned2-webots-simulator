"""The camera finds three parts on sheet W1, and the robot puts them in a row on sheet W2.

In the simulator: Table tab > Open a layout > Two sheets. On the real robot: change the IP address, teach both
workspaces and find your own two camera positions. The camera must see all four markers of one sheet and
none of the other, or it mixes them up.
"""
from pyniryo import *

robot = NiryoRobot("127.0.0.1")       # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
robot.calibrate_auto()
robot.update_tool()

LOOK_AT_W1 = PoseObject(0.16, 0.0, 0.35, 0.0, 1.57, 0.0)

for count in range(3):
    robot.move(LOOK_AT_W1)
    found, shape, color = robot.vision_pick("W1")
    if not found:
        print("No more parts on W1.")
        break
    # A place on a sheet: 0 to 1 along it and 0 to 1 across it, 5 mm above the paper
    target = robot.get_target_pose_from_rel("W2", height_offset=0.005, x_rel=0.2 + 0.3 * count, y_rel=0.5, yaw_rel=0.0)
    robot.place(target)
    print("Moved the", color.value.lower(), shape.value.lower(), "to W2")

robot.move_to_home_pose()
robot.close_connection()
