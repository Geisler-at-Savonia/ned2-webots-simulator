"""Sort with the camera: red parts to the right of the robot, all others to the left.

Start Webots with worlds/ned2.wbt first and put some parts on the sheet (keys 1 to 6).
On the real Ned2 only the IP address changes.
"""
from pyniryo import NiryoRobot, ObjectColor, PoseObject

ROBOT_IP = "127.0.0.1"          # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
WORKSPACE = "W1"

LOOK = PoseObject(0.16, 0.0, 0.35, 0.0, 1.57, 0.0)       # the camera sees all four markers from here
RED_PLACE = PoseObject(0.0, -0.30, 0.02, 0.0, 1.57, -1.57)
OTHER_PLACE = PoseObject(0.0, 0.30, 0.02, 0.0, 1.57, 1.57)

robot = NiryoRobot(ROBOT_IP)
robot.calibrate_auto()
robot.update_tool()

while True:
    robot.move(LOOK)
    found, shape, color = robot.vision_pick(WORKSPACE)
    if not found:
        print("No part left on the sheet.")
        break
    print("Picked a", color.name, shape.name)
    if color == ObjectColor.RED:
        robot.place(RED_PLACE)
    else:
        robot.place(OTHER_PLACE)

robot.move_to_home_pose()
robot.close_connection()
