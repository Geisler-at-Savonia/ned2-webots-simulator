"""Sort with the camera: red parts on one heap, all others on a second one, both to the right of the robot.

Start the simulator first, with or without the conveyor, and put some parts on the sheet (keys 1 to 6).
On the real Ned2 only the IP address changes.
"""
from pyniryo import NiryoRobot, ObjectColor, PoseObject

ROBOT_IP = "127.0.0.1"          # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
WORKSPACE = "W1"

LOOK = PoseObject(0.18, -0.05, 0.32, 0.0, 1.57, 0.0)     # the camera sees the four markers of the sheet, and not those of a conveyor
RED_PLACE = PoseObject(0.0, -0.30, 0.02, 0.0, 1.57, -1.57)
OTHER_PLACE = PoseObject(0.0, -0.19, 0.02, 0.0, 1.57, -1.57)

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
