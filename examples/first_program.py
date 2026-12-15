"""First program: pick the green disc from its start place and put it beside the robot.

Start Webots with worlds/ned2.wbt first. On the real Ned2 only the IP address changes
(and the disc has to lie where the program expects it).
"""
from pyniryo import NiryoRobot, PoseObject

ROBOT_IP = "127.0.0.1"          # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)

# Positions in metres, angles in radians. Pitch 1.57 = gripper straight down.
DISC = PoseObject(0.315, 0.05, 0.0, 0.0, 1.57, 0.0)
BESIDE_ROBOT = PoseObject(0.0, -0.22, 0.005, 0.0, 1.57, -1.57)

robot = NiryoRobot(ROBOT_IP)
robot.calibrate_auto()
robot.update_tool()

robot.pick(DISC)                # open, go above the disc, down, close, up
robot.place(BESIDE_ROBOT)       # go above the place, down, open, up
robot.move_to_home_pose()

robot.close_connection()
