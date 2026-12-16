from pyniryo import *

robot = NiryoRobot("127.0.0.1")

robot.move(PoseObject(0.25, 0.10, 0.20, 0.0, 1.57, 0.0))
robot.move_to_home_pose()

robot.close_connection()
