"""Three parts from the conveyor belt: run the belt until the IR sensor sees a part, stop, pick, place.

In the simulator: Table tab > Open a layout > Sheet and conveyor, then put parts on the belt (key B, or click the
belt in the Table tab). On the real robot: change the IP address and teach AT_SENSOR on your own belt.
"""
from pyniryo import *

robot = NiryoRobot("127.0.0.1")       # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
robot.calibrate_auto()
robot.update_tool()

AT_SENSOR = PoseObject(0.135, 0.30, 0.066, 0.0, 1.57, 1.57)    # where a part stops; jaws across the belt
conveyor = robot.set_conveyor()

for count in range(3):
    robot.run_conveyor(conveyor, speed=100, direction=ConveyorDirection.FORWARD)
    waited = 0.0
    # The IR sensor is on DI5: HIGH while the belt is empty, LOW while a part is in front of it.
    while robot.digital_read(PinID.DI5) == PinState.HIGH and waited < 30:
        robot.wait(0.05)
        waited += 0.05
    robot.stop_conveyor(conveyor)
    if waited >= 30:
        print("No part arrived in 30 seconds. Stopping.")
        break
    robot.pick(AT_SENSOR)
    robot.place(PoseObject(0.15 + 0.05 * count, -0.25, 0.01, 0.0, 1.57, 0.0))
    print("Placed part", count + 1)

robot.unset_conveyor(conveyor)
robot.move_to_home_pose()
robot.close_connection()
