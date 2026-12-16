"""Conveyor 1 brings parts to its IR sensor, the robot lifts them over to conveyor 2, and that carries them away.

In the simulator: Table tab > Open a layout > Two conveyors, then click belt 1 and put parts on it. On the real
robot: change the IP address and teach both positions on your own belts.
"""
from pyniryo import *

robot = NiryoRobot("127.0.0.1")       # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
robot.calibrate_auto()
robot.update_tool()

AT_SENSOR = PoseObject(0.135, 0.30, 0.066, 0.0, 1.57, 1.57)      # where a part stops on belt 1; jaws across the belt
ON_BELT_2 = PoseObject(0.100, -0.30, 0.068, 0.0, 1.57, -1.57)

belt_1 = robot.set_conveyor()         # each call activates the next conveyor: first ID_1, then ID_2
belt_2 = robot.set_conveyor()

for count in range(3):
    robot.run_conveyor(belt_1, speed=100, direction=ConveyorDirection.FORWARD)
    waited = 0.0
    # The IR sensor of belt 1 is on DI5: HIGH while the belt is empty, LOW while a part is in front of it.
    while robot.digital_read(PinID.DI5) == PinState.HIGH and waited < 30:
        robot.wait(0.05)
        waited += 0.05
    robot.stop_conveyor(belt_1)
    if waited >= 30:
        print("No part arrived in 30 seconds. Stopping.")
        break
    robot.pick(AT_SENSOR)
    robot.place(ON_BELT_2)
    robot.run_conveyor(belt_2, speed=100, direction=ConveyorDirection.FORWARD)
    robot.wait(2.5)                   # 10 cm further, so there is room for the next part
    robot.stop_conveyor(belt_2)
    print("Part", count + 1, "is on belt 2")

robot.unset_conveyor(belt_1)          # both, or the next program gets only conveyor 2
robot.unset_conveyor(belt_2)
robot.move_to_home_pose()
robot.close_connection()
