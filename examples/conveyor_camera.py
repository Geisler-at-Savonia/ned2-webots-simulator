"""Sort parts from the conveyor by colour: the IR sensor stops the belt, the camera finds the part between the markers.

In the simulator: Table tab > Open a layout > Conveyor with markers, then put parts on the belt (key B, or click the
belt in the Table tab). On the real robot: clip the four markers on beside the sensor, teach them as workspace C1,
and change the IP address.
"""
from pyniryo import *

robot = NiryoRobot("127.0.0.1")       # the simulator. Real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
robot.calibrate_auto()
robot.update_tool()

LOOK = PoseObject(0.075, 0.189, 0.315, 0.0, 1.57, 1.19)     # from here the camera sees the four markers on the belt
PLACES = {ObjectColor.RED: 0.12, ObjectColor.GREEN: 0.19, ObjectColor.BLUE: 0.26}     # x of the place for each colour
conveyor = robot.set_conveyor()
count = 0

while count < 3:
    robot.move(LOOK)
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
    found, shape, color = robot.vision_pick("C1")
    if not found:
        print("A part is at the sensor, but the camera did not find it. Stopping.")
        break
    robot.place(PoseObject(PLACES[color], -0.25, 0.015, 0.0, 1.57, 0.0))
    count += 1
    print("Part", count, "is", color.value)

robot.unset_conveyor(conveyor)
robot.move_to_home_pose()
robot.close_connection()
