"""The conveyor belt and its infrared sensor, for worlds that contain a node called CONVEYOR.

The belt is not a physical band: in every step, parts that lie on it get the belt's speed. The sensor is a
light barrier across the belt. It is wired like ours in the lab: input DI5 is True while the belt is empty
and False while a part is in front of the sensor.
"""
import numpy as np

LENGTH, WIDTH, TOP = 0.70, 0.14, 0.060      # belt surface in metres: length, usable width, height above the table
SENSOR_AT = 0.12                            # sensor position along the belt, from its middle, in travel direction
START_AT = -0.29                            # where new parts are put down
SPEED_AT_100 = 0.04                         # m/s at speed 100 (assumed, the real belt was not measured)
SENSOR_PIN = "DI5"
PART_HALF, PART_LYING = 0.015, 0.006


class Conveyor:
    def __init__(self, robot):
        self.robot = robot
        self.node = robot.getFromDef("CONVEYOR")
        self.exists = self.node is not None
        self.connected = False              # set_conveyor() was called
        self.running, self.speed, self.direction = False, 50, 1
        self.travelled = 0.0
        if self.exists:
            self.texture = robot.getFromDef("BELT_TEXTURE")
            self.turn = np.array(self.node.getOrientation()).reshape(3, 3)
            self.at = np.array(self.node.getPosition())
            robot.inputs[SENSOR_PIN] = True

    def local(self, point):
        return self.turn.T @ (np.asarray(point) - self.at)

    def world(self, point):
        return self.turn @ np.asarray(point) + self.at

    def parts_on_belt(self):
        """Part number and place along the belt (x, y) for every part that lies on it."""
        found = []
        for n in self.robot.parts_at_start:
            x, y, z = self.local(self.robot.getFromDef(f"PART_{n}").getPosition())
            if abs(x) < LENGTH / 2 + PART_HALF and abs(y) < WIDTH / 2 + PART_HALF and abs(z - TOP - PART_LYING) < 0.004:
                found.append((n, x, y))
        return found

    def step(self):
        if not self.exists:
            return
        on_belt = self.parts_on_belt()
        self.robot.inputs[SENSOR_PIN] = not any(abs(x - SENSOR_AT) < PART_HALF for _, x, _ in on_belt)
        speed = SPEED_AT_100 * self.speed / 100 * self.direction if self.running else 0.0
        self.travelled += speed * self.robot.dt / 1000
        if self.texture and self.running:
            self.texture.getField("translation").setSFVec2f([float(-self.travelled / 0.10 % 1), 0.0])
        # The belt's surface has no friction in the model, so a part moves exactly as fast as it is told here,
        # and stands still on a stopped belt. Near the gripper the part is left to the jaws.
        tool = self.robot.tool_place()
        push = self.turn @ [speed, 0, 0]
        for n, x, y in on_belt:
            node = self.robot.getFromDef(f"PART_{n}")
            if np.linalg.norm(np.array(node.getPosition()) - tool) < 0.05:
                continue
            node.setVelocity([float(push[0]), float(push[1]), 0, 0, 0, 0])

    def control(self, on, speed, direction):
        if not self.exists:
            raise self.robot.Error("This world has no conveyor belt. Open worlds/ned2_conveyor.wbt.")
        if not self.connected:
            raise self.robot.Error("The conveyor is not activated. Call robot.set_conveyor() first and use the ID it returns.")
        speed = int(speed)
        if not 0 <= speed <= 100:
            raise self.robot.Error(f"The conveyor speed is a percentage from 0 to 100, {speed} provided.")
        self.running, self.speed, self.direction = bool(on) and speed > 0, speed, direction

    def put_part(self, n):
        """Put this part on the start of the belt, a little off the middle, as a hand would."""
        if not self.exists:
            raise self.robot.Error("This world has no conveyor belt. Open worlds/ned2_conveyor.wbt.")
        if any(x < START_AT + 0.05 for _, x, _ in self.parts_on_belt()):
            raise self.robot.Error("There is still a part at the start of the belt. Run the belt or take the part away.")
        random = self.robot.random
        at = self.world([START_AT, random.uniform(-0.005, 0.005), TOP + PART_LYING])
        node = self.robot.getFromDef(f"PART_{n}")
        base = np.arctan2(self.turn[1, 0], self.turn[0, 0])
        node.getField("translation").setSFVec3f([float(v) for v in at])
        node.getField("rotation").setSFRotation([0, 0, 1, float(base + random.uniform(-0.5, 0.5))])
        node.resetPhysics()
        self.robot.last_part = n

    def footprint(self):
        """Middle and half-diagonal of the whole conveyor on the table, seen from the robot's base."""
        if not self.exists:
            return None
        base = np.array(self.robot.getSelf().getOrientation()).reshape(3, 3)
        return (base.T @ (self.at - self.robot.getSelf().getPosition()))[:2], LENGTH / 2

    def state(self):
        return {"running": self.running, "speed": self.speed, "direction": self.direction,
                "connected": self.connected, "part_at_sensor": not self.robot.inputs[SENSOR_PIN]}
