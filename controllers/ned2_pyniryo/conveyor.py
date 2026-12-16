"""The conveyor belts and their infrared sensors. Up to two, as PyNiryo knows them: ID_1 and ID_2.

A belt is not a physical band: in every step, parts that lie on it get the belt's speed. The sensor is a
light barrier across the belt, wired as on Niryo's own conveyor: its input is True while the belt is empty
and False while a part is in front of the sensor. Belt 1 uses DI5, where the connector for Niryo's IR sensor is;
belt 2 uses DI4, which is this simulator's choice.
"""
import numpy as np

from scene import BELT_TOP, LYING

LENGTH, WIDTH = 0.70, 0.14                  # belt surface in metres: length, usable width
START_AT = 0.29                             # where new parts are put down: at the end that is further from the sensor
SPEED_AT_100 = 0.04                         # m/s at speed 100 (assumed, the real belt was not measured)
PINS = {1: "DI5", 2: "DI4"}
PART_HALF = 0.015


class Conveyor:
    def __init__(self, robot, n):
        self.robot, self.n, self.pin = robot, n, PINS[n]
        self.node = robot.scene.nodes["belt"][n]
        self.texture = robot.getFromDef("BELT_TEXTURE" + (f"_{n}" if n > 1 else ""))
        self.connected = False              # set_conveyor() was called
        self.running, self.speed, self.direction = False, 50, 1
        self.to_sensor = False              # started by hand in the panel: stop when the sensor sees a part
        self.travelled = 0.0
        self.moved()

    def moved(self):
        self.turn = np.array(self.node.getOrientation()).reshape(3, 3)
        self.at = np.array(self.node.getPosition())

    def parts_on_belt(self, spots):
        """Part number and place along the belt (x, y) for every part that lies on it. `spots`: parts' places in the world."""
        found = []
        for n, spot in spots.items():
            x, y, z = self.turn.T @ (spot - self.at)
            if abs(x) < LENGTH / 2 + PART_HALF and abs(y) < WIDTH / 2 + PART_HALF and abs(z - BELT_TOP - LYING) < 0.004:
                found.append((n, x, y))
        return found

    def step(self, spots, tool):
        on_belt = self.parts_on_belt(spots)
        self.robot.inputs[self.pin] = not any(abs(x - self.robot.scene.sensors[self.n]) < PART_HALF for _, x, _ in on_belt)
        if self.to_sensor and not self.robot.inputs[self.pin]:
            self.running = self.to_sensor = False
        speed = SPEED_AT_100 * self.speed / 100 * self.direction if self.running else 0.0
        self.travelled += speed * self.robot.dt / 1000
        if self.texture and self.running:
            self.texture.getField("translation").setSFVec2f([float(-self.travelled / 0.10 % 1), 0.0])
        # The belt's surface has no friction in the model, so a part moves exactly as fast as it is told here,
        # and stands still on a stopped belt. Near the gripper the part is left to the jaws.
        push = self.turn @ [speed, 0, 0]
        for n, _, _ in on_belt:
            if np.linalg.norm(spots[n] - tool) >= 0.05:
                self.robot.scene.nodes["part"][n].setVelocity([float(push[0]), float(push[1]), 0, 0, 0, 0])

    def control(self, on, speed, direction):
        speed = int(speed)
        if not 0 <= speed <= 100:
            raise self.robot.Error(f"The conveyor speed is a percentage from 0 to 100, {speed} provided.")
        self.running, self.speed, self.direction, self.to_sensor = bool(on) and speed > 0, speed, direction, False

    def put_part(self, n):
        """Put this part on the start of the belt, a little off the middle, as a hand would."""
        scene, random = self.robot.scene, self.robot.random
        scene.number("part", n)
        start = START_AT if scene.sensors[self.n] < 0 else -START_AT
        if any(abs(x - start) < 0.05 for part, x, _ in self.parts_on_belt(self.robot.part_spots()) if part != n):
            raise self.robot.Error("There is still a part at the start of the belt. Run the belt or take the part away.")
        bx, by, _, turn = scene.place("belt", self.n)
        along, across, angle = start, random.uniform(-0.005, 0.005), np.radians(turn)
        scene.put("part", n, bx + along * np.cos(angle) - across * np.sin(angle),
                  by + along * np.sin(angle) + across * np.cos(angle), turn + random.uniform(-29, 29), BELT_TOP + LYING)
        self.robot.last_part = n

    def state(self):
        return {"n": self.n, "id": f"ID_{self.n}", "pin": self.pin, "running": self.running, "speed": self.speed,
                "direction": self.direction, "connected": self.connected, "part_at_sensor": not self.robot.inputs[self.pin]}
