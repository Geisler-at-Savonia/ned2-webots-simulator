"""What the robot's commands mean, without anything of Webots.

Two classes are made from this one: Ned2 (ned2_pyniryo.py) carries the commands out in the simulation, and Plan (plan.py)
only works out where the arm would go and how long that takes. They bring what is missing here: `follow` (move the arm),
`move_fingers`, `hold`, `look_for` (the camera), `joints`, the table (`scene`) and the belts.
"""
import traceback
from math import cos, pi, sin, tan

import numpy as np

import kinematics as arm
from sounds import LANGUAGES, SOUNDS, speaking_time
from tool import TOOLS

HOME = [0.0, 0.5, -1.25, 0.0, 0.0, 0.0]
HAND = np.linalg.inv(arm.matrix(*arm.FLANGE[0], *arm.FLANGE[1]))        # from the flange back to the last joint's frame


class RobotError(Exception):
    """Sent to the student's program as NiryoRobotException."""


class Commands:
    Error = RobotError

    def switch_on(self):
        """What the robot knows at the start."""
        self.speed = 100
        self.tool, self.magnet_pin, self.holding = TOOLS["GRIPPER_1"], None, False
        self.tcp_values, self.tcp_on = [self.tool.tcp, 0.0, 0.0, 0.0, 0.0, 0.0], True
        self.set_tool_point()
        self.home = list(HOME)
        self.collision = self.learning_mode = False
        self.picture_settings = [1.0, 1.0, 1.0]     # brightness, contrast, saturation
        self.inputs = {f"DI{n}": False for n in range(1, 6)}
        self.outputs = {f"DO{n}": False for n in range(1, 5)}
        self.analog = {"AI1": 0.0, "AI2": 0.0, "AO1": 0.0, "AO2": 0.0}
        self.volume = 100
        self.poses, self.trajectories, self.workspaces, self.frames = {}, {}, {}, {}
        self.taught = {}                            # workspace name: where it was taught, ("sheet", 1) or ("belt", 1)
        self.sheets_pushed = {}                     # sheet number: its place before somebody pushed it
        self.spent = dict.fromkeys(("moves", "tool", "camera"), 0.0)    # seconds, since the robot was switched on
        self.commands = {name[4:].upper(): getattr(self, name) for name in dir(self) if name.startswith("cmd_")}

    def tell(self, text):
        print(text)

    # ------------------------------------------------------------------ moving
    def check_joints(self, joints):
        if len(joints) != 6:
            raise RobotError("Six joint angles are needed")
        for n, (value, (low, high)) in enumerate(zip(joints, arm.LIMITS), 1):
            if not low <= value <= high:
                raise RobotError(f"joint_{n} not in range ({low:.2f}, {high:.2f}), {value:.3f} provided")

    def check_pose(self, target):
        for axis, value in zip("xyz", target[:3, 3]):
            low, high = arm.BOX[axis]
            if not low <= value <= high:
                hint = " Positions are in metres, not millimetres." if abs(value) > 5 else ""
                raise RobotError(f"{axis} not in range ( {low} , {high} ), {value:.3f} provided.{hint}")

    def solve(self, target, start):
        self.check_pose(target)
        joints = arm.inverse(target, start, self.tcp)
        if joints is None:
            x, y, z, roll, pitch, yaw = arm.pose(target)
            raise RobotError(f"The arm cannot reach x {x:.3f}, y {y:.3f}, z {z:.3f} with roll {roll:.2f}, pitch "
                             f"{pitch:.2f}, yaw {yaw:.2f}. It is too far away, too close, or the direction of the "
                             "gripper is not possible there.")
        return joints

    def go(self, where, linear=False):
        """`where` is a 4x4 pose or a list of six joint angles."""
        self.check_free("Call robot.clear_collision_detected() first.")
        if not isinstance(where, np.ndarray) or where.shape != (4, 4):
            self.check_joints(where)
            self.follow([self.goal, where])
        elif not linear:
            self.follow([self.goal, self.solve(where, self.goal)])
        else:
            self.follow(self.straight_line(where))

    def straight_line(self, target):
        self.check_pose(target)
        start = arm.forward(self.goal, self.tcp)
        turn = arm._turn(target[:3, :3] @ start[:3, :3].T)
        angle = np.linalg.norm(turn)
        pieces = int(max(np.linalg.norm(target[:3, 3] - start[:3, 3]) / 0.004, angle / 0.04, 1)) + 1
        points = [self.goal]
        for n in range(1, pieces + 1):
            part = n / pieces
            m = np.eye(4)
            m[:3, :3] = axis_turn(turn, angle * part) @ start[:3, :3]
            m[:3, 3] = start[:3, 3] + part * (target[:3, 3] - start[:3, 3])
            joints = arm.inverse(m, points[-1], self.tcp, only_near=True)
            if joints is None or np.abs(joints - points[-1]).max() > 0.5:
                raise RobotError(f"No straight line to this position: the arm gets stuck after {100 * part:.0f} % of "
                                 "the way (end of its reach, a joint limit, or a singularity). Try linear=False.")
            points.append(joints)
        return points

    def pick(self, where):
        above = self.above(where)
        self.release()
        self.go(above)
        self.go(where)
        self.grasp()
        self.go(above)

    def place(self, where):
        above = self.above(where)
        self.go(above)
        self.go(where)
        self.release()
        self.go(above)

    def above(self, where):
        m = where.copy() if isinstance(where, np.ndarray) else arm.forward(where, self.tcp)
        m[2, 3] += 0.05
        return m

    # ------------------------------------------------------------------ poses, frames and the sheet
    def frame(self, name):
        if name in ("", "world", "base_link", None):
            return np.eye(4)
        if name == "TCP":
            return arm.forward(self.goal, self.tcp)
        if name not in self.frames:
            raise RobotError(f"There is no frame called {name!r}. Known: {sorted(self.frames)}")
        return self.frames[name]["matrix"]

    def read_pose(self, d):
        if isinstance(d, (list, tuple)):
            return arm.matrix(*map(float, d[:6]))
        info = d.get("metadata", {})
        m = arm.matrix(*(float(d[key]) for key in ("x", "y", "z", "roll", "pitch", "yaw")))
        if info.get("length_unit") == "MILLIMETERS":
            m[:3, 3] /= 1000
        return self.frame(info.get("frame", "")) @ m

    def read_place(self, d):
        """A joint position or a pose, as PyNiryo sends it."""
        if isinstance(d, dict) and (d.get("obj_type") == "JOINTS" or "joint_0" in d or "joint_1" in d):
            return [float(d[key]) for key in sorted(key for key in d if key.startswith("joint_"))]
        return self.read_pose(d)

    @staticmethod
    def frame_from_points(origin, on_x, on_y):
        origin, x, y = np.array(origin, float), np.subtract(on_x, origin), np.subtract(on_y, origin)
        z = np.cross(x, y)
        if np.linalg.norm(z) < 1e-9:
            raise RobotError("Frame can't be created because 3 points are aligned")
        y = np.cross(z, x)
        m = np.eye(4)
        m[:3, :3] = np.stack([v / np.linalg.norm(v) for v in (x, y, z)]).T
        m[:3, 3] = origin
        return m

    def save_workspace(self, name, points):
        points = [list(map(float, point[:3])) for point in points]
        self.workspaces[name] = points
        self.frames[name] = {"matrix": self.frame_from_points(points[0], points[3], points[1]), "text": "",
                             "workspace": True}

    def first_sheet(self):
        if not self.scene.nodes["sheet"]:
            raise RobotError("There is no sheet on the table.")
        return min(self.scene.nodes["sheet"])

    def teach(self, kind, n, name=None, points=None):
        """Save the four markers of a sheet or of a conveyor as its workspace. Without `points` the simulator takes their
        true places, as if somebody had touched them perfectly. A new name replaces the old one."""
        scene = self.scene
        if name and name != scene.name(kind, n):
            self.check_name(kind, n, name)
            scene.names.pop((kind, n), None)
            if name != scene.name(kind, n):
                scene.names[kind, n] = name
        name = scene.name(kind, n)
        for old in [old for old, target in self.taught.items() if target == (kind, n) and old != name]:
            self.forget_workspace(old)
        self.save_workspace(name, points or scene.markers(kind, n))
        self.taught[name] = (kind, n)
        if kind == "sheet":
            self.sheets_pushed.pop(n, None)

    def check_name(self, kind, n, name):
        """Raise an error when this sheet or conveyor can't have this name for its workspace."""
        scene = self.scene
        if name in [scene.name(*other) for other in scene.targets() if other != (kind, n)]:
            raise RobotError(f"Another object on the table has the workspace {name} already. Choose another name.")
        if name in (f"{letter}{k}" for letter in "WC" for k in range(1, 5)) and name != f"{'W' if kind == 'sheet' else 'C'}{n}":
            raise RobotError(f"{name} is the usual name of another object. Choose another name.")

    def teach_all(self):
        for target in self.scene.targets():
            self.teach(*target)

    def forget_workspace(self, name):
        for known in (self.workspaces, self.frames, self.taught):
            known.pop(name, None)

    def workspace_error(self, name):
        """How far the workspace is from the nearest four markers on the table, in mm (the worst marker), or None."""
        points = np.array(self.workspaces[name])
        far = [np.linalg.norm(points - np.array(self.scene.markers(*target)), axis=1).max() for target in self.scene.targets()]
        return round(float(min(far)) * 1000, 1) if far and min(far) < 0.10 else None

    def workspace(self, name):
        if name not in self.workspaces:
            raise RobotError(f"There is no workspace called {name!r}. Known: {sorted(self.workspaces)}")
        return [np.array(point) for point in self.workspaces[name]]

    def spot_on_sheet(self, name, height, x, y, turn):
        p = self.workspace(name)
        place = self.frames[name]["matrix"] @ arm.matrix(np.linalg.norm(p[3] - p[0]) * y,
                                                         np.linalg.norm(p[1] - p[0]) * x, 0, 0, 0, -turn)
        roll, pitch, yaw = arm.pose(place)[3:]
        middle = np.mean(p, axis=0)
        centre = 0.0
        if abs(middle[1]) > abs(middle[0]) and abs(middle[1]) > 0.05:
            centre = pi / 2 if middle[1] > 0 else -pi / 2
        yaw += pi if yaw < centre - pi / 2 else -pi if yaw > centre + pi / 2 else 0
        at = place[:3, 3]
        # The gripper points straight down: 1.5708, as in the robot's own software
        return [*map(float, at + place[:3, 2] * height), roll, pitch + 1.5708, yaw]

    def markers_in_view(self, place=None, edge=0):
        """("sheet", 1) or ("belt", 1): how many of its markers are in the camera's picture, at least `edge` pixels from its border."""
        back = np.linalg.inv(self.camera_place() if place is None else place)
        half_width, half_height = self.lens[0] / 2, self.lens[1] / 2
        scale, seen = half_width / tan(self.lens[2] / 2), {}
        for target in self.scene.targets():
            points = [(back @ [*marker, 1.0])[:3] for marker in self.scene.markers(*target)]
            seen[target] = sum(bool(x > 0.01 and abs(y / x) * scale < half_width - edge and abs(z / x) * scale < half_height - edge)
                               for x, y, z in points)
        return seen

    def view_of(self, target):
        """Joint angles from which the camera sees all four of these markers and none of the others, or None."""
        x, y, z = np.mean(self.scene.markers(*target), axis=0)
        far, way = np.hypot(x, y), np.arctan2(y, x)
        tries = sorted(((back, side, z + height) for back in (0.04, 0.08, 0.12, 0.16, 0.20) for side in (0.0, 0.05, -0.05, 0.10, -0.10)
                        for height in (0.35, 0.30, 0.25, 0.22)),
                       key=lambda t: abs(t[0] - 0.12) + abs(t[1]) + abs(t[2] - z - 0.35))
        for back, side, height in tries:
            at = np.array([[cos(way), -sin(way)], [sin(way), cos(way)]]) @ [far - back, side]
            q = arm.inverse(arm.matrix(*at, height, 0.0, 1.5708, way), self.goal, self.tcp)
            if q is None:
                continue
            place = self.camera_place(q)
            if self.markers_in_view(place, 25)[target] == 4 and not any(
                    count for other, count in self.markers_in_view(place, -15).items() if other != target):
                return q
        return None

    def target(self, kind, n):
        """Check that there is such an object with markers on the table."""
        if (kind, self.scene.number(kind, n)) not in self.scene.targets():
            raise RobotError(f"Conveyor {n} has no markers. Clip them on first.")
        return kind, n

    def part_on_sheet(self, name, height, shape, color):
        found = self.look_for(name, shape, color)
        return found, found and self.spot_on_sheet(name, height, found.x, found.y, found.yaw)

    # ------------------------------------------------------------------ the robot's commands
    def cmd_handshake(self, version):
        return [{}]

    def cmd_calibrate(self, mode):
        pass

    def cmd_get_learning_mode(self):
        return [self.learning_mode]

    def cmd_set_learning_mode(self, on):
        self.learning_mode = on == "TRUE"

    def cmd_set_arm_max_velocity(self, percent):
        if not 0 < percent <= 100:
            raise RobotError("The speed must be between 1 and 100 percent")
        self.speed = percent

    def cmd_set_jog_control(self, on):
        pass

    def cmd_get_collision_detected(self):
        return [self.collision]

    def cmd_clear_collision_detected(self):
        self.collision = False

    # moving
    def cmd_get_joints(self):
        return [float(v) for v in self.joints()]

    def cmd_get_pose(self):
        return arm.pose(arm.forward(self.joints(), self.tcp))

    def cmd_get_pose_quat(self):
        m = arm.forward(self.joints(), self.tcp)
        turn = arm._turn(m[:3, :3])
        angle = np.linalg.norm(turn)
        axis = turn / angle if angle > 1e-9 else np.zeros(3)
        return [float(v) for v in (*m[:3, 3], *(axis * sin(angle / 2)), cos(angle / 2))]

    def cmd_move(self, place, linear="FALSE"):
        place = self.read_place(place)
        if linear == "TRUE" and not isinstance(place, np.ndarray):
            raise RobotError("The robot can only do a linear move with a pose, not with joints")
        self.go(place, linear == "TRUE")

    def cmd_move_joints(self, *joints):
        self.go([float(v) for v in joints])

    def cmd_move_pose(self, *values):
        self.go(self.frame(values[6] if len(values) > 6 else "") @ self.read_pose(values[:6]))

    def cmd_move_linear_pose(self, *values):
        self.go(self.frame(values[6] if len(values) > 6 else "") @ self.read_pose(values[:6]), True)

    def cmd_shift_pose(self, axis, value, linear="FALSE"):
        now = arm.pose(arm.forward(self.goal, self.tcp))
        now[["X", "Y", "Z", "ROLL", "PITCH", "YAW"].index(axis)] += float(value)
        self.go(arm.matrix(*now), linear == "TRUE")

    def cmd_shift_linear_pose(self, axis, value):
        self.cmd_shift_pose(axis, value, "TRUE")

    def cmd_move_relative(self, offset, frame="world", linear=False):
        base = self.frame(frame)
        now = arm.pose(np.linalg.inv(base) @ arm.forward(self.goal, self.tcp))
        self.go(base @ arm.matrix(*np.add(now, offset)), linear)

    def cmd_move_linear_relative(self, offset, frame="world"):
        self.cmd_move_relative(offset, frame, True)

    def cmd_jog(self, shift, frame="world"):
        if isinstance(shift, dict) and shift.get("obj_type") == "JOINTS":
            self.cmd_jog_joints(*(shift[key] for key in sorted(key for key in shift if key.startswith("joint_"))))
        else:
            self.cmd_move_relative([float(shift[key]) for key in ("x", "y", "z", "roll", "pitch", "yaw")], frame)

    def cmd_jog_joints(self, *shift):
        self.go([float(v) for v in self.goal + np.array(shift, float)])

    def cmd_jog_pose(self, *shift):
        self.cmd_move_relative([float(v) for v in shift])

    def cmd_move_to_home_pose(self):
        self.go(self.home)

    def cmd_get_home_pose(self):
        return list(self.home)

    def cmd_set_home_pose(self, place):
        self.home = self.read_place(place)

    def cmd_reset_home_pose(self):
        self.home = list(HOME)

    def cmd_forward_kinematics(self, joints):
        x, y, z, roll, pitch, yaw = arm.pose(arm.forward(self.read_place(joints), self.tcp))
        return [pose_dict([x, y, z, roll, pitch, yaw])]

    def cmd_inverse_kinematics(self, target):
        joints = self.solve(self.read_pose(target), self.goal)
        return [{**{f"joint_{n}": float(v) for n, v in enumerate(joints)}, "metadata": {"version": 1}}]

    # saved poses and trajectories (kept until the world is closed or reloaded)
    def cmd_get_pose_saved(self, name):
        return [pose_dict(self.saved(self.poses, name, "pose"))]

    def cmd_save_pose(self, name, *values):
        self.poses[name] = arm.pose(self.read_pose(values[0] if len(values) == 1 else values))

    def cmd_delete_pose(self, name):
        self.saved(self.poses, name, "pose")
        del self.poses[name]

    def cmd_get_saved_pose_list(self):
        return [sorted(self.poses)]

    @staticmethod
    def saved(where, name, kind):
        if name not in where:
            raise RobotError(f"There is no {kind} called {name!r}. Known: {sorted(where)}")
        return where[name]

    def cmd_execute_trajectory(self, places, smoothing=0.0):
        for place in [self.read_place(place) for place in places]:
            self.go(place)

    def cmd_execute_trajectory_from_poses(self, poses, smoothing=0.0):
        self.cmd_execute_trajectory(poses)

    def cmd_execute_trajectory_from_poses_and_joints(self, places, kinds, smoothing=0.0):
        for place, kind in zip(places, kinds):
            self.go([float(v) for v in place] if kind == "joints" else self.read_pose(place))

    def cmd_save_trajectory(self, points, name, text=""):
        self.trajectories[name] = [p if isinstance(p, list) else self.read_place(p) for p in points]

    def cmd_get_trajectory_saved(self, name):
        return [[{**{f"joint_{n}": v for n, v in enumerate(p)}, "metadata": {"version": 1}}
                 for p in self.saved(self.trajectories, name, "trajectory")]]

    def cmd_get_saved_trajectory_list(self):
        return [sorted(self.trajectories)]

    def cmd_execute_registered_trajectory(self, name):
        points = self.saved(self.trajectories, name, "trajectory")
        self.go(points[0])
        self.follow(points)

    def cmd_delete_trajectory(self, name):
        self.saved(self.trajectories, name, "trajectory")
        del self.trajectories[name]

    def cmd_clean_trajectory_memory(self):
        self.trajectories.clear()

    # frames
    def cmd_get_saved_dynamic_frame_list(self):
        return [sorted(self.frames), [self.frames[name]["text"] for name in sorted(self.frames)]]

    def cmd_get_saved_dynamic_frame(self, name):
        frame = self.saved(self.frames, name, "frame")
        return [name, frame["text"], frame["matrix"].tolist()]

    def cmd_save_dynamic_frame_from_poses(self, name, text, origin, on_x, on_y, of_workspace="FALSE"):
        points = [self.read_pose(p)[:3, 3] for p in (origin, on_x, on_y)]
        self.frames[name] = {"matrix": self.frame_from_points(*points), "text": text, "workspace": False}

    def cmd_save_dynamic_frame_from_points(self, name, text, origin, on_x, on_y, of_workspace="FALSE"):
        self.frames[name] = {"matrix": self.frame_from_points(origin, on_x, on_y), "text": text, "workspace": False}

    def cmd_edit_dynamic_frame(self, name, new_name, text):
        self.saved(self.frames, name, "frame")
        self.frames[new_name] = {**self.frames.pop(name), "text": text}

    def cmd_delete_dynamic_frame(self, name, of_workspace="FALSE"):
        if self.saved(self.frames, name, "frame")["workspace"]:
            raise RobotError("Can't remove a dynamic frame which belong to a workspace")
        del self.frames[name]

    # tool
    def other_tool(self, can, instead=""):
        """The mounted tool can't do this."""
        return RobotError(f"The robot carries the {self.tool.name.lower()}, which can't {can}." + (f" Use {instead}." if instead else "")
                          + " grasp_with_tool and release_with_tool work with every tool.")

    def need_jaws(self, can):
        if self.tool.kind != "jaws":
            raise self.other_tool(can)

    def need_vacuum(self, can):
        if self.tool.kind != "vacuum":
            raise self.other_tool(can, "open_gripper and close_gripper" if self.tool.kind == "jaws" else "")

    def need_magnet(self, pin):
        """The robot does not notice an electromagnet by itself: the program says on which output it is."""
        if self.tool.kind != "magnet":
            raise RobotError(f"The robot carries the {self.tool.name.lower()}, not the electromagnet.")
        if pin is None and self.magnet_pin is None:
            raise RobotError("The robot does not know its electromagnet yet. Call robot.setup_electromagnet(PinID.DO4) first.")
        if pin is not None:
            self.pin(self.outputs, pin)
        return pin or self.magnet_pin

    def grasp(self):
        if self.tool.kind == "magnet":
            self.need_magnet(None)
        self.hold(True)

    def release(self):
        if self.tool.kind == "magnet":
            self.need_magnet(None)
        self.hold(False)

    def cmd_update_tool(self):
        pass

    def cmd_get_current_tool_id(self):
        return ["NONE" if self.tool.kind == "magnet" and not self.magnet_pin else self.tool.key]

    def cmd_grasp_with_tool(self):
        self.grasp()

    def cmd_release_with_tool(self):
        self.release()

    def cmd_open_gripper(self, *speed_and_force):
        self.need_jaws("open")
        self.release()

    def cmd_close_gripper(self, *speed_and_force):
        self.need_jaws("close")
        self.grasp()

    def cmd_control_gripper(self, position, *speed_and_force):
        self.need_jaws("open and close")
        low, high = self.tool.numbers
        if not low <= position <= high:
            raise RobotError(f"The position of this gripper goes from {low} (closed) to {high} (open)")
        self.move_fingers(self.tool.closed + (position - low) / (high - low) * (self.tool.widest() - self.tool.closed))

    def cmd_get_current_tool_position(self):
        low, high = self.tool.numbers
        if self.tool.kind != "jaws":
            return [low if self.holding else high]
        return [int(low + (high - low) * (self.finger_positions().mean() - self.tool.closed) / (self.tool.widest() - self.tool.closed))]

    def cmd_get_gripper_specs(self, key):
        tool = TOOLS.get(key)
        if not tool or tool.numbers[1] == 0:
            raise RobotError(f"There are no such numbers for the tool {key}.")
        return [list(tool.numbers), list(tool.torque)]

    def cmd_tool_reboot(self):
        pass

    def cmd_pull_air_vacuum_pump(self, *torques):
        self.need_vacuum("pull air")
        self.grasp()

    def cmd_push_air_vacuum_pump(self, *torques):
        self.need_vacuum("push air")
        self.release()

    def cmd_setup_electromagnet(self, pin):
        if self.tool.kind != "magnet":
            raise RobotError(f"The robot carries the {self.tool.name.lower()}. Put the electromagnet on first: control panel, Robot.")
        self.magnet_pin = self.need_magnet(pin)

    def cmd_activate_electromagnet(self, pin):
        self.outputs[self.need_magnet(pin)] = True
        self.hold(True)

    def cmd_deactivate_electromagnet(self, pin):
        self.outputs[self.need_magnet(pin)] = False
        self.hold(False)

    def set_tool_point(self):
        self.tcp = arm.matrix(*self.tcp_values) if self.tcp_on else np.eye(4)

    def cmd_enable_tcp(self, on):
        self.tcp_on = on == "TRUE"
        self.set_tool_point()

    def cmd_set_tcp(self, *values):
        self.tcp_values, self.tcp_on = [float(v) for v in values], True
        self.set_tool_point()

    def cmd_reset_tcp(self):
        self.cmd_set_tcp(self.tool.tcp, 0, 0, 0, 0, 0)

    def cmd_get_tcp(self):
        return list(self.tcp_values)

    def cmd_pick(self, place):
        self.pick(self.read_place(place))

    def cmd_place(self, place):
        self.place(self.read_place(place))

    def cmd_pick_from_pose(self, *values):
        self.pick(self.read_pose(values))

    def cmd_place_from_pose(self, *values):
        self.place(self.read_pose(values))

    def cmd_pick_and_place(self, pick, place, smoothing=0.0):
        pick, place = self.read_place(pick), self.read_place(place)
        self.pick(pick)
        self.place(place)

    # inputs and outputs: remembered, nothing is connected to them
    def pin(self, pins, name):
        if name not in pins:
            raise RobotError(f"There is no pin {name!r} here. Known: {sorted(pins)}")
        return name

    def cmd_set_pin_mode(self, pin, mode):
        pass

    def cmd_digital_write(self, pin, state):
        self.outputs[self.pin(self.outputs, pin)] = state == "HIGH"

    def cmd_digital_read(self, pin):
        pins = {**self.inputs, **self.outputs}
        return ["HIGH" if pins[self.pin(pins, pin)] else "LOW"]

    def cmd_get_digital_io_state(self):
        return sorted([[name, 1, int(value)] for name, value in self.inputs.items()] +
                      [[name, 0, int(value)] for name, value in self.outputs.items()])

    def cmd_analog_write(self, pin, volts):
        self.analog[self.pin(self.analog, pin)] = float(volts)

    def cmd_analog_read(self, pin):
        return [self.analog[self.pin(self.analog, pin)]]

    def cmd_get_analog_io_state(self):
        return [[name, 1 if name.startswith("AI") else 0, value] for name, value in sorted(self.analog.items())]

    def cmd_get_hardware_status(self):
        names = [f"Stepper Axis {n}" for n in (1, 2, 3)] + [f"Servo Axis {n}" for n in (4, 5, 6)]
        return [40.0, "ned2", True, "''", False, False, names, ["simulated"] * 6, [35] * 6, [12.0] * 6, [0] * 6]

    def belt(self, conveyor_id):
        """A belt the program has activated, by its ID."""
        n = {"ID_1": 1, "-1": 1, "ID_2": 2, "-2": 2}.get(str(conveyor_id))
        if not self.belts:
            raise RobotError("There is no conveyor belt on the table. Add one in the control panel, under Table.")
        if n not in self.belts or not self.belts[n].connected:
            raise RobotError("The conveyor is not activated. Call robot.set_conveyor() first and use the ID it returns.")
        return self.belts[n]

    def cmd_get_connected_conveyors_id(self):
        return [[f"ID_{n}" for n, belt in sorted(self.belts.items()) if belt.connected]]

    def cmd_set_conveyor(self):
        new = [n for n, belt in sorted(self.belts.items()) if not belt.connected]
        if not new:
            return ["NONE"]                 # PyNiryo then asks for the conveyors that are already known
        self.belts[new[0]].connected = True
        return [f"ID_{new[0]}"]

    def cmd_unset_conveyor(self, conveyor_id):
        belt = self.belt(conveyor_id)
        belt.running = belt.connected = False

    def cmd_control_conveyor(self, conveyor_id, on, speed, direction):
        self.belt(conveyor_id).control(on in (True, "TRUE", "True", 1), speed, -1 if str(direction) in ("BACKWARD", "-1") else 1)

    def cmd_get_conveyors_feedback(self):
        return [{"conveyor_id": f"ID_{n}", "direction": belt.direction, "connection_state": True, "running": belt.running,
                 "speed": belt.speed} for n, belt in sorted(self.belts.items()) if belt.connected]

    def cmd_set_image_brightness(self, factor):
        self.picture_settings[0] = float(factor)

    def cmd_set_image_contrast(self, factor):
        self.picture_settings[1] = float(factor)

    def cmd_set_image_saturation(self, factor):
        self.picture_settings[2] = float(factor)

    def cmd_get_image_parameters(self):
        return list(self.picture_settings)

    def cmd_get_target_pose_from_rel(self, name, height, x, y, turn):
        return [self.spot_on_sheet(name, float(height), float(x), float(y), float(turn))]

    def cmd_get_target_pose_from_cam(self, name, height, shape, color):
        found, place = self.part_on_sheet(name, height, shape, color)
        return [True, place, found.shape.name, found.color.name] if found else [False, [], "", ""]

    def cmd_detect_object(self, name, shape, color):
        found = self.look_for(name, shape, color)
        if not found:
            return [False, 0, 0, 0, "", ""]
        return [True, float(found.x), float(found.y), float(found.yaw), found.shape.name, found.color.name]

    def cmd_vision_pick(self, name, height, shape, color, look_from=None):
        if look_from is not None:
            self.go(self.read_place(look_from))
        found, place = self.part_on_sheet(name, height, shape, color)
        if not found:
            return [False, "", ""]
        self.pick(arm.matrix(*place))
        return [True, found.shape.name, found.color.name]

    def cmd_move_to_object(self, name, height, shape, color):
        found, place = self.part_on_sheet(name, height, shape, color)
        if not found:
            return [False, "", ""]
        self.go(arm.matrix(*place))
        return [True, found.shape.name, found.color.name]

    def cmd_save_workspace_from_poses(self, name, *poses):
        self.save_workspace(name, [self.read_pose(p)[:3, 3] for p in poses])

    def cmd_save_workspace_from_points(self, name, *points):
        self.save_workspace(name, points)

    def cmd_delete_workspace(self, name):
        self.workspace(name)
        self.forget_workspace(name)

    def cmd_get_workspace_ratio(self, name):
        p = self.workspace(name)
        return [float(np.linalg.norm(p[1] - p[0]) / np.linalg.norm(p[3] - p[0]))]

    def cmd_get_workspace_list(self):
        return [sorted(self.workspaces)]

    def cmd_get_workspace_points(self, name):
        return [[float(v) for v in point] for point in self.workspace(name)]

    def cmd_get_workspace_poses(self, name):
        turn = arm.pose(self.frames[name]["matrix"])[3:] if self.workspace(name) else None
        return [pose_dict([*point, *turn]) for point in self.workspaces[name]]

    def cmd_led_ring_solid(self, color, *rest):
        self.light(color)

    def cmd_led_ring_turn_off(self, *rest):
        self.light([0, 0, 0])

    cmd_led_ring_flash = cmd_led_ring_breath = cmd_led_ring_snake = cmd_led_ring_chase = cmd_led_ring_solid

    cmd_led_ring_wipe = cmd_led_ring_go_up = cmd_led_ring_go_up_down = cmd_led_ring_solid

    def cmd_led_ring_alternate(self, colors, *rest):
        self.light(colors[0])

    def cmd_led_ring_custom(self, colors):
        self.light(colors[0])

    def cmd_led_ring_set_led(self, led, color):
        self.light(color)

    def cmd_led_ring_rainbow(self, *rest):
        self.light([255, 255, 255])

    cmd_led_ring_rainbow_cycle = cmd_led_ring_rainbow_chase = cmd_led_ring_rainbow

    # ------------------------------------------------------------------ answering
    # sounds
    def cmd_get_sounds(self):
        return [list(SOUNDS)]

    @staticmethod
    def tones(name):
        if name not in SOUNDS:
            raise RobotError(f"There is no sound called {name!r}. Known: {', '.join(SOUNDS)}")
        return SOUNDS[name]

    def cmd_get_sound_duration(self, name):
        return [self.tones(name)[0]]

    def cmd_play_sound(self, name, wait_end="TRUE", start=0, end=0):
        length, tones = self.tones(name)
        start, end = max(0.0, float(start)), min(float(end) or length, length)
        self.sound(name=name, tones=tones, start=start, end=end)
        if wait_end == "TRUE":
            self.wait(max(0.0, end - start))

    def cmd_stop_sound(self):
        self.sound(stop=True)

    def cmd_set_volume(self, percent):
        self.volume = float(percent)

    def cmd_say(self, text, language=0):
        text = str(text)
        if len(text) > 100 or int(language) not in range(len(LANGUAGES)):       # the real robot stays silent then, without an error
            return self.say("The robot says only texts of up to 100 characters, so this one is not spoken." if len(text) > 100
                            else f"The robot knows the languages 0 to {len(LANGUAGES) - 1}, so this text is not spoken.")
        self.sound(text=text, language=LANGUAGES[int(language)])
        self.wait(speaking_time(text))

    def answer(self, request):
        name, values = str(request.get("command", "")).upper(), request.get("param_list", [])
        reply, payload = {"status": "OK", "command": name, "list_ret_param": [], "payload_size": 0}, b""
        try:
            if name not in self.commands:
                raise RobotError(f"The simulator does not know the command {name}. It may still work on the real robot.")
            result = self.commands[name](*values)
            if isinstance(result, tuple):
                result, payload = result
            reply["list_ret_param"], reply["payload_size"] = result or [], len(payload)
        except RobotError as error:
            self.tell(f"{name}: {error}")
            reply.update(status="KO", message=str(error))
        except (TypeError, ValueError, KeyError, IndexError) as error:
            self.tell(f"{name}: wrong or missing values ({error!r})")
            reply.update(status="KO", message=f"Wrong or missing values for {name}: {error}")
        except Exception as error:          # a fault in the simulator itself must not end the simulation
            traceback.print_exc()
            reply.update(status="KO", message=f"The simulator has a fault in {name}: {error!r}")
        return reply, payload


def axis_turn(turn, angle):
    """Rotation matrix for a turn by `angle` about the direction of `turn`."""
    length = np.linalg.norm(turn)
    if length < 1e-9:
        return np.eye(3)
    x, y, z = turn / length
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + sin(angle) * k + (1 - cos(angle)) * k @ k


def pose_dict(values):
    d = dict(zip(("x", "y", "z", "roll", "pitch", "yaw"), map(float, values)))
    d["metadata"] = {"version": 2, "frame": "", "length_unit": "METERS"}
    return d
