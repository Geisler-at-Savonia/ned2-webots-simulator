"""Talks to a real Ned2 for the control panel. Each start does one short task and lets go of the robot again, because
its PyNiryo port (40001) serves one program at a time.

    python real_robot.py <address> <task> <values as JSON>        prints one line of JSON
    address: 10.10.10.10, or 127.0.0.1:40003 for a second simulator in place of a robot

Only documented PyNiryo commands are used. NOT TESTED ON A REAL ROBOT, only against a second simulator.
"""
import json
import sys

SLOW = 25                                   # percent: speed of the moves this file makes


def connect(address):
    import pyniryo.api.tcp_client as client
    host, _, port = address.partition(":")
    if port:
        client.TCP_PORT = int(port)
    return client.NiryoRobot(host, verbose=False)


def points_of(robot, name):
    """The four corners of a workspace. Robot software that can't tell them is asked for the poses of the corners."""
    try:
        return [[float(v) for v in point[:3]] for point in robot.get_workspace_points(name)]
    except Exception:
        corners = [(0, 0), (1, 0), (1, 1), (0, 1)]
        return [list(map(float, robot.get_target_pose_from_rel(name, 0.0, x, y, 0.0).to_list()[:3])) for x, y in corners]


def about(robot):
    status = robot.get_hardware_status()
    return {"model": str(status.hardware_version), "calibrate": bool(status.calibration_needed),
            "fault": str(status.error_message or "").strip("' "), "tool": robot.get_current_tool_id().name,
            "freedrive": bool(robot.get_learning_mode()),
            "workspaces": {name: points_of(robot, name) for name in robot.get_workspace_list()},
            "poses": list(robot.get_saved_pose_list())}


def task_about(robot, values):
    return about(robot)


def task_scan_tool(robot, values):
    robot.update_tool()
    return about(robot)


def task_freedrive(robot, values):
    robot.set_learning_mode(bool(values["on"]))
    return {"freedrive": bool(values["on"])}


def task_begin_touch(robot, values):
    """Close the gripper, so that its tip is one point, and switch freedrive on."""
    tool = robot.get_current_tool_id().name
    if tool.startswith("GRIPPER"):
        robot.set_learning_mode(False)
        robot.grasp_with_tool()
    robot.set_learning_mode(True)
    return {"freedrive": True, "tool": tool}


def task_above(robot, values):
    """Move the tool tip to a place, slowly: up first, then across, then down."""
    from pyniryo import PoseObject
    if robot.get_current_tool_id().name == "NONE":
        raise RuntimeError("The robot knows of no tool, so it can't tell where a tool tip is. Fit the gripper and click Find the tool.")
    robot.set_learning_mode(False)
    robot.calibrate_auto()
    robot.set_arm_max_velocity(SLOW)
    x, y, z, roll, pitch, yaw = values["pose"]
    now = robot.get_pose().to_list()
    if now[2] < 0.12:
        try:
            robot.move(PoseObject(now[0], now[1], 0.12, *now[3:6]))
        except Exception:                   # out of reach from here: over the folded position instead
            robot.move_to_home_pose()
    robot.move(PoseObject(x, y, max(z + 0.03, 0.12), roll, pitch, yaw))
    robot.move(PoseObject(x, y, z, roll, pitch, yaw))
    return {}


def task_read(robot, values):
    """Where the arm is now: for touching a marker."""
    return {"pose": [float(v) for v in robot.get_pose().to_list()[:6]], "tool": robot.get_current_tool_id().name}


def task_saved_pose(robot, values):
    return {"pose": [float(v) for v in robot.get_pose_saved(values["name"]).to_list()[:6]]}


def task_save_pose(robot, values):
    from pyniryo import PoseObject
    if values["name"] in robot.get_saved_pose_list():
        robot.delete_pose(values["name"])
    robot.save_pose(values["name"], PoseObject(*values["pose"]))
    return about(robot)


def task_save_workspace(robot, values):
    """`points`: the tool tip on the four markers. `poses`: the arm's poses with Niryo's calibration pin and no tool."""
    from pyniryo import PoseObject
    name = values["name"]
    old = points_of(robot, name) if name in robot.get_workspace_list() else None
    if old:                                 # the robot refuses to save over an existing name
        robot.delete_workspace(name)
    try:
        if values.get("poses"):
            robot.save_workspace_from_robot_poses(name, *(PoseObject(*pose) for pose in values["poses"]))
        else:
            robot.save_workspace_from_points(name, *values["points"])
    except Exception:
        if old:                             # the robot refused the new one: give it back the old one
            robot.save_workspace_from_points(name, *old)
        raise
    robot.set_learning_mode(False)
    return about(robot)


def main():
    address, task, values = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    robot = None
    try:
        robot = connect(address)
        answer = {"ok": True, **globals()["task_" + task](robot, values)}
    except ImportError as error:
        answer = {"ok": False, "text": f"PyNiryo is missing: {error}"}
    except Exception as error:
        text = str(error)
        if type(error).__name__ == "ClientNotConnectedException":
            text = (f"No answer from {address}. Is the robot switched on, and is this computer in the robot's network "
                    "(its Wi-Fi hotspot or a cable)?")
        answer = {"ok": False, "text": text.split(" KO : ", 1)[-1]}
    finally:
        if robot is not None:
            try:
                robot.close_connection()
            except Exception:
                pass
    print("\n" + json.dumps(answer), flush=True)


if __name__ == "__main__":
    main()
