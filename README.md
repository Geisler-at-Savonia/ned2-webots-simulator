# Simulated Niryo Ned2 for PyNiryo programs

A Ned2 with gripper and camera in the free simulator Webots. It answers the same PyNiryo
commands as the real robot. A program written for the simulator runs on the real Ned2 when
the IP address is changed, and the other way round. There is no limit on the number of
instructions and no licence.

Built 2026-12-15 on a Mac. **Not yet tried on Windows, and not yet compared with a real Ned2.**

## Install (once)

1. **Webots R2027a**: download the installer from
   <https://github.com/cyberbotics/webots/releases> and install it. Windows needs no WSL.
   On a Mac the app is not signed by a registered developer: the first time, right-click
   the app and choose *Open*.
2. **Python with PyNiryo**: in a terminal, `pip install pyniryo`. This also installs
   `numpy` and `opencv`, which the simulator needs.

## Start

1. Open `worlds/ned2.wbt` (double-click, or in Webots: *File → Open World*). The first
   start asks for a colour theme; you can untick the box that sends usage data.
2. The console at the bottom shows `The simulated Ned2 is ready.`
3. Run a program, for example `examples/first_program.py`, from any editor or terminal.

In the program, the simulator's address is `127.0.0.1`:

```python
from pyniryo import NiryoRobot
robot = NiryoRobot("127.0.0.1")      # real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
```

**If the console says that Python was not found** or that PyNiryo is missing: open Webots'
preferences, and under *General* enter the full path of the Python that has PyNiryo as
*Python command* (on a Mac for example `/usr/bin/python3`). Then reload the world.

**To start again from the beginning**, reload the world: Ctrl+Shift+R (Mac: Cmd+Shift+R).
All parts go back to their start places. Saved poses and frames are forgotten.

## Your hand: keys in the 3D view

Click into the 3D view first.

| Key | What happens |
|---|---|
| 1 to 6 | this part is put on the sheet, at a random place (1–3 squares, 4–6 discs; red, green, blue) |
| 0 | all parts are taken off the sheet |
| G | the last part is put between the open jaws (gripper down at the table) |
| S | the sheet is pushed 6 to 12 mm, as if somebody bumped it; press again to put it back |

The S key makes the fault from class: the robot still believes the sheet lies where it was
taught, so camera picks land beside the part.

The small picture in the top left corner is what the robot's camera sees.

## What is simulated

- All six joints with the Ned2's limits, speeds and accelerations; joint moves, pose moves,
  linear moves, `pick`, `place`, `shift_pose`, `move_relative`, saved poses, trajectories, frames.
- The gripper (Gripper 1). Parts are held by friction, not glued: a pick that is more than
  about 5 mm off along the jaws misses the part or lands on it.
- The camera and the vision sheet, saved as workspace `W1`. The picture goes through
  Niryo's own image processing, so `vision_pick`, `detect_object` and
  `get_target_pose_from_cam` behave as on the robot, including "not found" when a marker is hidden.
- Collision detection: the arm stops when it hits the table or a part, the program gets a
  `NiryoRobotException`, and `clear_collision_detected()` is needed before the next move.
- The LED ring shows its colour. Digital and analog outputs are remembered; nothing is
  connected to the inputs.

Not simulated: conveyor belt, vacuum pump, electromagnet, sound, the CUSTOM button, NiryoStudio.
The program gets a clear error message for the first three.

## How it differs from the real robot

- The simulated arm goes exactly where it is told. The camera finds a part to within 2 to 4 mm.
  The real robot is less exact in both.
- A target the arm cannot reach is refused at once with a message that says why. The real
  robot's messages are shorter.
- Positions in millimetres by mistake (`250` in place of `0.25`) are refused with a hint.
- The parts are 30 mm wide and 12 mm high. The real parts were not measured.
- The camera position was taken from a photo of our Ned2, not from a drawing.

## Several robots, or a server

Each Webots window is one robot. A second robot needs another port. Copy `worlds/ned2.wbt`
and change its last lines to

```
Ned2 {
  controllerArgs [ "--port" "40002" ]
}
```

and in the program:

```python
import pyniryo.api.tcp_client as tcp_client
tcp_client.TCP_PORT = 40002          # before NiryoRobot(...)
```

By default the simulator only answers programs on the same computer. With `"--everyone"` in
`controllerArgs` it accepts other computers as well. **PyNiryo has no password**: do this only on a
network you trust.

Webots can run without a window (`webots --batch --no-rendering --minimize world.wbt`) and
can show its 3D view in a browser (`--stream`). Two robots side by side on one computer were
tried; the browser view and a server were not.

## Files

| File | What |
|---|---|
| `worlds/ned2.wbt` | the scene: table, robot, sheet, six parts |
| `protos/Ned2.proto`, `protos/meshes/` | the robot model |
| `controllers/ned2_pyniryo/ned2_pyniryo.py` | answers the PyNiryo commands and moves the arm |
| `controllers/ned2_pyniryo/kinematics.py` | joint angles ↔ gripper position, timing of moves |
| `controllers/ned2_pyniryo/network.py` | reads PyNiryo's messages from the network |
| `controllers/ned2_pyniryo/niryo_vision/` | Niryo's image processing, unchanged |
| `examples/` | two short programs: fixed positions, and sorting with the camera |

## Licence and credits

This is an independent teaching project of Savonia University of Applied Sciences. It is
**not made, supported or endorsed by Niryo**. "Niryo" and "Ned2" are names of Niryo SAS and
are used here only to say which robot is simulated.

Copied from Niryo's `ned_ros` v5.9.0 (<https://github.com/NiryoRobotics/ned_ros>, GPL-3.0),
copyright Niryo:

- `protos/meshes/*.stl`: the 3D models, unchanged
- `worlds/textures/workspace_1.jpg`: the vision sheet, cropped to its square and resized
- `controllers/ned2_pyniryo/niryo_vision/*.py`: the image processing, unchanged except for
  the added `__init__.py`

Everything else was written for this project (2026), using the lengths, limits and command
names from `ned_ros` and PyNiryo. Because of the copied parts, the whole repository is under
the **GPL-3.0**; see `LICENSE`. It may be used, shared and changed as long as it stays under
that licence. PyNiryo is not included; students install it themselves. Webots is Apache-2.0.
