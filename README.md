# Simulated Niryo Ned2 for PyNiryo programs

A Ned2 with gripper and camera in the simulator Webots. It answers the same PyNiryo
commands as the real robot. A program written for the simulator runs on the real Ned2 when
the IP address is changed, and the other way round.

## Install and start

**Windows**

1. Install **Webots R2027a**: `webots-R2027a_setup.exe` from
   <https://github.com/cyberbotics/webots/releases>. No WSL is needed.
2. Download `ned2-simulator-windows.zip` from this repository's *Releases* page and unzip it.
   Python and PyNiryo are inside; nothing else has to be installed.
3. Double-click **Start simulator.bat**, or **Start simulator with conveyor.bat** for the scene
   with the conveyor belt.

`Python for my programs.bat` opens a command window in which `python` is the Python from the
zip, for running your own files: `python examples\first_program.py`.

**Mac and Linux**

1. Install Webots R2027a from the same page. On a Mac the app is not signed by a registered
   developer: the first time, right-click the app and choose *Open*.
2. Download this repository and double-click **start-simulator.command** (Linux:
   `bash start-simulator.command`). The first start installs PyNiryo into the folder `.venv`.
   `start-simulator-conveyor.command` opens the scene with the conveyor belt.

**By hand**, with your own Python: `pip install pyniryo`, then open `worlds/ned2.wbt` in Webots.
If the console says that Python was not found or that PyNiryo is missing, enter the full path of
that Python in Webots' preferences under *General → Python command* and reload the world.

The first start of Webots asks for a colour theme; you can untick the box that sends usage data.
When the console at the bottom shows `The simulated Ned2 is ready.`, the robot waits for programs.

**Check the installation:** `python tools/selftest.py` moves the arm, picks a part with the
camera and prints `OK` or what failed.

## Your first program

In a program, the simulator's address is `127.0.0.1`:

```python
from pyniryo import NiryoRobot
robot = NiryoRobot("127.0.0.1")      # real robot: "169.254.200.200" (cable) or "10.10.10.10" (its Wi-Fi)
```

Run it from the control panel (below), or from any editor or terminal, for example
`examples/first_program.py`.

**To start again from the beginning**, reload the world: Ctrl+Shift+R (Mac: Cmd+Shift+R).
All parts and the sheet go back to their start places. Saved poses, frames and workspaces are
forgotten.

## The control panel

Click into the 3D view and press **P**, or right-click the robot (in the 3D view or in the list on
the left) and choose *Show Robot Window*. The panel opens in your web browser. Its address is
<http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2>.

It has three tabs:

| Tab | What it does |
|---|---|
| **Robot** | *Move by hand*: − and + buttons move the tool along x, y, z or turn it, and move single joints. A click is one step (1 mm to 5 cm, 1° to 15°); a held button keeps the arm moving until it is let go, faster with a larger step chosen. Home position, *Gripper straight down*, gripper, speed. *Position of the tool*: x, y, z, roll, pitch, yaw, live, seen from the robot base or from any workspace or frame, and as a ready `PoseObject(...)` or `JointsPosition(...)` line. A position can be saved on the robot under a name; a saved position has *Go there* and *Into the program*. *Record a program by moving the robot*: move the robot, add a step (move here, pick here, place here, gripper, wait), and *Make a program from these steps* writes the program into the editor. *Follow a real robot*, see below. |
| **Parts and workspace** | Puts a part on the sheet, clears the sheet, or puts a part between the jaws. Type where the sheet should lie and how far it is turned: *Move the sheet and teach it* also saves it as a workspace under the name given, as showing the four markers does on the real robot. *Move only* and *Bump* leave the robot believing the old place. |
| **Program** | The editor, the program's output and a help box. See below. |

### The editor

- **Colours and line numbers.** A command the robot does not have (`robot.plase`) or a value that
  does not exist (`ObjectColor.REDD`) is underlined in red before the program runs.
- **Suggestions.** Typing `robot.` lists what the robot can do, with one line on each command;
  `ObjectColor.`, `PinID.` and the like list their values. Inside the brackets of a command the
  list offers its named values (`shape=`, `color=`), and inside quotes the workspaces and saved
  positions the robot has. ↑ ↓ choose, Enter or Tab takes it, Esc closes, Ctrl+Space opens the list.
- **Help for the command at the cursor.** With the cursor inside `robot.vision_pick( )` the box
  beside the editor says what the command does, what each value means (the one being typed is
  marked) and what comes back. It covers about 50 commands; the list knows all 134 of PyNiryo 1.3.
- **Step.** *Step* runs the program one line at a time. The line that runs next is marked green,
  and *Values* shows what the program's names hold at that moment (`found`, `color`, a counter).
  *Run on* runs the rest; during a normal run, *Pause* stops before the next line.
- **Before a program runs,** every `PoseObject(...)` and `JointsPosition(...)` written with plain
  numbers is checked: a position the arm cannot reach, or one that looks like millimetres or
  degrees, gets a yellow line number and a sentence saying why.
- **When a program stops with an error,** the line is marked red, a button jumps to it, and *What
  went wrong* says in one or two sentences what the error means and what to try: a misspelled
  command (with the nearest real one), a missing colon or bracket, wrong indentation, a refused
  move, a workspace name that does not exist, no connection. The output shows only the lines of
  the student's own program, not PyNiryo's inner ones.
- **Keys:** Ctrl+Enter runs, Ctrl+S saves (Mac: Cmd), Tab and Shift+Tab indent, Enter keeps the
  indentation and adds a level after a line that ends with `:`.
- **Saving.** Programs are kept by the simulator in the folder `Documents/Ned2 programs` (in the
  home folder when there is no `Documents`; the environment variable `NED2_PROGRAMS` names another
  place). Type a name, press Save or Ctrl+S; it works the same in every browser and asks nothing.
  *Open a program* lists that folder and the examples of this repository. *Show the folder* opens
  it in Explorer or Finder, for handing a file in. A program runs with that folder as its working
  folder.
- *Insert a command* lists common commands by topic; *Insert a position* adds a move to where the
  robot is now or to a saved position. Undo and Redo work as in any text box.

The panel needs the simulation to run (not paused). What is in the editor is also kept in the
browser, so an unsaved program survives a reload of the page.

## Keys in the 3D view

The same as the panel's part buttons, without leaving Webots. Click into the 3D view first.

| Key | What happens |
|---|---|
| 1 to 6 | this part is put on the sheet, at a random place (1–3 squares, 4–6 discs; red, green, blue) |
| 0 | all parts are taken off the sheet |
| G | the last part is put between the open jaws (gripper down at the table) |
| S | the sheet is pushed 6 to 12 mm, as if somebody bumped it; press again to put it back |
| B | the next part is put on the start of the conveyor belt (scene with a conveyor) |
| P | the control panel opens in the web browser |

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
- The LED ring shows its colour. Digital and analog outputs are remembered; of the inputs
  only DI5 is connected (the conveyor's IR sensor).
- In `worlds/ned2_conveyor.wbt`: a conveyor belt with an IR sensor, see below.

Not simulated: vacuum pump, electromagnet, sound, the CUSTOM button, NiryoStudio.
The program gets a clear error message for the first two.

## The conveyor belt and its IR sensor

Open `worlds/ned2_conveyor.wbt` (or use the conveyor start file). The belt lies along the left
side of the table and carries parts towards the robot. `examples/conveyor.py` runs the belt until
a part reaches the sensor, stops it, picks the part and places it.

- `set_conveyor()`, `run_conveyor()`, `stop_conveyor()`, `control_conveyor()`, `unset_conveyor()`
  and `get_conveyors_feedback()` work as in PyNiryo. There is one conveyor, `ConveyorID.ID_1`.
- The IR sensor is on **DI5**, wired like the conveyors in our lab: `PinState.HIGH` while the belt
  is empty, `PinState.LOW` while a part is in front of the sensor.
- Put parts on the belt with the key **B** or in the panel's *Parts and workspace* tab. The same
  tab has buttons to run and stop the belt by hand.
- A part that runs past the end of the belt falls off the table, as on the real one.
- **Assumed, not measured:** the belt's size and its speed (4 cm/s at speed 100). A part stops
  where the belt stopped; the real belt's short run-on after a stop is not modelled.

## Following a real robot

In the panel's *Robot* tab, type the real Ned2's IP address under *Follow a real robot* and click
*Follow*. The simulated arm then shows the real arm's joint angles, read about 20 times a second.
The program controls only the real robot; while following, the simulator refuses moves.

- The angles are read from the robot's Modbus server (port 5020), because the robot's PyNiryo
  port takes only one program at a time.
- Only the arm is followed: not the gripper, the parts or the conveyor.
- **Not tested on a real robot.** It was tested against a stand-in server that sends the numbers
  in the two layouts found in Niryo's software (new: registers 50–61 as floats; old: registers
  0–5 in milliradians).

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
| `worlds/ned2_conveyor.wbt` | the same scene with the conveyor belt |
| `protos/Ned2.proto`, `protos/meshes/` | the robot model |
| `controllers/ned2_pyniryo/ned2_pyniryo.py` | answers the PyNiryo commands and moves the arm |
| `controllers/ned2_pyniryo/kinematics.py` | joint angles ↔ gripper position, timing of moves |
| `controllers/ned2_pyniryo/network.py` | reads PyNiryo's messages from the network |
| `controllers/ned2_pyniryo/panel.py` | the control panel's side in the controller |
| `controllers/ned2_pyniryo/run_program.py` | runs a program for the panel: reports the line that comes next, waits in step mode |
| `controllers/ned2_pyniryo/conveyor.py` | the conveyor belt and its IR sensor |
| `controllers/ned2_pyniryo/mirror.py` | reads a real robot's joint angles for *Follow a real robot* |
| `plugins/robot_windows/ned2_panel/ned2_panel.html` | the control panel's web page |
| `tools/selftest.py` | checks an installation |
| `tools/make_proto.py`, `tools/make_world.py` | write the robot model and the scene; change numbers there, not in the generated files |
| `windows/`, `start-simulator.command`, `.github/workflows/windows.yml` | start files, and the build of the Windows download |
| `controllers/ned2_pyniryo/niryo_vision/` | Niryo's image processing, unchanged |
| `examples/` | three short programs: fixed positions, sorting with the camera, parts from the conveyor |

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
