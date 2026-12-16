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
3. Double-click **Start in the browser.bat**. Webots runs without its window, and the control panel
   with its 3D view opens in your web browser. Conveyors can be added there, in the tab *Table*.

   With Webots' own window: **Start simulator.bat**, or **Start simulator with conveyor.bat** for the
   scene with the conveyor belt.

`Python for my programs.bat` opens a command window in which `python` is the Python from the
zip, for running your own files: `python examples\first_program.py`.

**Mac and Linux**

1. Install Webots R2027a from the same page. On a Mac the app is not signed by a registered
   developer: the first time, right-click the app and choose *Open*.
2. Download this repository and double-click **start-in-browser.command** (Linux:
   `bash start-in-browser.command`): the control panel with its 3D view opens in your web browser,
   Webots runs without its window. The first start installs PyNiryo into the folder `.venv`.
   With Webots' own window: `start-simulator.command`, or `start-simulator-conveyor.command` for the
   scene with the conveyor belt.

On a Mac the start files also change one setting of Webots, and only of Webots (`NSAppSleepDisabled`).
Without it macOS slows the simulation down to a quarter of its speed when another window, for example
the browser, covers Webots. `defaults delete com.cyberbotics.webots NSAppSleepDisabled` takes it back.

**By hand**, with your own Python: `pip install pyniryo`, then open `worlds/ned2.wbt` in Webots.
If the console says that Python was not found or that PyNiryo is missing, enter the full path of
that Python in Webots' preferences under *General → Python command* and reload the world.

**Closing it:** *Close the simulator* at the top of the panel ends Webots when it runs without a window.
If only the browser tab was closed, the simulator goes on running; the same start file opens the panel again.

The first start of Webots with its window asks for a colour theme; you can untick the box that sends usage data.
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
Sheets, conveyors and parts are again as in the start scene. Saved poses, frames and workspaces are
forgotten.

## The control panel

The panel opens in your web browser when the simulator starts. If it was closed: click into Webots' 3D
view and press **P**, or right-click the robot (there or in the list on the left) and choose *Show Robot
Window*. Its address is
<http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2>.

When Webots is closed, the panel's tab closes too, about three seconds later. A web page can only close
its own tab, so no other tab is touched. If the browser does not allow it (something else was shown in
that tab before), a line at the bottom says that Webots was closed. Loading the world again closes nothing,
and neither does a simulator on another computer. Tested in Chrome.

**New to it?** The button *Lessons* opens guided lessons, see below.

It has four tabs:

| Tab | What it does |
|---|---|
| **Robot** | *The robot in 3D*: the robot and its table, live. The gripper is moved by dragging it with the mouse, see below. *Move by hand*: − and + buttons move the tool along x, y, z or turn it, and move single joints. A click is one step (1 mm to 5 cm, 1° to 15°); a held button keeps the arm moving until it is let go, faster with a larger step chosen. Home position, *Gripper straight down*, gripper, speed. *Position of the tool*: x, y, z, roll, pitch, yaw, live, seen from the robot base or from any workspace or frame, and as a ready `PoseObject(...)` or `JointsPosition(...)` line. A position can be saved on the robot under a name; a saved position has *Go there* and *Into the program*. *Record a program by moving the robot*: move the robot, add a step (move here, pick here, place here, gripper, wait), and *Make a program from these steps* writes the program into the editor. |
| **Table** | The table seen from above. Sheets, conveyors and parts are dragged onto it and moved with the mouse. See below. |
| **Program** | The editor, the program's output, the 3D view and a help box. See below. |
| **Real robot** | Teaches the same workspaces on a Ned2 and runs the same program there. See *From the simulator to the real robot*. |

### The robot in 3D

The picture is in the tabs *Robot* and *Program*. It shows the arm, the parts, sheets and conveyors where they
are in the simulation, about 30 times a second.

| With the mouse | What happens |
|---|---|
| drag the yellow ball or the gripper | the arm follows at the same height |
| drag an arrow (x, y, z) | the arm moves along this direction only |
| drag the violet ring | the gripper turns |
| drag empty space | look from another side (right button or Shift: shift the picture) |
| click the picture, then turn the wheel | nearer and further |

- A line from the gripper down to the table shows the place below it, and the height in millimetres.
- The arrows follow the frame chosen under *Position of the tool*: with `W1` chosen they point along the sheet.
- Beyond the arm's reach the ball turns red, and the arm goes as near as it can. The gripper is not moved into
  the table. It can still hit a belt or a part: then the arm stops, and *Clear the collision* is needed, as on the robot.
- The arm goes to the place where the mouse button was let go. While a program runs, the picture only shows.
- *Camera picture* shows what the camera on the wrist sees. A dashed outline on the table is a workspace that the
  robot believes to be somewhere else than the sheet.
- The view needs WebGL, which every current browser has. *Hide the 3D view* switches it off, separately for the two tabs.

### Lessons

A lesson puts a ring round the place to click and says in a sentence or two what to do there. It goes on by
itself when that was really done: the arm is where it should be, the marker is saved, the program ran to
its end. Every step can be skipped, and a lesson can be ended at any time. Lessons 1 to 4 bring their own
table and program; *Put my table and program back* returns to what was there before.

| Lesson | What is learned |
|---|---|
| 1 · First steps | move the arm with the buttons and in the picture, read a position, run a program and change it |
| 2 · Teach a workspace | touch the four markers of a sheet in the right order |
| 3 · Pick with the camera | write the two lines of a camera pick, bump the sheet, see the picks miss, teach again |
| 4 · Pick from the conveyor | clip the markers on, use the IR sensor, sort three parts by colour |
| 5 · Take your cell to the real robot | connect, put the sheet in place, teach it on the robot, run at low speed |

The lessons are the list `LESSONS` near the end of `ned2_panel.html`.

### The table from above

- **Add:** drag a sheet, a conveyor or a part from the left onto the table, or click it for the first free
  place. Up to 4 sheets, 2 conveyors and 12 parts.
- **Move and turn:** drag an object, or drag its round handle to turn it. Dragging snaps to 5 mm and 5°;
  with Alt held it does not. Arrow keys move by 5 mm (with Shift 1 mm), R turns by 15°, Delete removes,
  Ctrl+Z undoes. Parts on a sheet or a belt move along with it. Places where the object would stand in
  the robot or in another object are shown in red and refused, with the reason.
- **A click on an object** opens its card: exact x, y and turn; for a sheet *Look at it with the camera*,
  *Put a part on it*, teaching and *Bump*; for a conveyor run, stop and *Put the next part on it*; for a
  part *Move the gripper above it*. A click on the bare table gives the coordinates of that point.
  *Into the program* writes the position into the program.
- **The light ring** is where the gripper reaches the table while it points straight down.
- **Sheets and workspaces:** sheet 1 is the workspace `W1`, sheet 2 is `W2`, and so on. With *Teach the
  robot again when a sheet or conveyor is moved* ticked, the robot always knows where the sheets are. Without it the
  robot goes on believing the old place, drawn as a dashed outline, as on the real robot when nobody has
  shown it the four markers again.
- **Teach a workspace by touching:** *Touch the four markers* does what is done on the real robot. The
  gripper closes, the arm goes near marker 1, and the student moves the tip onto the middle of the marker
  and saves it, then markers 2 to 4. A close-up shows where the tip is. Marker 1 is the one that looks
  different; from there it goes round clockwise. At the end the panel says how many millimetres each marker
  was missed by. *Teach at once* does it without the arm.
- **Names:** a workspace can have any name, for example one per team (`team3_sheet`).
- **Two sheets in one picture:** the image processing takes any markers it finds, so with markers of two
  sheets in the picture it finds nothing or the wrong place. The program's output then says so. *Look at
  it with the camera* goes to a place where only that sheet is visible.
- **Layouts:** a table can be saved under a name and opened again (in `Documents/Ned2 programs/Table
  layouts`, one small text file each, which can be handed to somebody else). Five examples come with the
  simulator: one sheet, sheet and conveyor, two sheets, two conveyors, conveyor with markers. Reloading the world brings back
  the table the simulator started with, so save your own first.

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
| 1 to 9 | this part is put on sheet 1, at a random place (1–3 squares, 4–6 discs; red, green, blue; 7–9 if added) |
| 0 | all parts are taken off the sheets |
| G | the last part is put between the open jaws (gripper down at the table) |
| S | sheet 1 is pushed 6 to 12 mm, as if somebody bumped it; press again to put it back |
| B | the next part is put on the start of conveyor 1, if there is one |
| P | the control panel opens in the web browser |

The S key makes the fault from class: the robot still believes the sheet lies where it was
taught, so camera picks land beside the part.

The small picture in the top left corner is what the robot's camera sees.

## What is simulated

- All six joints with the Ned2's limits, speeds and accelerations; joint moves, pose moves,
  linear moves, `pick`, `place`, `shift_pose`, `move_relative`, saved poses, trajectories, frames.
- The gripper (Gripper 1). Parts are held by friction, not glued: a pick that is more than
  about 5 mm off along the jaws misses the part or lands on it.
- The camera and the vision sheets, saved as workspaces `W1`, `W2` and so on. The picture goes through
  Niryo's own image processing, so `vision_pick`, `detect_object` and
  `get_target_pose_from_cam` behave as on the robot, including "not found" when a marker is hidden.
- Collision detection: the arm stops when it hits the table or a part, the program gets a
  `NiryoRobotException`, and `clear_collision_detected()` is needed before the next move.
- The LED ring shows its colour. Digital and analog outputs are remembered; of the inputs
  only DI5 and DI4 are connected (the IR sensors of conveyor 1 and 2).
- One or two conveyor belts, each with an IR sensor, see below.

Not simulated: vacuum pump, electromagnet, sound, the CUSTOM button, NiryoStudio.
The program gets a clear error message for the first two.

## The conveyor belts and their IR sensors

Drag a conveyor onto the table in the panel's *Table* tab, open the layout *Sheet and conveyor*, or start
with `worlds/ned2_conveyor.wbt` (the conveyor start file). There the belt lies along the left side of the
table and carries parts towards the robot. `examples/conveyor.py` runs the belt until a part reaches the
sensor, stops it, picks the part and places it. `examples/two_conveyors.py` lifts parts from one belt to
the other.

- `set_conveyor()`, `run_conveyor()`, `stop_conveyor()`, `control_conveyor()` and `unset_conveyor()` work
  as in PyNiryo. The first `set_conveyor()` gives conveyor 1 (`ConveyorID.ID_1`), the second one
  conveyor 2. Unset both at the end: while both are active, every further `set_conveyor()` gives
  conveyor 2, because PyNiryo returns the last one.
- `get_conveyors_feedback()` fails in PyNiryo 1.3.0 itself, on the real robot too.
- The IR sensor of conveyor 1 is on **DI5**, wired like the conveyors in our lab: `PinState.HIGH` while
  the belt is empty, `PinState.LOW` while a part is in front of the sensor. Conveyor 2 uses **DI4**. That
  is this simulator's choice; check the wiring of a real second belt.
- Put parts on a belt with the key **B** (conveyor 1) or in the *Table* tab, where a belt can also be run
  and stopped by hand.
- **Camera picks from the belt:** *Clip the four markers on* puts four markers on the frame of the belt, two on
  each side of the IR sensor. The area between them is the workspace `C1` (conveyor 2: `C2`), and
  `vision_pick("C1")` picks from the height of the belt. The sensor can be slid along the belt; the
  markers go with it. `examples/conveyor_camera.py` with the layout *Conveyor with markers* sorts three parts
  by colour. On a real belt the markers are Niryo's clips; teach them in the same order, clockwise.
- A part that runs past the end of the belt falls off the table, as on the real one.
- **Assumed, not measured:** the belt's size, its speed (4 cm/s at speed 100), and the size and height of the
  marker clips, which were taken from photos. A part stops
  where the belt stopped; the real belt's short run-on after a stop is not modelled.

## From the simulator to the real robot

Build the cell and test the program here, then use the robot only for teaching and for the run. In the tab
*Real robot*:

1. **Connect.** Type the robot's IP address and click *Check the robot*. The panel reads the tool, the
   calibration, faults, and the workspaces and positions saved on the robot.
2. **Put the workspaces in place.** Every sheet and every belt with markers has a row. *Show marker* 1 to 4
   moves the robot's tip to 3 cm above the place the marker has in the simulator, so the sheet can be laid
   there. *Teach it on the robot* switches freedrive on; touch the four markers with the closed gripper or
   with Niryo's calibration pin and save each one. A workspace that exists on the robot can also be copied
   into the simulator.
3. **Run.** A list says what is still missing. The program is sent unchanged, at no more than the chosen
   speed (25 % to begin with), and the simulated arm can follow the real one. *Step by step* works too.

**Stop is not an emergency stop.** PyNiryo has no stop command. The program ends, but the robot finishes the
command it is in. To stop the arm at once, switch the robot off, and hold the arm because it sinks.

**Several teams, one robot.** The robot keeps all workspaces side by side.

- *Every team its own cell:* each team gives its workspace a name of its own (`team3_sheet`), teaches it at
  its first turn and marks the corners of the sheet with tape. At the next turn the sheet goes back on the
  tape, *Show marker* 1 and 3 tells whether it lies right, and the program can run.
- *One cell for all:* one person teaches the workspaces once. Every team clicks *Copy all into the
  simulator* and then works with the real measures.

The robot answers one program at a time. While one team is connected, another gets the message that the
robot does not answer.

**Not tested on a real robot.** All of this was tried against a second simulator that stood in for the robot.
With the calibration pin, the robot adds the length of the pin itself; that part only a real robot can show.

### Only follow a real robot

At the bottom of the same tab: the simulated arm shows the real arm's joint angles, read about 20 times a
second. While following, the simulator refuses moves.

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

Webots can run without a window (`webots --batch --no-rendering --minimize world.wbt`, as the browser start
files do). Two robots side by side on one computer were tried; a server was not.

## Files

| File | What |
|---|---|
| `worlds/ned2.wbt` | the scene: table, robot, sheet, six parts |
| `worlds/ned2_conveyor.wbt` | the same scene with a conveyor belt |
| `protos/Ned2.proto`, `protos/meshes/` | the robot model |
| `controllers/ned2_pyniryo/ned2_pyniryo.py` | answers the PyNiryo commands and moves the arm |
| `controllers/ned2_pyniryo/kinematics.py` | joint angles ↔ gripper position, timing of moves |
| `controllers/ned2_pyniryo/network.py` | reads PyNiryo's messages from the network |
| `controllers/ned2_pyniryo/panel.py` | the control panel's side in the controller |
| `controllers/ned2_pyniryo/run_program.py` | runs a program for the panel: reports the line that comes next, waits in step mode |
| `controllers/ned2_pyniryo/scene.py` | the objects on the table: adding, moving and removing them, what is too close to what, layouts |
| `controllers/ned2_pyniryo/conveyor.py` | a conveyor belt and its IR sensor |
| `controllers/ned2_pyniryo/mirror.py` | reads a real robot's joint angles, to follow it |
| `controllers/ned2_pyniryo/real_link.py`, `real_robot.py` | the tab *Real robot*: each task runs in a short program of its own that connects, does one thing and lets go |
| `plugins/robot_windows/ned2_panel/ned2_panel.html` | the control panel's web page |
| `plugins/robot_windows/ned2_panel/view3d/` | the 3D view: `view3d.js`, the robot model for it (`model.json`), the pictures on the table, and the library three.js |
| `tools/selftest.py` | checks an installation |
| `tools/make_proto.py`, `tools/make_world.py` | write the robot model and the scene; change numbers there, not in the generated files |
| `tools/make_view.py` | writes the files of the 3D view from the same numbers and 3D models |
| `tools/make_clip_markers.py` | draws the pictures on the marker clips |
| `windows/`, `start-*.command`, `.github/workflows/windows.yml` | start files, and the build of the Windows download |
| `controllers/ned2_pyniryo/niryo_vision/` | Niryo's image processing, unchanged |
| `examples/` | six short programs: fixed positions, sorting with the camera, from sheet to sheet, parts from a conveyor, the same with the camera, from conveyor to conveyor |
| `examples/layouts/` | the tables for them |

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

`plugins/robot_windows/ned2_panel/view3d/model.json` holds the same 3D models in another format. The two files
`three.module.min.js` and `three.core.min.js` beside it are three.js 0.181.2 (<https://threejs.org>), under the MIT
licence in `three-LICENSE.txt`.

Everything else was written for this project (2026), using the lengths, limits and command
names from `ned_ros` and PyNiryo. Because of the copied parts, the whole repository is under
the **GPL-3.0**; see `LICENSE`. It may be used, shared and changed as long as it stays under
that licence. PyNiryo is not included; students install it themselves. Webots is Apache-2.0.
