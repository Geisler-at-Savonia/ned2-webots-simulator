# Ned2 simulator for PyNiryo

A simulated [Niryo Ned2](https://niryo.com), the small six-axis robot arm used in teaching, with exchangeable
tools, camera and conveyor belts. It understands the same commands as the real robot: a Python program written with Niryo's
library [PyNiryo](https://github.com/NiryoRobotics/pyniryo) runs on the simulator and on a Ned2, and only the IP
address changes.

It was made for students who have never programmed before. They work in a control panel in the web browser: move the
arm, lay out the table, write a program with help and suggestions, run it step by step. Guided lessons show the
first steps. The physics and the camera picture are calculated by [Webots](https://cyberbotics.com), an open-source
robot simulator that runs in the background.

![The control panel: the robot in 3D, and the buttons that move it](docs/robot.png)

## Install and start

> **Not in the download yet:** the latest release is version 0.7. The planned path, the cycle time, the CUSTOM button, the
> sounds and the other tools described below come with the next one.

The installers work for the current user only, so no administrator rights are needed. They bring their own Python with
PyNiryo, and they look whether Webots R2027a is already on the computer. Only if it is not, they download it. Another
version of Webots stays as it is, with one exception: on Windows, an older one that was installed for this user only has to
be replaced, and Webots' setup asks before it does that. The computer needs about 2 GB of free space and an internet connection for the
installation, not afterwards.

**Windows 10 and 11**

1. Download **`ned2-simulator-windows-setup.exe`** from the
   [latest release](https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest) and run it. Windows may
   say that it protected your computer, because the setup is not signed: click *More info*, then *Run anyway*.
2. Start **Ned2 simulator** from the desktop or the Start menu.

Without this setup: install Webots R2027a from its
[release page](https://github.com/cyberbotics/webots/releases/tag/R2027a), unzip `ned2-simulator-windows.zip` from the
latest release and double-click **Start simulator.bat** in it.

**Mac and Linux**

1. Open the program *Terminal*, paste this line and press Enter:

   ```bash
   curl -fsSL https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest/download/install.sh | bash
   ```

   ([`install.sh`](packaging/install.sh) can be read first. On a Mac this way avoids the block on programs that are not
   registered with Apple.)
2. The simulator starts by itself the first time. A Mac may ask whether it may use the folder *Documents*: click *Allow*,
   because your programs are kept there. Later, start **Ned2 simulator** with Spotlight or from the folder
   *Applications* in your home folder (Mac), or from the list of applications (Linux).

On Linux, Webots may need libraries that the system does not have. The installer then shows the line that installs them;
that one line does need an administrator. Webots runs only on computers with an Intel or AMD processor there.

Without this script, on a **Mac**:

1. Download `webots-R2027a.dmg` from Webots' [release page](https://github.com/cyberbotics/webots/releases/tag/R2027a),
   open it and drag *Webots* into the folder *Applications*.
2. Download the simulator from the [latest release](https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest):
   `ned2-simulator-mac-arm64.tar.gz` for a Mac with an Apple processor (M1 or newer), `ned2-simulator-mac-intel.tar.gz`
   for one with an Intel processor (*Apple menu → About This Mac* says which it is). A double-click unpacks it into the
   folder `ned2-simulator`.
3. Neither is registered with Apple, so the Mac blocks both after a download with the browser. This line in the Terminal
   lifts the block for these two only:

   ```bash
   xattr -dr com.apple.quarantine /Applications/Webots.app ~/Downloads/ned2-simulator
   ```

4. The folder can now be moved to any place. Double-click **start-simulator.command** in it to start. If the control
   panel has not opened after a minute, click *Webots* in the Dock once (needed on some Macs with version 0.7).

Without this script, on **Linux** (Ubuntu, Debian and their relatives):

1. Download `webots_2027a_amd64.deb` from Webots' [release page](https://github.com/cyberbotics/webots/releases/tag/R2027a)
   and install it. Use this file and not the *snap* package, which may not read the simulator's folder:

   ```bash
   sudo apt install ~/Downloads/webots_2027a_amd64.deb libxcb-shape0
   ```

   Without an administrator, unpack `webots-R2027a-x86-64.tar.bz2` in your home folder instead.
2. Download `ned2-simulator-linux.tar.gz` from the
   [latest release](https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest) and unpack it where it
   shall stay, for example in your home folder:

   ```bash
   tar xzf ~/Downloads/ned2-simulator-linux.tar.gz -C ~
   ```

3. Start it:

   ```bash
   bash ~/ned2-simulator/start-simulator.command
   ```

To remove a simulator that was installed this way, delete its folder and the file `.ned2-simulator-key` in your home folder.

**A newer version** is installed the same way, over the old one. Programs and table layouts are kept in the folder
*Ned2 programs* in *Documents* and stay.

**To remove it:** on Windows in *Settings → Apps*; on Mac and Linux run the same line with `| bash -s -- --remove` at its
end. Webots is a program of its own and is removed separately.

### Starting and ending

After some seconds the control panel opens in the web browser.

**To end the simulator,** close the panel's browser tab. Webots ends with it a few seconds later. If you changed the
sheets or conveyors on the table, the table is kept as the layout *Last table*.

**Something does not work?** Start the simulator and run `tools/selftest.py`. It moves the arm, picks a part with the
camera and prints `OK` or what failed. On Windows, open *Python for Ned2 programs* from the Start menu and type
`python tools\selftest.py`. On a Mac, type in the Terminal:
`cd ~/Library/Application\ Support/Ned2\ simulator && python/bin/python3 tools/selftest.py`; on Linux the folder is
`~/.local/share/ned2-simulator`.

## The first program

Click the tab *Program*, then *Run*:

```python
from pyniryo import *

robot = NiryoRobot("127.0.0.1")

robot.move(PoseObject(0.25, 0.10, 0.20, 0.0, 1.57, 0.0))
robot.move_to_home_pose()

robot.close_connection()
```

- `127.0.0.1` is the address of the simulator. The real robot has `169.254.200.200` when it is connected by cable and
  `10.10.10.10` in its own Wi-Fi.
- `PoseObject` is a position of the tool: x, y and z in metres, then roll, pitch and yaw in radians. x points forward
  from the robot, y to its left, z up. With pitch 1.57 the gripper points straight down.

The simulator also answers programs that are started from any other editor or terminal on the same computer. More
programs are in [`examples`](examples): picking a part from a fixed position, sorting by colour with the camera, and
picking from a conveyor belt.

## The control panel

### Lessons

The button *Lessons* opens five guided lessons. A ring shows where to click, and a lesson goes on by itself when the
step was really done. Every step can be skipped.

| Lesson | What is learned |
|---|---|
| 1 · First steps | move the arm, read a position, run a program and change it |
| 2 · Teach a workspace | show the robot where a sheet lies, by touching its four markers |
| 3 · Pick with the camera | write a camera pick, then see what happens when somebody bumps the sheet |
| 4 · Pick from the conveyor | stop the belt with the IR sensor and sort parts by colour |
| 5 · Take your cell to the real robot | connect, teach the sheet on the robot, run at low speed |

### Robot: move the arm

**In the picture**

| With the mouse | What happens |
|---|---|
| drag the yellow ball or the gripper | the arm follows at the same height |
| drag an arrow (x, y, z) | the arm moves along this direction only |
| drag the violet ring | the gripper turns |
| drag empty space | look from another side (right button or Shift: shift the picture) |
| click the picture, then turn the wheel | nearer and further |

Beyond the arm's reach the ball turns red, and the arm goes as near as it can. If the arm hits something it stops, and
*Clear the collision* has to be clicked before it moves again. *Camera* shows what the camera on the wrist sees.

**With the buttons,** the tool moves along x, y and z or turns, and each joint moves by itself. A click is one step; a
held button keeps the arm moving.

**The tool** on the arm can be changed: three grippers, the vacuum cup and the electromagnet. After `update_tool()`,
programs use the same commands for grippers and cup (`grasp_with_tool`, `pick`, `vision_pick`). The magnet has a few
rules of its own, see [below](#what-is-simulated).

**Positions** are shown live, also as a finished line for a program. They can be saved under a name, seen from the robot
base or from a sheet. With the mouse on a saved name, the picture shows where it is. *Record a program by moving the robot* collects moves, picks and places and writes the program.

### Table: lay out the cell

![The table from above](docs/table.png)

Drag sheets, conveyors and parts onto the table, move them, and turn them by the round handle. Dragging snaps to 5 mm
and 5°, with Alt held it does not. Arrow keys move the chosen object, R turns it, Delete removes it, Ctrl+Z undoes. The
light ring shows where the gripper reaches the table while it points straight down.

A click on an object opens its card with the exact position and what can be done with it. A table can be saved as a
*layout* and opened again; some examples come with the simulator.

**Sheets and workspaces.** The camera measures inside a sheet with four markers. For that, the robot must have been
shown where the markers are. Niryo calls a sheet that was taught this way a *workspace*. Here the sheets have the names
`W1`, `W2` and so on, and other names can be given.

- As long as *Teach the robot again when a sheet or conveyor is moved* is ticked, the robot always knows where the
  sheets are.
- *Touch the four markers* does it as on the real robot: the student moves the tip of the gripper onto each marker, and
  the panel then says how many millimetres each one was missed by.
- *Bump* moves the sheet by 6 to 12 mm without telling the robot, as happens easily on a real table. The camera picks
  then land beside the parts until the workspace is taught again.
- The camera must see all four markers of one sheet, and no marker of another sheet. *Look at it with the camera* goes to
  such a place.

### Program: write and run

![The program editor](docs/program.png)

- **Suggestions:** after `robot.` the editor lists the commands, inside the brackets the possible values, and inside
  quotes the names of the workspaces and saved positions. Ctrl+Space opens the list.
- **Help:** the box beside the editor explains the command at the cursor and each of its values.
- **Before a run,** misspelled commands are underlined, and positions the arm cannot reach get a yellow line number.
- **Planned path:** thin lines in the picture show where the program will move the arm, and about how long it takes. The
  target of the line at the cursor is marked with its name and its axes. A click on another dot goes to its line. The
  box *Planned path* above the picture switches the lines off.
- **Cycle time:** after a run the output says how long the robot worked, divided into arm, gripper, camera and waiting.
- **Step** runs one line at a time and shows the values of the variables. *Run on* runs the rest.
- **When a program stops with an error,** the line is marked, and one or two sentences say what the error means and what
  to try.
- **CUSTOM button:** it appears beside *Stop* when the program asks for it with `get_custom_button_state()`. Hold it down
  as on the robot.
- **Sound:** `play_sound()` and `say()` are heard through the computer. The names and lengths of the sounds are those of
  the robot, the tones are not, and the voice is the one of the computer.
- **Keys:** Ctrl+Enter runs, Ctrl+S saves (Mac: Cmd).

Programs are saved in `Documents/Ned2 programs`, layouts in `Table layouts` below it. The environment variable
`NED2_PROGRAMS` names another folder.

### Real robot: run it on a Ned2

> **This part has not been tried on a real Ned2 yet**, only with a second simulator in the robot's place. Start at low
> speed with a clear table.

1. **Connect:** enter the robot's IP address. The panel reads its tool, its calibration, faults and saved workspaces.
2. **Put the workspaces in place:** *Show marker* moves the tip of the real robot to where a marker lies in the
   simulator, so the sheet can be laid there. *Teach it on the robot* leads through touching the four markers by hand. A
   workspace that the robot knows already can be copied into the simulator.
3. **Run:** the program is sent unchanged, at no more than the chosen speed. The simulated arm can follow the real one.

**Stop is not an emergency stop.** It ends the program, but the robot finishes the command it is in. To stop the arm at
once, switch the robot off, and hold the arm because it sinks.

**Several groups can share one robot.** Each group prepares its cell in the simulator and gives its workspace a name of
its own, such as `group3_sheet`. The robot keeps all workspaces, so a group only has to lay its sheet back in the same
place. The robot answers one program at a time.

## What is simulated

| | |
|---|---|
| **Arm** | six joints with the limits, speeds and accelerations of the Ned2; joint moves, pose moves, linear moves, trajectories, frames, saved poses, collision detection |
| **Tools** | *Gripper 1* (standard), *Gripper 2* (large), *Gripper 3* (adaptive), vacuum cup, electromagnet. Grippers hold parts by friction, so a pick that is 5 mm off along the jaws can miss. Cup and magnet have to touch the top of a part, here 12 mm above the sheet: `vision_pick("W1", height_offset=0.012)` |
| **Camera** | a camera on the wrist. The picture goes through Niryo's own image processing, so `vision_pick`, `detect_object` and the like behave as on the robot, also when a marker is hidden |
| **Conveyors** | up to two, each with an IR sensor |
| **Inputs and outputs** | the IR sensors are on DI5 (conveyor 1) and DI4 (conveyor 2); outputs are remembered; the LED ring shows its colour |
| **CUSTOM button, sound** | in the control panel, see above |
| **Not simulated** | NiryoStudio, trajectories recorded by hand, sounds of your own |

**Differences from a real Ned2**

- The simulated arm goes exactly where it is told, and the camera finds a part to within 2 to 4 mm. A real robot is less
  exact in both.
- A position out of reach is refused at once, with the reason.
- The sizes of belt, marker clips and parts, the speed of the belt (4 cm/s at speed 100) and the place of the camera were
  estimated from photos. A belt stops at once, without running on.
- Niryo publishes a 3D model of the standard gripper only. The other tools were drawn after its data sheets and photos.
- The magnet holds every part. A real one holds only parts with iron in them. A program first has to call
  `setup_electromagnet(PinID.DO4)`. For a real robot, use `activate_electromagnet(PinID.DO4)` and
  `deactivate_electromagnet(PinID.DO4)`: judging by Niryo's source code, `grasp_with_tool()`, `pick()` and `vision_pick()`
  fail there with the magnet. In the simulator they work.
- The planned path is calculated, not simulated: nothing is ever in the way, the camera is exact, and the CUSTOM button
  counts as pressed every 2 seconds. It ends where the program waits for something nobody can know, such as typed text.

### Conveyors

`set_conveyor()`, `run_conveyor()`, `stop_conveyor()`, `control_conveyor()` and `unset_conveyor()` work as in PyNiryo.

- An IR sensor gives `PinState.HIGH` while the belt is empty and `PinState.LOW` while a part is in front of it.
- The first `set_conveyor()` gives conveyor 1, the second one conveyor 2. Call `unset_conveyor()` for both at the end.
- For camera picks from the belt, *Clip the four markers on* puts four markers on its frame. The area between them is the
  workspace `C1` (conveyor 2: `C2`).
- `get_conveyors_feedback()` fails in PyNiryo 1.3.0 itself, on the real robot too.

## For advanced users

**Where the simulator is installed:** `%LOCALAPPDATA%\Programs\Ned2 simulator` (Windows),
`~/Library/Application Support/Ned2 simulator` (Mac), `~/.local/share/ned2-simulator` (Linux).

**Webots' own window:** in that folder, start the simulator with `--window`: `"Start simulator.bat" --window` on Windows,
`bash start-simulator.command --window` on Mac and Linux. The name of another world from the folder `worlds` can follow. The
control panel opens with a right-click on the robot and *Show Robot Window*, or with P after a click into the 3D view.
With P, some other keys work there too: 1 to 9 put a part on the sheet, 0 clears it, G puts a part between the jaws, S
bumps the sheet, B puts a part on the belt.

**Your own Python:** `pip install pyniryo`, then open `worlds/ned2.wbt` in Webots. If the console says that Python was not
found, enter its full path in Webots' preferences under *General → Python command*.

**A second robot on the same computer** needs a port of its own. Copy the world, change the end of the copy to

```
Ned2 {
  controllerArgs [ "--port" "40002" ]
}
```

and set the port in the program before connecting:

```python
import pyniryo.api.tcp_client as tcp_client
tcp_client.TCP_PORT = 40002
```

**Programs from other computers** are refused unless `"--everyone"` stands in `controllerArgs`. PyNiryo has no password, so
do this only in a network you trust.

**Who can control the simulator:** Webots makes the control panel's page available to the whole network, and the page can
run Python programs. So the simulator carries out only what comes with its key. It opens the page in your browser with
this key, and keeps it in the file `.ned2-simulator-key` in your home folder; don't pass that file on. Others in the same
network could still watch what the page shows.

**Mac:** the start file changes one setting, for Webots only. Without it macOS slows the simulation down when another
window covers Webots. `defaults delete com.cyberbotics.webots NSAppSleepDisabled` takes it back.

## Changing the simulator

Clone the repository and run `bash start-simulator.command` in it (Mac and Linux). It finds Webots, makes a Python
environment with PyNiryo in the folder `.venv` and starts the simulator from the clone. On Windows, install PyNiryo and
Webots and open `worlds\ned2.wbt`.

| Folder | What |
|---|---|
| `controllers/ned2_pyniryo/` | the Python program behind the robot: answers PyNiryo, moves the arm, talks to the panel |
| `plugins/robot_windows/ned2_panel/` | the control panel: one HTML file, and `view3d` for the 3D picture. The lessons are the list `LESSONS` in the HTML file |
| `protos/`, `worlds/` | the robot model and the scenes for Webots. Most of both is written by the programs in `tools/` |
| `examples/` | programs and table layouts |
| `start-simulator.command`, `packaging/`, `.github/` | the start files, the installers, and the build that makes and tests them |

[`AGENTS.md`](AGENTS.md) has the technical notes: how the parts work together, what is peculiar about Webots and PyNiryo,
and how to test a change. Faults and ideas are welcome as *Issues*.

## Licence and credits

Made at Savonia University of Applied Sciences, Finland. This is an independent project, **not made, supported or endorsed
by Niryo**. "Niryo" and "Ned2" are names of Niryo SAS and only say which robot is simulated.

The repository is under the **GPL-3.0** (see [`LICENSE`](LICENSE)), because it contains parts of Niryo's
[`ned_ros`](https://github.com/NiryoRobotics/ned_ros) v5.9.0 (GPL-3.0, copyright Niryo):

- `protos/meshes/*.stl`, the 3D models: the links are Niryo's coloured models, split into one file per colour;
  `view3d/model.json` holds the same models in another format
- `workspace_1.jpg` in `worlds/textures/` and `view3d/`, the vision sheet, cropped and resized
- `controllers/ned2_pyniryo/niryo_vision/*.py`, the image processing, unchanged except for the added `__init__.py`

The arm's lengths and limits and the names of the commands were taken from `ned_ros` and PyNiryo. The 3D picture uses
[three.js](https://threejs.org) 0.181.2 (MIT licence, see `view3d/three-LICENSE.txt`). Webots and PyNiryo are not part of
this repository; the downloads contain Python and PyNiryo with their own licences.
