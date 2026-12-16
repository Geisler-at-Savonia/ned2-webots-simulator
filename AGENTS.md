# AGENTS.md

Working notes for coding agents on this repository: what is not obvious from the code, and what cost
time to find out. How to install and use the simulator is in `README.md`; don't repeat it here.
If a change makes a line below wrong, fix the line in the same commit. Commit finished steps regularly.

**Who uses it:** mechanical engineering students with little or no programming experience, on their own
laptops, in a course that shares a few real Ned2. That decides most questions: no installation beyond
Webots, works offline, plain words, and the same program file must run on the real robot.

## Layout

| Where | What |
|---|---|
| `controllers/ned2_pyniryo/ned2_pyniryo.py` | the controller: answers PyNiryo on port 40001, moves the arm |
| `controllers/ned2_pyniryo/panel.py` | the page's side in the controller |
| `controllers/ned2_pyniryo/scene.py` | everything on the table. The texts of sheets, belts and parts are only here; `tools/make_world.py` uses them too |
| `plugins/robot_windows/ned2_panel/ned2_panel.html` | the whole page except the 3D view: one file, no library |
| `protos/Ned2.proto`, `worlds/*.wbt` | **generated** by `tools/make_proto.py` and `tools/make_world.py`. Change the numbers there and run the tool, never the generated files |
| `controllers/ned2_pyniryo/niryo_vision/` | Niryo's image processing, unchanged. Don't edit it |
| `worlds/.*.wbproj` | window sizes, written by Webots on every start. Don't commit them |

## The page and the controller

- Both sides send JSON packed as base64, because Webots' own browser script strips every backslash.
  `{do: …}` goes to the controller, `{kind: …}` comes back.
- **The page may only speak when it has just heard the controller.** Webots R2027a dies with a segmentation
  fault when a robot-window message arrives while no world is loaded, and an open tab sent one a second.
  The controller sends a sign of life twice a second; the page answers that.
- **The controller is silent while it calculates** (up to 2.7 s for a camera position). Clicks made meanwhile wait in
  `waiting` and are sent afterwards; `hello` and everything that is held or dragged is never kept.
- **Browsers keep the page for an hour** (Webots' cache header). The controller sends a sum over the page, and a page
  with another sum loads itself again, once.
- `poll()` runs in every simulation step, also while the arm moves; `work()` runs between commands. A message that must
  act during a move (stop, release, drag) belongs into `poll()`.
- The tab closes itself 3 s after Webots quits. `window.close()` reaches only the page's own tab, and browsers allow it
  only for a tab without a history. Tried in Chrome with other tabs open.
- A world reload ends and restarts the controller; the page stays and connects again.
- **Lessons** are the list `LESSONS`. A step names elements of the page by selector, so a button that gets another
  name or place needs a look at `LESSONS`. A step is done when the thing really happened, not when a button was clicked.

## The robot model

- **A pose is the tool tip's.** The tool's x axis points out of the flange. Gripper 1's tip is 85 mm along it, the vacuum
  pump's 45 mm (Niryo's `tools_definition.yaml`). Gripper straight down = roll 0, pitch 1.57.
- The calculation matches two NiryoStudio screenshots of a real Ned2 to 0.1 mm (with the pump's 45 mm). That is the only
  comparison with a real robot so far.
- **The camera is not where Niryo's URDF puts it.** The URDF says 29 mm from the gripper axis, tilted 10°; with that the
  gripper hid a marker. A side photo of a Ned2 gives about 42 mm and 13°, which the model uses. The picture is also
  turned a quarter turn against the URDF.
- **Gripping is friction, not glue**, and needed two things. The contact of jaw and part is a little soft
  (`softCFM 0.001`): with a hard contact squares slipped 5–9 mm in a third of the picks. And after the jaws touch, one
  finger holds its place while the other presses, because the real jaws share one motor.
- Belt, clip and part sizes, the belt's speed and its sensor's place are **assumed from photos, not measured**.

## PyNiryo and the real robot (read in Niryo's sources)

- Port 40001 serves **one program at a time**. A second one gets no answer, not an error. So every task of the *Real robot*
  tab connects, does one thing and lets go (`real_robot.py`).
- **There is no stop command.** Ending the program leaves the robot finishing the command it is in. Never call the
  panel's Stop an emergency stop.
- Joint angles can be followed beside a running program over Modbus (port 5020): input registers 50–61 as floats, in
  older software 0–5 in milliradians. Tried against a stand-in server only.
- Freedrive is `set_learning_mode(True)`. Workspace names have at most 30 characters, and the robot refuses to save over
  an existing name.
- With the calibration pin the robot's tool is `NONE` and `save_workspace_from_robot_poses` adds the pin's length itself.
  With the closed gripper it is `save_workspace_from_points`.
- **Two sheets in one picture confuse Niryo's image processing, on the robot too**: it takes any markers it finds. One
  foreign marker is enough for "nothing found". "Nothing found" also comes when a marker is hidden.
- The order of the markers is clockwise seen from above, starting at the odd one (white centre).
- `set_conveyor()` returns the last belt while both are active; `get_conveyors_feedback()` fails in PyNiryo 1.3.0 itself.

## Webots

- **Windows:** Webots R2027a keeps `webotsw.exe` in `msys64\ucrt64\bin`, not in `mingw64\bin` as older versions and most
  guides say. It ran on a Windows PC without admin rights and without a firewall prompt.
- **Mac:** started from the Finder, Webots does not find Python. The start files put their Python first on the PATH.
- Double-clicking a robot opens no robot window in R2027a: the double-click is connected to nothing in Webots' source.
- Webots serves every file below `plugins/robot_windows/` and nothing else of the project, so the page cannot
  load `protos/` or `worlds/`.
- The release zip is built by `.github/workflows/windows.yml`; a tag `v*` publishes it. The workflow runs
  `tools/selftest.py` with software rendering. It does not test the page.

## Testing

- **Use a copy with ports of its own**; somebody may have the simulator open, and a second one on port 40001 stops with
  "already in use". In the copy's world: `Ned2 { controllerArgs [ "--port" "40002" ] }`, Webots with `--port=1240`; in a
  test program `pyniryo.api.tcp_client.TCP_PORT = 40002` before connecting. `NED2_PROGRAMS` names another programs folder.
- **Run several copies side by side with `--mode=fast`**: 20 camera picks took 19 s, a queue at real speed over 15 min.
  Only programs that wait by the wall clock need `--mode=realtime`.
- `--batch --stdout --stderr` shows the controller's output and suppresses dialogs.
- A second copy on another port stands in for a real robot: type `127.0.0.1:40003` in the *Real robot* tab.
- A hidden browser tab slows its timers down to one a second, then one a minute: what looks like a stuck lesson in an
  automated test may be only that.

## Not checked yet

A real Ned2 (everything in *Real robot*, following, the conveyor's sizes) · the page on Windows since v0.4 · Edge, Firefox,
Safari · students.

## Licence

The 3D models, the sheet's picture and `niryo_vision/` come from Niryo's `ned_ros` v5.9.0 (GPL-3.0), so the whole
repository is GPL-3.0 and can't be relicensed. Don't add code with a licence that is not compatible with it.
