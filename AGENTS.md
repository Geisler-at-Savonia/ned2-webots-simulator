# AGENTS.md

Working notes for coding agents on this repository: what is not obvious from the code, and what cost
time to find out. How to install and use the simulator is in `README.md`; don't repeat it here.
If a change makes a line below wrong, fix the line in the same commit. Commit finished steps regularly.

**Who uses it:** mechanical engineering students with little or no programming experience, on their own
laptops, in a course that shares a few real Ned2. That decides most questions: one installer, no
administrator rights, works offline, plain words, and the same program file must run on the real robot.

## Layout

| Where | What |
|---|---|
| `controllers/ned2_pyniryo/ned2_pyniryo.py` | the controller: answers PyNiryo on port 40001, moves the arm |
| `controllers/ned2_pyniryo/commands.py` | every PyNiryo command that does not need Webots. The controller **and** the planned path are built on it, so both answer alike. A new command belongs here if it can |
| `controllers/ned2_pyniryo/plan.py`, `planner.py` | the planned path, see below |
| `controllers/ned2_pyniryo/tool.py` | the tools: Niryo's numbers, sizes, what they hold. `tools/make_tools.py` draws the ones Niryo publishes no model of |
| `controllers/ned2_pyniryo/sounds.py` | names and lengths of the robot's sounds, with tones of our own. Niryo's recordings (GPL-3.0, one of them 23 MB) are left out |
| `controllers/ned2_pyniryo/panel.py` | the page's side in the controller |
| `controllers/ned2_pyniryo/scene.py` | everything on the table. The texts of sheets, belts and parts are only here; `tools/make_world.py` uses them too |
| `plugins/robot_windows/ned2_panel/ned2_panel.html` | the whole page except the 3D view: one file, no library |
| `plugins/robot_windows/ned2_panel/view3d/` | the 3D view. `view3d.js` is ours. `model.json` and the pictures are **generated** by `tools/make_view.py`: run it after `make_proto.py` or after a change of `belt_shapes` in `scene.py`. three.js is a copy from npm, unchanged |
| `packaging/` | the installers, see *Downloads and installers* |
| `start-simulator.command`, `packaging/Start simulator.bat` | the only start file of each system; the icons made by the installers run them. Both find Webots (R2027a first, then any other) and set `NED2_BROWSER`, which tells the controller that Webots runs without its window; `--window` leaves it out |
| `examples/first_program.py` | the same lines as `EXAMPLE` in the page, which is what a new user finds in the editor. Keep both very short |
| `docs/` | the pictures in the README, taken from the page at 1360 × 800 |
| `protos/Ned2.proto`, `worlds/*.wbt` | **generated** by `tools/make_proto.py` and `tools/make_world.py`. Change the numbers there and run the tool, never the generated files |
| `protos/meshes/<link>_<look>.stl` | **generated** by `tools/make_meshes.py` from Niryo's coloured `.dae` files (not in the repository; the tool says where they are). One file per colour, because a mesh in Webots has one appearance |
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
- **Several pages can be open at once**, and every message goes to all of them. So what one page chose (its frame, the 3D
  view, the camera picture) must never be kept as one value in the controller: the pages say once a second what they
  need, and it runs out 3 s later. Kept as one value, a forgotten tab switched the other page's picture off every second.
- **Every order from the page carries a key** (`panel_key()`, `refuse()`). Webots' port listens on all network interfaces,
  sends `Access-Control-Allow-Origin: *` and does not look where a message comes from. Before the key, any web page open in
  the browser and anybody in the same Wi-Fi could run Python on the computer (tried, 2026-12-16). The simulator opens the
  page with `#key=…`, the page moves it to `localStorage` and out of the address. A page without a key asks, the simulator
  opens one that has it, and the first tab closes. Webots' own opening of the page ends that way once per browser.
  - **Never print the key or the address with it, and never send it to a page.** What the controller prints and sends goes to
    everybody connected to the port. Never put it below `plugins/robot_windows/` either.
  - Everything sent to the page can be read in the network: the robot's state, a program's output, an opened file.
  - Text from outside must not end the controller: `poll()` drops what is not a JSON object with the key.
- **Webots opens the page by itself** at the start when the world's `.wbproj` has `robotWindow: Ned2`. The controller
  opens one only in the mode without a window, and only if no page has answered after 6 s.
- **Without a window, Webots ends with its last page** (`poll()` in `panel.py`). A closing page says `bye`; if no page says hello
  within 8 s, Webots is ended. A page that only loads again is back by then. A browser that is quit as a whole loses the
  `bye` about every second time, so a minute without any hello ends Webots too. Except when the page said `asleep`: the
  browser freezes tabs that nobody looks at, and they come back. Only time in which the controller runs is counted, so a
  sleeping computer ends nothing. Before the first hello nothing is ended, so tests without a page are safe.
- When Webots ends this way, a table with other sheets, belts or parts than at the start is kept as the layout `Last table`.
- The tab closes itself 3 s after Webots quits. `window.close()` reaches only the page's own tab, and browsers allow it
  only for a tab without a history. Tried in Chrome with other tabs open.
- A world reload ends and restarts the controller; the page stays and connects again.
- **Lessons** are the list `LESSONS`. A step names elements of the page by selector, so a button that gets another
  name or place needs a look at `LESSONS`. A step is done when the thing really happened, not when a button was clicked.

- **The field `key` of a message is the page's access key.** A message that used it for something else (the tool's name)
  was refused without a word.
- In the page, `plan` is the table seen from above. The planned path is `ahead`.
- **Keep the page calm.** Something that only some programs need appears only for them (the CUSTOM button), and something
  that covers the picture has one box to switch it off (the planned path).

## The planned path and the cycle time

- The page sends the program, `planner.py` gives it to a waiting process, and `plan.py` runs it there **unchanged**, with a
  calculated robot behind PyNiryo's own client and a clock that only counts. An answer takes 0.1 to 0.6 s.
- **It runs a student's unfinished program without being asked**, so `guard()` refuses writing files, the network, other
  programs and windows, also when the program names a real robot's address. What is written in C does not pass there
  (`cv2.imwrite`): such functions are replaced by hand. Think of both when something new is allowed.
- It ends at `LONGEST`, `MOST` or `PATIENCE`, or where the program needs something nobody can know, and says why. The path
  up to there is shown.
- Times compared with a run: moves 4.9 s against 4.8, a pick and place 17.9 against 16.5, sorting with the camera 51.3 against
  51.5. The belt is the loosest (25.0 against 26.6).
- The page asks again only when something changed by more than a trembling last digit (`alike()`). The joints of a resting
  arm tremble; compared exactly, the table never came to rest and the plan was never asked for.
- **The cycle time is the simulation's time while a command is carried out, and the clock's between two commands**, so a slow
  computer does not make the robot look slow. `Step` and the real robot get none.
- Targets are dots, and only one has a name and axes: the cursor's line, the running step, or the dot under the mouse. With
  all names on, nothing else could be seen.

## The 3D view

- `view3d` messages carry the joint angles, the fingers, the parts' poses, the belts and the LED, up to 30 a second and
  only when something changed, at least once a second. `state` (10 a second) says which sheets and belts exist.
- Dragging: the page sends `drag` with the wished place in the base frame about 30 times a second, and `last: true` when
  the button is let go. `chase()` follows it with limited speed and acceleration. Without a message for 0.6 s the arm
  stops, so a closed tab stops it too. At the edge of the reach it slides along the edge, and it ends 0.25 s after it no
  longer gets nearer.
- The picture is drawn only when something changed. Call `draw()` after every change.
- **`picture()` waits for a fresh camera picture (0.13 s of simulated time)**, which is right for a program and wrong for
  the page: it held the simulation up five times a second. The page uses `picture_now()`.
- The browser keeps `view3d.js` and `model.json` too. `view_sum` in the controller is part of their address, and it is
  calculated **when the controller starts**: after a change reload the world.
- The sheet's white is deliberately a light grey in the code; with full white its print and the gripper's shadow vanish.

## The robot model

- **A pose is the tool tip's.** The tool's x axis points out of the flange. Gripper 1's tip is 85 mm along it, the vacuum
  pump's 45 mm (Niryo's `tools_definition.yaml`). Gripper straight down = roll 0, pitch 1.57.
- The calculation matches two NiryoStudio screenshots of a real Ned2 to 0.1 mm (with the pump's 45 mm). That is the only
  comparison with a real robot so far.
- **The camera is not where Niryo's URDF puts it.** The URDF says 29 mm from the gripper axis, tilted 10°; with that the
  gripper hid a marker. A side photo of a Ned2 gives about 42 mm and 13°, which the model uses. The picture is also
  turned a quarter turn against the URDF.
- **The colours stand in two places**, `LOOKS` in `make_proto.py` and `LOOK` in `view3d.js`, because the two pictures are lit
  differently: the same number gives two different blues. Both are set by eye after photos of a Ned2 (blue about 35, 105, 200).
- **Gripping is friction, not glue**, and needed two things. The contact of jaw and part is a little soft
  (`softCFM 0.001`): with a hard contact squares slipped 5–9 mm in a third of the picks. And after the jaws touch, one
  finger holds its place while the other presses, because the real jaws share one motor.
- **Cup and magnet hold by steering, not by a joint.** `carry()` gives the held part the speed that brings it to its place
  on the tool in the next step, so it still collides with other things, and is lost when something holds it back.
- The grippers' jaws move on an arc in the large and the adaptive gripper: the tips draw back as they open (`lift()`).
- **The sheet's middle is 28 cm in front of the base.** From the observation joints in Niryo's manual
  (`0.0, -0.13, -0.39, 0.1, -1.3, -0.10`) the camera sees all four markers only from 27 cm on. Where a real sheet lay was
  never written down.
- A pick more than about 5 mm off along the jaws misses the part or lands on it. The camera is 2 to 3 mm off on average.
- Straight down, roll and yaw describe the same turn. After a bump that tilted the arm by 5° the panel shows large roll and
  yaw although the jaws still point the same way. That is no fault.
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
- **The magnet and `grasp_with_tool()`:** PyNiryo sends that command without a pin, and the robot passes it on to
  `activate_electromagnet(pin_id)`, which needs one (`tools_ros_wrapper.py` in `ned_ros`). So it should fail on the robot,
  and with it `pick` and `vision_pick`. Read in the source, not tried. The simulator accepts it; the README says so.
- `set_conveyor()` returns the last belt while both are active; `get_conveyors_feedback()` fails in PyNiryo 1.3.0 itself.

## Webots

- **Windows:** Webots R2027a keeps `webotsw.exe` in `msys64\ucrt64\bin`, not in `mingw64\bin` as older versions and most
  guides say. It ran on a Windows PC without admin rights and without a firewall prompt.
- **Mac:** started from the Finder, Webots does not find Python. The start files put their Python first on the PATH.
- **Mac: `--minimize` sometimes has no effect**, and Webots' window stays on the screen. Everything works all the same. Seen
  on one Mac (macOS 27 with the window manager AeroSpace, which unhides hidden programs): 4 of about 35 starts, with `open`
  and as a child of the Terminal. GitHub's Macs (macOS 15, Apple and Intel) never showed it in 34 starts, so it may belong to
  that setup. Not fixed.
- **Mac: `open -j` (start hidden) cannot be used.** Webots then never becomes the active program and waits forever before it
  loads the world, as when it is a child of the Terminal: it holds port 1234, and the page never answers (GitHub's Macs,
  2026-12-18).
- **Mac: Webots has to be started with `open`.** As a child of the Terminal it never becomes the active program and waits
  forever before it loads the world, until somebody clicks its icon in the Dock (macOS 15 and 26). The app that the
  installer makes was never affected.
- Double-clicking a robot opens no robot window in R2027a: the double-click is connected to nothing in Webots' source.
- Webots serves only files below `plugins/robot_windows/`, and only with endings it knows (`.html .js .css .json .png .jpg
  .stl` work, `.bin` gives 404). The page cannot load `protos/` or `worlds/`.
- **macOS slows Webots down to about 0.23 of real time** when its window has been covered or minimised for some seconds
  (App Nap). Minimised on purpose is the same. `caffeinate` does not help and Webots has no option for it; the start file
  sets `NSAppSleepDisabled` for Webots. The page says "slow" below 70 %. A controller that keeps the time itself in
  `--mode=fast` is not slowed down either, but then nothing else may run in fast mode.
- Without a window (`--batch --minimize --no-rendering`) everything still works, the robot's camera included. `--batch` also
  leaves out the question about colours and usage data at Webots' first start; usage data is then not sent.
- `.bat` files need Windows line ends (`.gitattributes`), and `timeout` fails when there is no keyboard input: wait with `ping`.
- The snap package of Webots is of no use here: it may read neither the simulator's folder nor its Python.
- On Linux Webots starts with its own libraries in `LD_LIBRARY_PATH`, and a controller passes that on. Programs of the
  system started from there can load the wrong libraries. `panel.py` puts the value from before back
  (`WEBOTS_ORIGINAL_LD_LIBRARY_PATH`).

## Downloads and installers

- `.github/workflows/release.yml` builds everything, **installs it on GitHub's computers with the real installers** (four:
  Windows, Mac with Apple and with Intel processor, Ubuntu) and runs `packaging/try_it.py` there: start, self-test with a
  camera pick, first program, page open in a browser with its key, second start, browser ended. It does not test the page
  itself. On a Mac it also checks that Webots' window is not on the screen (`CGWindowListCopyWindowInfo` through
  `osascript`, which needs no permission). Run it with `gh workflow run release.yml` before a tag; a tag `v*` publishes
  only if all four passed. A failed system can be tried again with `gh run rerun <run> --failed`: once (2026-12-18) Webots
  did not answer on Linux, and the same job passed when run again.
- `packaging/release-notes.md` is the text of every release: its first line says what is new, change it for each one.
- **Windows:** `packaging/setup.iss` (Inno Setup). Webots' own setup is Inno Setup too and takes `/CURRENTUSER`: it then
  goes to `%LOCALAPPDATA%\Programs\Webots` and asks for no administrator. It notes its folder in the registry under
  `Uninstall\Webots_is1`, for the user or for the computer. An older Webots for all users stays. One for this user only is
  replaced: Webots' setup asks first, also when it runs silently (`MsgBox`), and ends if the answer is no.
- **Mac and Linux:** `packaging/install.sh`, run with `curl … | bash`. What `curl` downloads has no quarantine mark, so
  macOS opens it. Downloaded with a browser, unsigned programs are blocked until the user allows each one in the system
  settings, and neither Webots nor the simulator is signed by a registered developer. That is why there is no `.dmg`. The Python and PyNiryo inside come from
  `packaging/build.sh` (python-build-standalone).
- **Where Webots is looked for** stands in two start files and `setup.iss`. `install.sh` asks the start file
  (`--find-webots`). On Mac and Linux a Webots of another version is never
  touched: ours has the version in its folder's name.
- The sums of Webots' downloads stand in `install.sh` and `setup.iss`. Another version of Webots means: those, `NEEDED` in
  both start files, `#define Webots`, and the worlds' first line.
- On Linux Webots uses libraries of the system. The list in `install.sh` has one more than Webots' own (`libxcb-shape0`);
  without it Qt says only that no platform plugin could be started.
- The start files run Python with `PYTHONDONTWRITEBYTECODE`, so the downloads bring their `.pyc` files, made with
  `--invalidation-mode unchecked-hash`: unpacking changes the files' dates.
- The very first start on a new Mac can take a minute or more, until macOS has looked through the new files.

## Testing

- **Use a copy with ports of its own, never 40001 and 1234.** The person at the computer may have the simulator open: a second
  one on port 40001 stops with "already in use", and a test on 1234 then moves the robot in *their* simulator. Check with
  `lsof` that nobody listens on your ports. In the copy's world: `Ned2 { controllerArgs [ "--port" "40002" ] }`, Webots with
  `--port=1240`; in a test program `pyniryo.api.tcp_client.TCP_PORT = 40002` before connecting. `NED2_PROGRAMS` names another
  programs folder, `BROWSER` another program in place of the web browser.
- `python tools/selftest.py [port]` also plans a path and compares it with the table.
- A test that speaks to the page's port needs the key from `~/.ned2-simulator-key`. To open the page in a steered Chrome
  (`--headless=new --remote-debugging-port`), write the `#` of `#key=` as `%23` in `/json/new?…`. With a file named in
  `BROWSER` that only logs its arguments, no tab opens on the user's screen.
- `python tools/check_panel.py` says whether a page with the key is connected. The Windows build uses it to see that the
  browser there opened the page and got its key.
- `python tools/check_page.py` finds syntax errors in the page's script. One double name leaves the whole page dead.
- **Run several copies side by side with `--mode=fast`**: 20 camera picks took 19 s, a queue at real speed over 15 min.
  Programs that wait by the wall clock or stop a belt need `--mode=realtime`: in fast mode the belt runs on while the stop
  command is on its way, and parts fall off its end (3 of 23 camera picks from the belt, 0 of 18 at normal speed).
- `--batch --stdout --stderr` shows the controller's output and suppresses dialogs.
- A second copy on another port stands in for a real robot: type `127.0.0.1:40003` in the *Real robot* tab.
- **Delete the line `robotWindow: Ned2` from the copy's `.wbproj` files**, or every start opens a tab in the user's browser,
  and that tab takes part in the test.
- Quote folder names in test scripts and stop when `cd` fails: a script that went on in the wrong folder once edited the
  worlds of the repository itself.
- What the 3D view shows can be read from its canvas only in the same animation frame (`requestAnimationFrame`, then
  `toDataURL`).
- A hidden browser tab slows its timers down to one a second, then one a minute: what looks like a stuck lesson in an
  automated test may be only that.

## Not checked yet

A real Ned2 (everything in *Real robot*, following, the conveyor's sizes) · the page on Windows by eye since v0.4, and there
the 3D view · the installers by a person on a fresh computer (what Windows and macOS ask, how long it takes) · Linux other
than Ubuntu · Firefox, Safari · a laptop with weak graphics · students.

## Licence

The 3D models, the sheet's picture and `niryo_vision/` come from Niryo's `ned_ros` v5.9.0 (GPL-3.0), so the whole
repository is GPL-3.0 and can't be relicensed. Don't add code with a licence that is not compatible with it.
three.js in `view3d/` is MIT, which is compatible; keep its licence file beside it.
