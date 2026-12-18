**New in v0.8:** the Program tab shows the planned path in the 3D view before a program runs, and the cycle time after every run. Other tools can be put on the arm in the Robot tab: large and adaptive gripper, vacuum cup, electromagnet. The control panel has the robot's CUSTOM button and plays its sounds (`play_sound`, `say`). On a Mac, the manual way (without the installer) no longer waits for a click in the Dock.

**Windows:** download and run `ned2-simulator-windows-setup.exe`. Windows may say that it protected your computer, because the setup is not signed: click *More info*, then *Run anyway*.

**Mac and Linux:** open a terminal, paste this line and press Enter:

```
curl -fsSL https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest/download/install.sh | bash
```

Both install for the current user only, without an administrator. They look whether Webots R2027a is already there and download it if not. The same again later installs the newest version; programs and table layouts stay.

`ned2-simulator-windows.zip` is the version without a setup: unzip it, install Webots R2027a yourself, double-click *Start simulator.bat*. The `.tar.gz` files are what `install.sh` downloads.
