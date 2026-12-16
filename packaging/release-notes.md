**Windows:** download and run `ned2-simulator-windows-setup.exe`. Windows may say that it protected your computer, because the setup is not signed: click *More info*, then *Run anyway*.

**Mac and Linux:** open a terminal, paste this line and press Enter:

```
curl -fsSL https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest/download/install.sh | bash
```

Both install for the current user only, without an administrator. They look whether Webots R2027a is already there and download it if not. The same again later installs the newest version; programs and table layouts stay.

`ned2-simulator-windows.zip` is the version without a setup: unzip it, install Webots R2027a yourself, double-click *Start simulator.bat*. The `.tar.gz` files are what `install.sh` downloads.
