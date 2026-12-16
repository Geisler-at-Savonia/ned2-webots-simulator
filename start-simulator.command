#!/bin/bash
# Mac and Linux: starts the simulated Ned2. Double-click it on a Mac; on Linux: bash start-simulator.command
# Webots runs without its window, and the control panel opens in the browser. Closing that tab ends Webots.
# Words after it:  --window  with Webots' own window;  ned2_conveyor.wbt  another world from the folder worlds.
# The first start makes a Python environment with PyNiryo in the folder .venv (needs the internet once).
cd "$(dirname "$0")" || exit 1
if [ ! -x .venv/bin/python3 ]; then
  echo "First start: installing PyNiryo into this folder. This takes about a minute."
  python3 -m venv .venv && .venv/bin/python3 -m pip install --quiet --upgrade pip && .venv/bin/python3 -m pip install --quiet pyniryo
  if ! .venv/bin/python3 -c "import pyniryo, cv2" 2>/dev/null; then
    rm -rf .venv
    echo "That did not work. Is Python 3 installed, and is this computer online?"
    read -r -p "Press Enter to close."
    exit 1
  fi
fi
export PATH="$PWD/.venv/bin:$PATH" PYTHONDONTWRITEBYTECODE=1
WEBOTS="/Applications/Webots.app/Contents/MacOS/webots"
[ -x "$WEBOTS" ] || WEBOTS="$(command -v webots)"
if [ -z "$WEBOTS" ] || [ ! -x "$WEBOTS" ]; then
  echo "Webots was not found. Install Webots R2027a from https://github.com/cyberbotics/webots/releases"
  read -r -p "Press Enter to close."
  exit 1
fi
# macOS slows a program down to a quarter when its window is covered, for example by the browser. This switches that off, for Webots only.
[ "$(uname)" = Darwin ] && defaults write com.cyberbotics.webots NSAppSleepDisabled -bool YES
WORLD=ned2.wbt WINDOW=
for word in "$@"; do
  if [ "$word" = --window ]; then WINDOW=1; else WORLD="$word"; fi
done
if [ -n "$WINDOW" ]; then
  nohup "$WEBOTS" "$PWD/worlds/$WORLD" >/dev/null 2>&1 &
  echo "Webots is starting. You can close this window."
  exit 0
fi

PAGE="http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2"
answers() { curl --silent --fail --max-time 3 --output /dev/null "$PAGE"; }
if answers; then
  echo "The simulator is already running. Its control panel opens in your browser."        # the browser was ended without closing the tab
  if [ "$(uname)" = Darwin ]; then open "$PAGE"; else xdg-open "$PAGE"; fi
  exit 0
fi
echo "The simulator is starting. The control panel opens in your browser in a few seconds."
NED2_BROWSER=1 nohup "$WEBOTS" --batch --minimize --no-rendering "$PWD/worlds/$WORLD" >/dev/null 2>&1 &
for _ in $(seq 60); do
  if answers; then
    echo "It is running. You can close this window. Closing the control panel's tab ends the simulator."
    exit 0
  fi
  sleep 1
done
echo "The simulator has not answered for a minute. Is Webots R2027a installed? Try:  bash start-simulator.command --window"
read -r -p "Press Enter to close."
