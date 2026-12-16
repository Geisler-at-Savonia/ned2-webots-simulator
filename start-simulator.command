#!/bin/bash
# Mac and Linux: starts Webots with the simulated Ned2. Double-click it on a Mac; on Linux: bash start-simulator.command
# Words after it: another world (ned2_conveyor.wbt), --browser (no Webots window, the control panel opens in the browser).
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
# macOS slows a program down to a fifth when its window is covered, for example by the browser. This switches that off, for Webots only.
[ "$(uname)" = Darwin ] && defaults write com.cyberbotics.webots NSAppSleepDisabled -bool YES
WORLD=ned2.wbt OPTIONS=()
for word in "$@"; do
  if [ "$word" = --browser ]; then OPTIONS=(--batch --minimize --no-rendering); export NED2_BROWSER=1; else WORLD="$word"; fi
done
PAGE="http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2"
if [ -n "$NED2_BROWSER" ] && curl --silent --fail --max-time 3 --output /dev/null "$PAGE"; then
  echo "The simulator is already running. Its control panel opens in your browser."        # only the page had been closed
  if [ "$(uname)" = Darwin ]; then open "$PAGE"; else xdg-open "$PAGE"; fi
  exit 0
fi
nohup "$WEBOTS" "${OPTIONS[@]}" "$PWD/worlds/$WORLD" >/dev/null 2>&1 &
if [ -n "$NED2_BROWSER" ]; then echo "The simulator is starting. The control panel opens in your browser in a few seconds."
else echo "Webots is starting. You can close this window."; fi
