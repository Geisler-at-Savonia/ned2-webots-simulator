#!/bin/bash
# Mac and Linux: starts Webots with the simulated Ned2. Double-click it on a Mac; on Linux: bash start-simulator.command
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
nohup "$WEBOTS" "$PWD/worlds/${1:-ned2.wbt}" >/dev/null 2>&1 &
echo "Webots is starting. You can close this window."
