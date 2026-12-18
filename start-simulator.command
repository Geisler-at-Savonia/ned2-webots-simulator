#!/bin/bash
# Mac and Linux: starts the simulated Ned2. The start icon made by the installer runs this file too.
# Webots runs without its window, and the control panel opens in the browser. Closing that tab ends Webots.
# Words after it:  --window  with Webots' own window;  ned2_conveyor.wbt  another world from the folder worlds;
#                  --find-webots  only says where Webots R2027a is, and fails if this computer doesn't have it.
# In a copy of the repository the first start makes a Python environment with PyNiryo in the folder .venv (needs the
# internet once). The installed simulator has its own Python in the folder python.
cd "$(dirname "$0")" || exit 1
NEEDED=R2027a                                             # the Webots this simulator was made and tested with

stop() {                                                  # says what is wrong: in the terminal, or in a window if there is none
  echo "$1"
  if [ -t 0 ]; then read -r -p "Press Enter to close."
  elif [ "$(uname)" = Darwin ]; then osascript -e 'on run words' -e 'display alert "Ned2 simulator" message (item 1 of words)' -e 'end run' "$1" >/dev/null 2>&1
  elif command -v zenity >/dev/null; then zenity --error --title="Ned2 simulator" --text="$1" 2>/dev/null
  elif command -v notify-send >/dev/null; then notify-send "Ned2 simulator" "$1"
  fi
  exit 1
}

webots_places() {                                         # every folder on this computer where Webots could be
  if [ "$(uname)" = Darwin ]; then
    printf '%s\n' /Applications/Webots.app "$HOME/Applications/Webots $NEEDED.app" "$HOME/Applications/Webots.app"
    mdfind "kMDItemCFBundleIdentifier == 'com.cyberbotics.webots'" 2>/dev/null | grep -v '^/Volumes/'
  else
    [ -n "$WEBOTS_HOME" ] && echo "$WEBOTS_HOME"
    printf '%s\n' "${XDG_DATA_HOME:-$HOME/.local/share}/webots-$NEEDED" /usr/local/webots /opt/webots "$HOME/webots"
    # Not the snap package: it may not read the simulator's folder, nor run its Python.
    command -v webots >/dev/null && dirname "$(readlink -f "$(command -v webots)")" | grep -v '/snap'
  fi
}
find_webots() {                                           # its program; with a version only that one
  webots_places | while read -r place; do
    [ -z "$1" ] || grep -qs "^$1" "$place/Contents/Resources/version.txt" "$place/resources/version.txt" || continue
    for program in "$place/Contents/MacOS/webots" "$place/webots"; do
      [ -f "$program" ] && [ -x "$program" ] && echo "$program" && break 2
    done
  done
}

WEBOTS="$(find_webots $NEEDED)"
if [ "$1" = --find-webots ]; then
  [ -n "$WEBOTS" ] && echo "$WEBOTS"
  exit
fi
[ -n "$WEBOTS" ] || WEBOTS="$(find_webots)"               # better another version than none
[ -n "$WEBOTS" ] || stop "Webots was not found. Run the installer again, or install Webots $NEEDED from https://github.com/cyberbotics/webots/releases/tag/$NEEDED"

if [ -x python/bin/python3 ]; then
  PYTHON="$PWD/python/bin"
else
  PYTHON="$PWD/.venv/bin"
  if [ ! -x .venv/bin/python3 ]; then
    echo "First start: installing PyNiryo into this folder. This takes about a minute."
    python3 -m venv .venv && .venv/bin/python3 -m pip install --quiet --upgrade pip && .venv/bin/python3 -m pip install --quiet pyniryo
    if ! .venv/bin/python3 -c "import pyniryo, cv2" 2>/dev/null; then
      rm -rf .venv
      stop "PyNiryo could not be installed. Is Python 3 on this computer, and is it online?"
    fi
  fi
fi
export PATH="$PYTHON:$PATH" PYTHONDONTWRITEBYTECODE=1
# macOS slows a program down to a quarter when its window is covered, for example by the browser. This switches that off, for Webots only.
[ "$(uname)" = Darwin ] && defaults write com.cyberbotics.webots NSAppSleepDisabled -bool YES
WORLD=ned2.wbt WINDOW=
for word in "$@"; do
  if [ "$word" = --window ]; then WINDOW=1; else WORLD="$word"; fi
done
# On a Mac the way the Finder starts a program. Webots waits for ever on macOS 15 and 26 when it is a child of the
# Terminal and never comes to the front (seen on GitHub's machines, December 2026). The first word is "shown" or "hidden":
# hidden also hides Webots on a Mac, because --minimize alone sometimes leaves its window on the screen.
start_webots() {
  local hide=; [ "$1" = hidden ] && hide=-j; shift
  [ "$(uname)" = Darwin ] && open -n $hide -a "${WEBOTS%/Contents/MacOS/webots}" --env PATH="$PATH" --env PYTHONDONTWRITEBYTECODE=1 \
    --env NED2_BROWSER="$NED2_BROWSER" --args "$@" && return
  nohup "$WEBOTS" "$@" >/dev/null 2>&1 &
}
if [ -n "$WINDOW" ]; then
  start_webots shown "$PWD/worlds/$WORLD"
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
NED2_BROWSER=1 start_webots hidden --batch --minimize --no-rendering "$PWD/worlds/$WORLD"
for _ in $(seq 120); do
  if answers; then
    echo "It is running. You can close this window. Closing the control panel's tab ends the simulator."
    exit 0
  fi
  sleep 1
done
stop "The simulator has not answered for two minutes. Webots was found here: $WEBOTS (it should be version $NEEDED). To see what is wrong, start it with Webots' window:  bash \"$PWD/start-simulator.command\" --window"
