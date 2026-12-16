#!/bin/bash
# Installs the Ned2 simulator on a Mac or a Linux computer, for the current user only. No administrator is needed.
#
#   curl -fsSL https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest/download/install.sh | bash
#
# It downloads the simulator with a Python of its own. It looks whether Webots R2027a is on this computer and downloads it
# only if not; another version stays as it is. Then it makes a start icon and starts the simulator.
# The same line again installs the newest version. Programs and table layouts are in "Ned2 programs" in Documents and stay.
# To remove the simulator:  the same line, but with  | bash -s -- --remove  at the end.
set -u
VERSION=R2027a
HUB="${NED2_HUB:-https://github.com/Geisler-at-Savonia/ned2-webots-simulator/releases/latest/download}"
WEBOTS_HUB="https://github.com/cyberbotics/webots/releases/download/$VERSION"
PAGE="http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2"

fail() { echo; echo "The simulator was not installed. $1" >&2; exit 1; }
fetch() { curl -fL --retry 3 --progress-bar -o "$2" "$1" || fail "This could not be downloaded: $1"; }
check() {                                                 # is the file the one that Webots' makers published?
  local sum
  sum="$(if command -v shasum >/dev/null; then shasum -a 256 "$1"; else sha256sum "$1"; fi | cut -d' ' -f1)"
  [ "$sum" = "$2" ] || fail "The downloaded file is damaged: $(basename "$1"). Try again."
}

mac_webots() {
  echo "Downloading Webots $VERSION (107 MB) ..."
  fetch "$WEBOTS_HUB/webots-$VERSION.dmg" "$WORK/webots.dmg"
  check "$WORK/webots.dmg" 869d8a21562c04dc26544b00738105f18d417d66c8fd9fdc7d225f9d9799156a
  mkdir -p "$WORK/disk" "$HOME/Applications"
  hdiutil attach -quiet -nobrowse -readonly -mountpoint "$WORK/disk" "$WORK/webots.dmg" || fail "Webots' disk image could not be opened."
  rm -rf "$HOME/Applications/Webots $VERSION.app"
  ditto "$WORK/disk/Webots.app" "$HOME/Applications/Webots $VERSION.app"; local done=$?
  hdiutil detach -quiet "$WORK/disk" || hdiutil detach -quiet -force "$WORK/disk"
  [ $done = 0 ] || fail "Webots could not be copied to $HOME/Applications. Is the disk full?"
}

linux_webots() {
  echo "Downloading Webots $VERSION (150 MB) ..."
  fetch "$WEBOTS_HUB/webots-$VERSION-x86-64.tar.bz2" "$WORK/webots.tar.bz2"
  check "$WORK/webots.tar.bz2" 4212cf2f548e1299337bc861d1034bcdf8aca75b6e7600842f82446b7cf2be53
  echo "Unpacking it ..."
  tar xjf "$WORK/webots.tar.bz2" -C "$WORK" || fail "Webots could not be unpacked. Is bzip2 installed, and is there room on the disk?"
  rm -rf "$DATA/webots-$VERSION"
  mv "$WORK/webots" "$DATA/webots-$VERSION" || fail "Webots could not be copied to $DATA."
}

linux_libraries() {                                       # Webots uses libraries of the system, and installing those needs an administrator
  local home missing
  home="$(dirname "$1")"
  missing="$(find "$home/bin/webots-bin" "$home/lib/webots" -type f \( -name 'webots-bin' -o -name 'libqxcb.so' \) -exec env LD_LIBRARY_PATH="$home/lib/webots" ldd {} + 2>/dev/null | awk '/not found/ {print $1}' | sort -u | tr '\n' ' ')"
  [ -z "$missing" ] && return
  echo
  echo "Webots also needs some libraries that are not on this computer: $missing"
  echo "On Ubuntu and Debian this line installs them (it asks for an administrator's password):"
  echo
  echo "  sudo apt install libglu1-mesa libegl1 libxkbcommon-x11-0 libxcb-keysyms1 libxcb-image0 libxcb-icccm4 libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 libxcb-cursor0 libxcomposite1 libxtst6 libnss3 libsndio7.0"
  echo
  INCOMPLETE=1
}

mac_icon() {                                              # a small app that runs the start file
  rm -rf "$ICON"
  mkdir -p "$ICON/Contents/MacOS" "$ICON/Contents/Resources"
  cat > "$ICON/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>Ned2 simulator</string>
  <key>CFBundleIdentifier</key><string>io.github.geisler-at-savonia.ned2-simulator</string>
  <key>CFBundleExecutable</key><string>start</string>
  <key>CFBundleIconFile</key><string>icon</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>1.0</string>
  <key>NSDocumentsFolderUsageDescription</key><string>Your programs and table layouts are kept in the folder “Ned2 programs” in Documents.</string>
</dict></plist>
PLIST
  printf '#!/bin/bash\nexec /bin/bash "%s/start-simulator.command"\n' "$FILES" > "$ICON/Contents/MacOS/start"
  chmod +x "$ICON/Contents/MacOS/start"
  sips -s format icns "$FILES/packaging/icon.png" --out "$ICON/Contents/Resources/icon.icns" >/dev/null 2>&1
  codesign --force --sign - "$ICON" 2>/dev/null
}

linux_icon() {
  mkdir -p "$(dirname "$ICON")"
  cat > "$ICON" <<DESKTOP
[Desktop Entry]
Type=Application
Name=Ned2 simulator
Comment=A simulated Niryo Ned2 for PyNiryo programs
Exec=/bin/bash "$FILES/start-simulator.command"
Icon=$FILES/packaging/icon.png
Terminal=false
Categories=Education;Science;Robotics;
DESKTOP
  command -v update-desktop-database >/dev/null && update-desktop-database "$(dirname "$ICON")" 2>/dev/null
}

main() {
  case "$(uname -s)" in
    Darwin)
      SYSTEM=mac FILES="$HOME/Library/Application Support/Ned2 simulator" ICON="$HOME/Applications/Ned2 simulator.app"
      if [ "$(sysctl -n hw.optional.arm64 2>/dev/null)" = 1 ]; then KIND=mac-arm64; else KIND=mac-intel; fi ;;
    Linux)
      SYSTEM=linux KIND=linux DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
      FILES="$DATA/ned2-simulator" ICON="$DATA/applications/ned2-simulator.desktop"
      [ "$(uname -m)" = x86_64 ] || fail "Webots is only available for computers with an Intel or AMD processor (this one: $(uname -m))."
      [ "$(id -u)" != 0 ] || fail "Please run this as a normal user, without sudo." ;;
    *) fail "This installer is for Mac and Linux. For Windows there is ned2-simulator-windows-setup.exe." ;;
  esac
  command -v curl >/dev/null || fail "The program curl is missing."
  curl --silent --fail --max-time 3 --output /dev/null "$PAGE" && fail "The simulator is running. Close its tab in the browser, wait ten seconds and try again."

  if [ "${1:-}" = --remove ]; then
    rm -rf "$FILES" "$ICON" "$HOME/.ned2-simulator-key"
    echo "The simulator was removed. Your programs are still in the folder \"Ned2 programs\"."
    for place in "$HOME/Applications/Webots $VERSION.app" "${DATA:-/none}/webots-$VERSION"; do
      [ -e "$place" ] && echo "Webots was left here, delete it if nothing else uses it: $place"
    done
    exit 0
  fi

  WORK="$(mktemp -d)" || fail "No folder for the download could be made."
  trap 'rm -rf "$WORK"' EXIT
  echo "Downloading the simulator ..."
  fetch "$HUB/ned2-simulator-$KIND.tar.gz" "$WORK/simulator.tar.gz"
  tar xzf "$WORK/simulator.tar.gz" -C "$WORK" || fail "The simulator could not be unpacked. Is the disk full?"
  mkdir -p "$(dirname "$FILES")"
  rm -rf "$FILES"
  mv "$WORK/ned2-simulator" "$FILES" || fail "The simulator could not be copied to $FILES."

  INCOMPLETE=
  WEBOTS="$(/bin/bash "$FILES/start-simulator.command" --find-webots </dev/null)"
  if [ -n "$WEBOTS" ]; then
    echo "Webots $VERSION is already on this computer: $WEBOTS"
  else
    "${SYSTEM}_webots"
    WEBOTS="$(/bin/bash "$FILES/start-simulator.command" --find-webots </dev/null)"
    [ -n "$WEBOTS" ] || fail "Webots was downloaded, but is not where it should be."
  fi
  [ $SYSTEM = linux ] && linux_libraries "$WEBOTS"
  "${SYSTEM}_icon"

  echo
  echo "The Ned2 simulator is installed."
  if [ $SYSTEM = mac ]; then echo "To start it: open \"Ned2 simulator\" in the folder Applications in your home folder, or with Spotlight (Command and the space bar)."
  else echo "To start it: \"Ned2 simulator\" among your applications."; fi
  if [ -z "$INCOMPLETE" ] && [ -z "${NED2_NO_START:-}" ]; then
    echo "It starts now for the first time. This can take a minute."
    if [ $SYSTEM = mac ]; then open "$ICON"; else /bin/bash "$FILES/start-simulator.command" </dev/null; fi
  fi
}
main "$@"
