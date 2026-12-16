#!/bin/bash
# Puts the download for Mac or Linux together: this repository and a Python that already has PyNiryo.
# It makes the one for the computer it runs on:  bash packaging/build.sh  ->  ned2-simulator-mac-arm64.tar.gz
# (The Windows download is put together in .github/workflows/release.yml.)
set -euo pipefail
cd "$(dirname "$0")/.."
PYTHON=3.12.16 DATE=20261215                              # https://github.com/astral-sh/python-build-standalone/releases
case "$(uname -s)-$(uname -m)" in
  Darwin-arm64)  NAME=mac-arm64  KIND=aarch64-apple-darwin      SUM=608715a9847420a9928bdf8d2fb8138b85fdd688880a5f957c25513160597255 ;;
  Darwin-x86_64) NAME=mac-intel  KIND=x86_64-apple-darwin       SUM=c6383b7e07bfda82bde259e716b1a66b57e794601bc883c4a60a14d5685fa995 ;;
  Linux-x86_64)  NAME=linux      KIND=x86_64-unknown-linux-gnu  SUM=482ab7e324d42b0701f9ae88a8a86e9591b84a9a89d69e91d760796474609aad ;;
  *) echo "There is no Webots for this kind of computer: $(uname -sm)"; exit 1 ;;
esac
OUT=build/ned2-simulator
rm -rf build
mkdir -p "$OUT/packaging"
cp -R controllers docs examples plugins protos tools worlds LICENSE README.md start-simulator.command "$OUT"
cp packaging/install.sh packaging/icon.png "$OUT/packaging"

curl -fsSL --retry 3 -o build/python.tar.gz "https://github.com/astral-sh/python-build-standalone/releases/download/$DATE/cpython-$PYTHON%2B$DATE-$KIND-install_only_stripped.tar.gz"
echo "$SUM  build/python.tar.gz" | shasum -a 256 -c -
tar xzf build/python.tar.gz -C "$OUT"
"$OUT/python/bin/python3" -m pip install --quiet --no-cache-dir --disable-pip-version-check pyniryo
# Not needed here: windows drawn with Tk, Python's own tests and the editor IDLE
rm -rf "$OUT"/python/lib/python3.12/{test,idlelib,turtledemo,tkinter,ensurepip} "$OUT"/python/lib/{tcl,tk,itcl,thread}[0-9]* "$OUT"/python/lib/lib{tcl,tk}*
# The start file runs Python without writing .pyc files, so they come with it: otherwise every start would be slow.
"$OUT/python/bin/python3" -m compileall -q --invalidation-mode unchecked-hash "$OUT/python/lib/python3.12" >/dev/null || true
"$OUT/python/bin/python3" -B -c "import pyniryo, cv2, numpy; print('PyNiryo works. cv2', cv2.__version__, 'numpy', numpy.__version__)"
find "$OUT/controllers" "$OUT/tools" "$OUT/examples" -name __pycache__ -prune -exec rm -rf {} +
tar czf "ned2-simulator-$NAME.tar.gz" -C build ned2-simulator
ls -lh "ned2-simulator-$NAME.tar.gz"
