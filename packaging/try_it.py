"""Tries an installed simulator the way a user does: start it, let it work, start it again, close the browser.

    <its own python> packaging/try_it.py <start command ...>

The workflow release.yml runs it on GitHub's computers. Not for a computer somebody works at: it ends the browser.
"""
import os
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

PAGE = "http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2"
HERE = Path(__file__).resolve().parents[1]
WINDOWS, MAC = os.name == "nt", sys.platform == "darwin"
failed = []


def page():
    try:
        return urllib.request.urlopen(PAGE, timeout=3).status == 200
    except OSError:
        return False


def robot():
    try:
        socket.create_connection(("127.0.0.1", 40001), 3).close()
        return True
    except OSError:
        return False


def wait(what, seconds):
    end = time.time() + seconds
    while time.time() < end:
        if what():
            return True
        time.sleep(1)
    return what()


def running():
    """How many Webots are there?"""
    command = ["tasklist", "/fo", "csv", "/nh"] if WINDOWS else ["ps", "-axo", "comm="]
    names = subprocess.run(command, capture_output=True, text=True).stdout.lower().splitlines()
    name = '"webots-bin.exe"' if WINDOWS else "macos/webots" if MAC else "webots-bin"
    return sum(line.startswith(name) if WINDOWS else line.strip().endswith(name) for line in names)


SHOWN = """ObjC.import('CoreGraphics');
const all = ObjC.deepUnwrap(ObjC.castRefToObject($.CGWindowListCopyWindowInfo(1, 0)));
all.filter(w => /webots/i.test(w.kCGWindowOwnerName) && w.kCGWindowLayer === 0 && w.kCGWindowBounds.Width > 100).length"""


def shown():
    """Mac: how many of Webots' windows are on the screen? Asks nothing that needs a permission."""
    answer = subprocess.run(["osascript", "-l", "JavaScript", "-e", SHOWN], capture_output=True, text=True).stdout.strip()
    return int(answer) if answer.isdigit() else -1


def check(name, good, more=""):
    print(("ok      " if good else "FAILED  ") + name, more, flush=True)
    if not good:
        failed.append(name)


def program(name, file, *words):
    began = time.time()
    try:
        code = subprocess.run([sys.executable, str(HERE / file), *words], stdin=subprocess.DEVNULL, timeout=900).returncode
    except subprocess.TimeoutExpired:
        code = "still running"
    check(name, code == 0, f"{time.time() - began:.0f} s")
    return code == 0


def browsers():
    """The names of the browsers that run. Not their whole command: the page's key is in it."""
    command = ["tasklist", "/fo", "csv", "/nh"] if WINDOWS else ["ps", "-axo", "comm="]
    names = {line.split('","')[0].strip('"').split("/")[-1] for line in subprocess.run(command, capture_output=True, text=True).stdout.splitlines()}
    return sorted(name for name in names if any(word in name.lower() for word in ("chrom", "firefox", "safari", "edge", "xdg")))


start = sys.argv[1:]
began = time.time()
print("start file ended with", subprocess.run(start, stdin=subprocess.DEVNULL, timeout=200).returncode, flush=True)
check("the page answers", wait(page, 120), f"{time.time() - began:.0f} s after the start")
check("the robot answers", wait(robot, 400), f"{time.time() - began:.0f} s after the start")          # the very first start is slow
if robot():
    if MAC:
        check("Webots' window is not on the screen", shown() == 0, f"({shown()} on the screen)")
    program("the robot moves and picks with the camera", "tools/selftest.py")
    program("the first program runs", "examples/first_program.py")
    if not program("a browser has the page open, with its key", "tools/check_panel.py", "90"):
        print("        browsers that run:", browsers(), flush=True)
    subprocess.run(start, stdin=subprocess.DEVNULL, timeout=200)
    time.sleep(5)
    check("a second start does not start a second Webots", running() == 1, f"({running()} running)")
    if WINDOWS:
        for name in ("msedge", "chrome", "firefox"):
            subprocess.run(["taskkill", "/f", "/im", name + ".exe"], capture_output=True)
    else:
        for name in ("Safari", "Google Chrome", "chrome", "chromium", "firefox"):
            subprocess.run(["pkill", "-x", name])
    began = time.time()              # a minute on a normal computer; only the time in which the simulation gets on counts
    check("without its page Webots ends", wait(lambda: not running(), 500), f"{time.time() - began:.0f} s after the browser")
else:
    print("----- Webots again, with its messages", flush=True)
    finder = ["cmd", "/c", str(HERE / "Start simulator.bat")] if WINDOWS else ["/bin/bash", str(HERE / "start-simulator.command")]
    webots = subprocess.run(finder + ["--find-webots"], capture_output=True, text=True, stdin=subprocess.DEVNULL).stdout.strip().strip('"')
    if webots:
        webots = webots.replace("webotsw.exe", "webots.exe")
        folders = [str(Path(sys.executable).parent)]
        tried = subprocess.Popen([webots, "--batch", "--minimize", "--no-rendering", "--stdout", "--stderr", str(HERE / "worlds" / "ned2.wbt")],
                                 env={**os.environ, "PATH": os.pathsep.join(folders + [os.environ["PATH"]])},
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
        time.sleep(40)
        tried.terminate()
        print(tried.communicate(timeout=30)[0][-6000:])
sys.exit("The test did not pass: " + ", ".join(failed) if failed else 0)
