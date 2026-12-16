"""Runs a student's program for the control panel.

Before each line of the program it tells the panel which line comes next, and in step mode it waits there
until the panel says go. The panel reads these messages from the program's output: they start with a zero byte.

    python run_program.py <program.py> <port of the simulator> <run|step> [<address of the real robot> <most percent speed>]

With a real robot's address the program runs there, whatever address is written in it, and never faster than allowed.

On its input it takes one letter per line: s = run one line, c = run on, p = pause before the next line.
"""
import ast
import enum
import json
import os
import sys
import threading
import time
import traceback


def show(value):
    """A value as short text for the panel's "Values now" box."""
    if isinstance(value, enum.Enum):
        return str(value)
    if isinstance(value, float):
        return f"{value:.4g}"
    if isinstance(value, (str, int, bool, type(None), list, tuple, dict)):
        text = repr(value)
    else:
        text = str(value)
    return text if len(text) <= 160 else text[:157] + "..."


def on_real_robot(address, fastest):
    """Every NiryoRobot of the program becomes the real robot, and its speed stays at or below `fastest` percent."""
    import pyniryo.api.tcp_client as client
    host, _, port = address.partition(":")
    if port:                                    # a second simulator in place of a robot
        client.TCP_PORT = int(port)
    robot = client.NiryoRobot
    connect, set_speed = robot.connect, robot.set_arm_max_velocity

    def connect_there(self, ip_address):
        answer = connect(self, host)
        set_speed(self, fastest)
        print(f"[connected to the real robot at {address}, at most {fastest} % speed]", flush=True)
        return answer

    robot.connect = connect_there
    robot.set_arm_max_velocity = lambda self, percentage_speed: set_speed(self, min(fastest, percentage_speed))


def main():
    path, port, mode = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    real, fastest = (sys.argv[4], int(sys.argv[5])) if len(sys.argv) > 5 else ("", 100)
    sys.argv = [path]
    sys.path[0] = os.path.dirname(path)         # not the simulator's own folder
    out = sys.stdout
    state = {"paused": mode == "step", "waiting": False, "sent": 0.0}
    go = threading.Semaphore(0)

    def listen():
        for line in sys.stdin:
            word = line.strip()
            if word == "p":
                state["paused"] = True
            elif word in ("s", "c"):
                state["paused"] = word == "s"
                if state["waiting"]:
                    go.release()

    threading.Thread(target=listen, daemon=True).start()

    def tell(**values):
        out.write("\x00" + json.dumps(values) + "\n")
        out.flush()

    try:
        with open(path, encoding="utf-8") as file:
            source = file.read()
        code = compile(source, path, "exec")
        names = sorted({node.id for node in ast.walk(ast.parse(source))
                        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store)})
    except SyntaxError as error:
        traceback.print_exception(type(error), error, None)
        sys.exit(1)

    def values(scope):
        return {name: show(scope[name]) for name in names
                if name in scope and type(scope[name]).__name__ not in ("NiryoRobot", "module", "function")}

    def line(frame, event, arg):
        if event == "line":
            paused, now = state["paused"], time.time()
            if paused or now - state["sent"] > 0.03:    # a fast loop must not flood the panel
                state["sent"] = now
                tell(line=frame.f_lineno, paused=paused, values=values({**frame.f_globals, **frame.f_locals}) if paused else None)
            if paused:
                state["waiting"] = True
                go.acquire()
                state["waiting"] = False
        return line

    def tracer(frame, event, arg):
        return line if frame.f_code.co_filename == path else None

    if real:
        try:
            on_real_robot(real, fastest)
        except ImportError:
            pass
    elif port != 40001:                         # the simulator listens on another port than the real robot
        try:
            import pyniryo.api.tcp_client as client
            client.TCP_PORT = port
        except ImportError:
            pass                                # the program's own import will say what is missing
    scope = {"__name__": "__main__", "__file__": path, "__builtins__": __builtins__}
    failed = False
    sys.settrace(tracer)
    try:
        exec(code, scope)
    except SystemExit:
        pass
    except BaseException as error:              # show the error with the lines of the student's program only
        sys.settrace(None)
        failed = True
        mine = [entry for entry in traceback.extract_tb(error.__traceback__) if entry.filename == path]
        sys.stderr.write("Traceback (most recent call last):\n" + "".join(traceback.format_list(mine))
                         + "".join(traceback.format_exception_only(type(error), error)))
    finally:
        sys.settrace(None)
    sys.stderr.flush()
    tell(line=0, paused=False, done=True, values=values(scope))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
