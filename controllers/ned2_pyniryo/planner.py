"""Asks for the planned path of a program (plan.py does the work, in a process of its own) and sends it to the page.

One process always waits with Python and PyNiryo loaded, so an answer takes a few tenths of a second.
"""
import json
import os
import queue
import subprocess
import sys
import threading

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plan.py")


class Planner:
    def __init__(self, send):
        self.send, self.answers = send, queue.Queue()
        self.spare = self.busy = None
        self.number = 0                         # of the last question: only its answer counts

    @staticmethod
    def start():
        env = {key: value for key, value in os.environ.items() if not key.startswith("WEBOTS_")}
        env.update(PYTHONIOENCODING="utf-8", PYTHONDONTWRITEBYTECODE="1", MPLBACKEND="Agg")
        return subprocess.Popen([sys.executable, "-u", SCRIPT], env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))

    def ask(self, job, about):
        """`job`: what Ned2.snapshot() says, with the program. `about` comes back with the answer."""
        self.number += 1
        if self.busy and self.busy.poll() is None:
            self.busy.kill()                    # still at work on an older version of the program
        worker, self.spare = self.spare if self.spare and self.spare.poll() is None else self.start(), None
        self.busy = worker
        threading.Thread(target=self.talk, args=(worker, json.dumps(job), self.number, about), daemon=True).start()

    def talk(self, worker, question, number, about):
        try:
            answer, _ = worker.communicate(question.encode() + b"\n", timeout=30)
            self.answers.put((number, about, json.loads(answer)))
        except (OSError, ValueError, subprocess.TimeoutExpired):
            worker.kill()                       # no answer: the page shows no path
            self.answers.put((number, about, {"steps": [], "time": 0, "unclear": True}))

    def poll(self):
        while not self.answers.empty():
            number, about, answer = self.answers.get()
            if number == self.number:
                self.send("plan", about=about, **answer)
                if self.spare is None:
                    self.spare = self.start()
