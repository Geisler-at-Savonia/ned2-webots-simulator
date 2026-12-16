"""Checks the control panel's script for syntax errors, which would leave the page dead. Needs Node.js.

    python tools/check_page.py
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

PAGE = Path(__file__).resolve().parents[1] / "plugins" / "robot_windows" / "ned2_panel" / "ned2_panel.html"

with tempfile.TemporaryDirectory() as folder:
    for script in re.findall(r"<script(?![^>]*\bsrc=)[^>]*>(.*?)</script>", PAGE.read_text(encoding="utf-8"), re.S):
        file = Path(folder) / "page.mjs"
        file.write_text(script, encoding="utf-8")
        if subprocess.run(["node", "--check", str(file)]).returncode:
            sys.exit("FAILED: the page's script has a syntax error")
print("OK: the page's script has no syntax error")
