"""Is a control panel open and connected to the running simulator? Prints OK or FAILED.

    python tools/check_panel.py [seconds to wait] [port of the page]

It only listens. The simulator sends its state as soon as a page with the right key has said hello.
"""
import base64
import json
import os
import re
import socket
import sys
import time

seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 10
port = int(sys.argv[2]) if len(sys.argv) > 2 else 1234
end, kinds, rest = time.time() + seconds, set(), b""
with socket.create_connection(("127.0.0.1", port), timeout=5) as link:
    key = base64.b64encode(os.urandom(16)).decode()
    link.sendall((f"GET / HTTP/1.1\r\nHost: localhost:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                  f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
    link.settimeout(0.5)
    while time.time() < end and "state" not in kinds:
        try:
            rest += link.recv(1 << 20)
        except socket.timeout:
            continue
        # The messages are text in the stream: {"message": "<base64>", ...}. What is cut in half is completed by the next part.
        found = list(re.finditer(rb'"message"\s*:\s*"([A-Za-z0-9+/=]+)"', rest))
        for match in found:
            try:
                kinds.add(json.loads(base64.b64decode(match[1]))["kind"])
            except (ValueError, KeyError, TypeError):
                pass
        rest = rest[found[-1].end():] if found else rest[-2000000:]
if "state" not in kinds:
    sys.exit(f"FAILED: no connected control panel within {seconds:.0f} s (heard: {', '.join(sorted(kinds)) or 'nothing'})")
print("OK: a control panel is open and connected")
