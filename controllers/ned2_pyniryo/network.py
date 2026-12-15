"""The network side: reads commands in PyNiryo's format and hands them to the simulation, one at a time.

A message is two bytes with its length, then JSON. Pictures follow as plain bytes after the JSON.
"""
import json
import os
import queue
import socket
import struct
import threading


class Server:
    def __init__(self, port, everyone=False):
        self.jobs = queue.Queue()
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if os.name != "nt":                         # on Windows this option would allow two servers on one port
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind(("0.0.0.0" if everyone else "127.0.0.1", port))
        self.socket.listen(5)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                client, _ = self.socket.accept()
            except OSError:
                return
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            threading.Thread(target=self._talk, args=(client,), daemon=True).start()

    @staticmethod
    def _read(client, size):
        data = b""
        while len(data) < size:
            piece = client.recv(size - len(data))
            if not piece:
                raise ConnectionError
            data += piece
        return data

    def _talk(self, client):
        with client:
            try:
                while True:
                    size = struct.unpack("@H", self._read(client, 2))[0]
                    request = json.loads(self._read(client, size))
                    answer = queue.Queue()
                    self.jobs.put((request, answer.put))
                    reply, payload = answer.get()
                    text = json.dumps(reply).encode()
                    client.sendall(struct.pack("@H", len(text)) + text + payload)
            except (ConnectionError, OSError, ValueError):
                pass                                # the program has ended or closed the connection
