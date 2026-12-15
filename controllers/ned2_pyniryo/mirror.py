"""Follow a real Ned2: read its joint angles over the network and show them on the simulated arm.

The real robot's PyNiryo port (40001) takes one program at a time, so the angles are read from its Modbus
server instead (port 5020, always on). The student's program keeps the PyNiryo connection.

Two register layouts exist. Robot software 5.x and later: input registers 50-61, six 32-bit floats in radians
(Niryo's ned_ros v5.9.0, niryo_robot_modbus). Older software: input registers 0-5, whole milliradians, a
negative value sent as 32768 + its size. This reader tries the first and falls back to the second.

NOT TESTED ON A REAL ROBOT. Tested against a stand-in server that encodes the numbers with pymodbus 3.6.9,
the library the robot uses.
"""
import socket
import struct
import threading
import time

PORT = 5020


class ModbusError(Exception):
    pass


def read_input_registers(sock, address, count, transaction=1):
    sock.sendall(struct.pack(">HHHBBHH", transaction, 0, 6, 1, 4, address, count))
    head = receive(sock, 9)
    function, size = head[7], head[8]
    if function & 0x80:
        raise ModbusError(f"the robot refused input registers {address}-{address + count - 1} (code {size})")
    return struct.unpack(f">{count}H", receive(sock, size))


def receive(sock, size):
    data = b""
    while len(data) < size:
        part = sock.recv(size - len(data))
        if not part:
            raise ConnectionError("the robot closed the connection")
        data += part
    return data


def floats(registers):
    """pymodbus' default float layout: bytes swapped inside each register, high word first."""
    return [struct.unpack(">f", struct.pack("<HH", registers[i], registers[i + 1]))[0] for i in range(0, len(registers), 2)]


def milliradians(registers):
    return [(-(r - 32768) if r >= 32768 else r) / 1000 for r in registers]


def plausible(joints):
    return len(joints) == 6 and all(j == j and abs(j) < 3.3 for j in joints)


class Mirror:
    def __init__(self):
        self.ip, self.on, self.text = "", False, ""
        self.joints, self.read_at = None, 0.0
        self.thread = None

    def start(self, ip, port=PORT):
        self.stop()
        if ":" in ip:                       # "address:port", for a Modbus server that is not on 5020
            ip, port = ip.rsplit(":", 1)[0], int(ip.rsplit(":", 1)[1])
        self.ip, self.on, self.text, self.joints = ip, True, f"connecting to {ip}…", None
        self.thread = threading.Thread(target=self.loop, args=(ip, port), daemon=True)
        self.thread.start()

    def stop(self):
        self.on, self.text = False, ""
        if self.thread:
            self.thread.join(2)
            self.thread = None

    def latest(self):
        """The real arm's joint angles, or None when there is no fresh reading."""
        return self.joints if self.on and self.joints and time.time() - self.read_at < 1 else None

    def loop(self, ip, port):
        while self.on:
            try:
                with socket.create_connection((ip, port), timeout=2) as sock:
                    sock.settimeout(2)
                    layout = None
                    while self.on:
                        if layout in (None, "floats"):
                            try:
                                joints = floats(read_input_registers(sock, 50, 12))
                                layout = "floats" if plausible(joints) else "milliradians"
                            except ModbusError:
                                layout = "milliradians"
                        if layout == "milliradians":
                            joints = milliradians(read_input_registers(sock, 0, 6))
                        if plausible(joints):
                            self.joints, self.read_at = joints, time.time()
                            self.text = f"following the robot at {ip}"
                        else:
                            self.text = f"{ip} answers, but not with joint angles"
                        time.sleep(0.05)
            except (OSError, ModbusError, struct.error) as error:
                if self.on:
                    self.text = f"no connection to {ip}: {error}"
                    time.sleep(1)
