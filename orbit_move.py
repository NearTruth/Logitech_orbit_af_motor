"""Jog a Logitech QuickCam Orbit AF using the local usbipd-win service.

If needed, share the camera with `usbipd bind --hardware-id 046d:0994`
in an administrator terminal. Run `py orbit_move.py` and enter `5 -3`
for a relative pan of +5 degrees and tilt of -3 degrees. Enter `quit`
to release the camera. `py orbit_move.py 5 -3` sends a single move.

source for pan tilt motor controls
https://github.com/cshorler/webcam-tools/blob/master/uvcdynctrl/data/046d/logitech.xml#L213-L278

"""

import argparse
import socket
import struct
import sys
import time
from contextlib import ExitStack
from uuid import UUID


ORBIT_ID = (0x046D, 0x0994)
MOTOR_GUID = UUID("63610682-5070-49ab-b8cc-b3855e8d2256").bytes_le
USBIP_SERVER = ("127.0.0.1", 3240)
USBIP_VERSION = 0x0111
OPERATION = struct.Struct("!HHI")
DEVICE = struct.Struct("!256s32sIIIHHH6B")
SUBMIT = struct.Struct("!10I8s")
RESULT = struct.Struct("!5Ii4I8s")


class CameraError(RuntimeError):
    pass


def read_exact(connection, length):
    data = bytearray()
    while len(data) < length:
        chunk = connection.recv(length - len(data))
        if not chunk:
            raise CameraError("The local USB/IP server closed the connection.")
        data.extend(chunk)
    return bytes(data)


def request_operation(connection, request, reply, data=b""):
    connection.sendall(OPERATION.pack(USBIP_VERSION, request, 0) + data)
    version, command, status = OPERATION.unpack(read_exact(connection, OPERATION.size))
    if (version, command) != (USBIP_VERSION, reply):
        raise CameraError("Unexpected response from the local USB/IP server.")
    if status:
        raise CameraError(f"USB/IP rejected the request (status {status}). Check usbipd list.")


def read_device(connection):
    _, bus_id, bus, address, _, vendor, product, _, *fields = DEVICE.unpack(
        read_exact(connection, DEVICE.size))
    return bus_id.split(b"\0", 1)[0], (bus << 16) | address, (vendor, product), fields[-1]


def find_camera(bus_id):
    matches = []
    with socket.create_connection(USBIP_SERVER, timeout=5) as connection:
        request_operation(connection, 0x8005, 0x0005)  # List shared devices.
        count, = struct.unpack("!I", read_exact(connection, 4))
        if count > 1024:
            raise CameraError("Invalid device count from the local USB/IP server.")
        for _ in range(count):
            candidate, _, hardware_id, interfaces = read_device(connection)
            read_exact(connection, 4 * interfaces)
            if hardware_id == ORBIT_ID and (bus_id is None or candidate == bus_id.encode("ascii")):
                matches.append(candidate)
    if not matches:
        raise CameraError("No matching shared Orbit AF. Check usbipd list for VID:PID 046d:0994.")
    if len(matches) != 1:
        raise CameraError("Multiple Orbit AF cameras are shared. Select one with --busid BUSID.")
    return matches[0]


def motor_index(descriptors):
    offset = 0
    interface = None
    while offset + 2 <= len(descriptors):
        length, kind = descriptors[offset:offset + 2]
        if length < 2 or offset + length > len(descriptors):
            break
        desc = descriptors[offset:offset + length]
        offset += length
        if kind == 4 and length >= 9:
            interface = desc[2] if desc[3] == 0 and desc[5:7] == b"\x0e\x01" else None
        # Check both the standard UVC and Logitech-specific extension descriptor types.
        if interface is None or length < 23 or desc[1:3] not in (b"\x24\x06", b"\x41\x01"):
            continue
        if desc[4:20] == MOTOR_GUID:
            size_offset = 22 + desc[21]
            if size_offset + 1 < length and desc[size_offset] and desc[size_offset + 1] & 1:
                return (desc[3] << 8) | interface
    raise CameraError("The Orbit AF did not advertise its relative pan/tilt control.")


def move_payload(pan, tilt):
    if max(abs(pan), abs(tilt)) > 180 or not (pan or tilt):
        raise ValueError("Enter a nonzero move of at most 180 degrees per axis.")
    return struct.pack("<hh", pan * 64, tilt * 64)


class OrbitMotor:
    def __init__(self, stack, bus_id=None):
        self.bus_id = find_camera(bus_id)
        self.connection = stack.enter_context(socket.create_connection(USBIP_SERVER, timeout=20))
        request_operation(self.connection, 0x8003, 0x0003, struct.pack("!32s", self.bus_id))
        returned, self.device_id, hardware_id, _ = read_device(self.connection)
        if returned != self.bus_id or hardware_id != ORBIT_ID:
            raise CameraError("USB/IP imported a different device from the requested Orbit AF.")
        self.connection.settimeout(5)
        self.sequence = 0
        self.last_move = 0.0

        header = self.control(0x80, 6, 0x0200, 0, 9)  # GET_DESCRIPTOR, configuration zero.
        if len(header) != 9 or header[:2] != b"\x09\x02" or not header[5]:
            raise CameraError("Invalid USB configuration header from the Orbit AF.")
        total = int.from_bytes(header[2:4], "little")

        if not 9 <= total <= 8192:
            raise CameraError("Invalid USB configuration length from the Orbit AF.")
        descriptors = self.control(0x80, 6, 0x0200, 0, total)
        if len(descriptors) != total:
            raise CameraError("The Orbit AF USB configuration descriptor was truncated.")
        self.index = motor_index(descriptors)
        self.control(0, 9, header[5], 0, 0)  # SET_CONFIGURATION.
        if self.control(0xA1, 0x85, 0x0100, self.index, 2) != b"\x04\x00":  # UVC GET_LEN.
            raise CameraError("The Orbit AF returned an unexpected pan/tilt payload length.")

    def control(self, request_type, request, value, index, length, payload=b""):
        incoming = bool(request_type & 0x80)
        self.sequence += 1
        setup = struct.pack("<BBHHH", request_type, request, value, index, length)
        message = SUBMIT.pack(1, self.sequence, self.device_id, int(incoming), 0,
                              0, length, 0, 0xFFFFFFFF, 0, setup)
        self.connection.sendall(message + payload)
        command, sequence, _, _, _, status, actual, _, packets, _, _ = RESULT.unpack(
            read_exact(self.connection, RESULT.size))
        if (command, sequence) != (3, self.sequence) or actual > length or packets not in (0, 0xFFFFFFFF):
            raise CameraError("Invalid USB transfer reply from the local USB/IP server.")
        data = read_exact(self.connection, actual) if incoming else b""
        if status:
            raise CameraError(f"USB request 0x{request:02X} failed (status {status}).")
        if not incoming and actual not in (0, length):
            raise CameraError(f"USB transferred only {actual} of {length} bytes.")
        return data

    def move(self, pan, tilt):
        payload = move_payload(pan, tilt)
        time.sleep(max(0.0, self.last_move + 0.10 - time.monotonic()))
        self.control(0x21, 1, 0x0100, self.index, len(payload), payload)  # UVC SET_CUR, selector 1.
        self.last_move = time.monotonic()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Move the Orbit AF pan and tilt motors over local USB/IP.")
    parser.add_argument("--busid", help="select the camera's bus ID from usbipd list if needed")
    parser.add_argument("degrees", metavar="DEG", type=int, nargs="*", help="pan and tilt in degrees")
    args = parser.parse_args(argv)
    if args.busid and (not args.busid.isascii() or len(args.busid) > 31):
        parser.error("Use a bus ID shown by usbipd list, such as 2-6.")
    if args.degrees:
        if len(args.degrees) != 2:
            parser.error("Provide two values, PAN and TILT, or omit both for interactive mode.")
        try:
            move_payload(*args.degrees)
        except ValueError as error:
            parser.error(str(error))

    with ExitStack() as stack:
        camera = OrbitMotor(stack, args.busid)
        if args.degrees:
            camera.move(*args.degrees)
            return
        print(f"Orbit AF at {camera.bus_id.decode('ascii')}. Enter PAN TILT or quit.")
        while True:
            try:
                line = input("orbit> ").strip()
            except EOFError:
                return
            if line.lower() == "quit":
                return
            if not line:
                continue
            try:
                pan, tilt = map(int, line.split())
            except ValueError:
                print("Enter two whole numbers, such as 5 -3.")
                continue
            try:
                camera.move(pan, tilt)
            except ValueError as error:
                print(error)


if __name__ == "__main__":
    try:
        main()
    except (CameraError, OSError) as error:
        sys.exit(f"Error: {error}")
    except KeyboardInterrupt:
        sys.exit(130)
