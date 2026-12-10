"""Stop benchmark advertising and purge peers without resetting a USB device."""
import os
import select
import struct
import time


def packed(value):
    result = bytearray()
    while value >= 128:
        result.append((value & 127) | 128)
        value >>= 7
    result.append(value)
    return bytes(result)


def fcs(data):
    value = 0xffff
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value


def frame(data):
    data += struct.pack('<H', fcs(data) ^ 0xffff)
    result = bytearray([126])
    for byte in data:
        if byte in (125, 126):
            result.extend((125, byte ^ 32))
        else:
            result.append(byte)
    return bytes(result + b'\x7e')


def response(descriptor, prefix):
    buffer = bytearray()
    escaped = False
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        if not select.select([descriptor], [], [], 0.05)[0]:
            continue
        byte = os.read(descriptor, 1)[0]
        if byte == 126:
            if bytes(buffer).startswith(prefix) and fcs(buffer) == 0xf0b8:
                return bytes(buffer[len(prefix):-2])
            buffer.clear()
            escaped = False
        elif escaped:
            buffer.append(byte ^ 32)
            escaped = False
        elif byte == 125:
            escaped = True
        else:
            buffer.append(byte)
    raise TimeoutError('Radio cleanup response timed out')


def exchange(descriptor, command, prop, value=b''):
    data = frame(b'\x81' + packed(command) + packed(prop) + value)
    while data:
        select.select([], [descriptor], [], 1)
        written = os.write(descriptor, data)
        data = data[written:]
    return response(descriptor, b'\x81\x06' + packed(prop))


def disable_radio(descriptor):
    while select.select([descriptor], [], [], 0)[0]:
        if not os.read(descriptor, 4096):
            break
    config = exchange(descriptor, 2, 2000002)
    exchange(descriptor, 3, 2000002, b'\x00' + config[1:4])
    exchange(descriptor, 3, 2000001)
