"""Read the archived little-endian CDR1 paths without a ROS runtime."""
import math
import struct


def decode(data, *, lane_ids):
    if data[:4] != b"\x00\x01\x00\x00":
        raise ValueError("Expected encapsulated little-endian CDR1")
    raw = memoryview(data)[4:]
    offset = 0

    def take(fmt, alignment):
        nonlocal offset
        offset += (-offset) % alignment
        val = struct.unpack_from("<" + fmt, raw, offset)
        offset += struct.calcsize("<" + fmt)
        return val

    def count():
        n, = take("I", 4)
        if n > len(raw):
            raise ValueError("Invalid CDR sequence length")
        return n

    take("iI", 4)
    size = count()
    if bytes(raw[offset:offset + size]) != b"map\0":
        raise ValueError("Expected a map-frame path")
    offset += size
    points = []
    for _ in range(count()):
        x, y, z, qx, qy, qz, qw = take("7d", 8)
        velocity, _, _, final = take("3fB", 4)
        if final not in (0, 1) or not all(map(math.isfinite, (x, y, z, qx, qy, qz, qw, velocity))):
            raise ValueError("Invalid CDR pose or velocity")
        if lane_ids:
            for _ in range(count()):
                take("q", 8)
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        points.append((x, y, yaw, velocity))
    for _ in range(2):
        for _ in range(count()):
            take("3d", 8)
    if offset != len(raw) or len(points) < 2:
        raise ValueError("Unexpected CDR path size")
    return points
