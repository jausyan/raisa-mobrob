"""Occupancy grid -> grayscale PNG with the standard library only (no PIL / numpy on the robot)."""
import struct
import zlib


def _chunk(tag, data):
    c = struct.pack('>I', len(data)) + tag + data
    return c + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)


def grid_to_png(width, height, data):
    """data: row-major occupancy values (-1 unknown, 0 free, 100 occupied), row 0 = lowest y (ROS convention).
    The picture has the highest y on top, like a map on paper."""
    if width <= 0 or height <= 0 or len(data) < width * height:
        raise ValueError('bad grid')
    rows = []
    for r in range(height - 1, -1, -1):
        line = bytearray(1 + width)                    # filter byte 0 + pixels
        base = r * width
        for c in range(width):
            v = data[base + c]
            if v < 0:
                g = 205                                # unknown
            elif v >= 65:
                g = 20                                 # occupied
            else:
                g = 254 - int(v * 1.2)                 # free .. slightly occupied
            line[1 + c] = g
        rows.append(bytes(line))
    raw = b''.join(rows)
    ihdr = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n' + _chunk(b'IHDR', ihdr) + _chunk(b'IDAT', zlib.compress(raw, 6)) + _chunk(b'IEND', b'')
