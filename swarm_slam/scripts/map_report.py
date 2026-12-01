#!/usr/bin/env python3
"""map_report.py - check a SLAM map without RViz.

Reads a map saved by nav2's map_saver_cli (<base>.yaml + <base>.pgm), prints its
size, origin and areas, checks it against the real maze, and writes <base>_view.png
that any image viewer can open.

Usage:
    map_report.py <map_base> [maze] [start_x start_y]
      map_base   saved map path without extension, e.g. ~/slam_runs/maze_1_tuned
      maze       maze_1 | maze_2 | maze_3 (optional): adds coverage % and error checks
      start_x/y  the robot's start pose in the world frame (default robot_1: -8.5 -9.2);
                 all swarm_sim robots start with yaw 0, so world = map + start

Uses only the Python standard library and PyYAML (PyYAML comes with ROS 2).
"""

import os
import struct
import sys
import zlib

import yaml

# Reachable free floor area (m2) per maze, from the wall boxes in swarm_sim/worlds/*.sdf:
# 19.85 x 19.85 m inside the outer walls, minus the inner walls. maze_2 also minus its
# sealed middle-top room (no doorway), which no robot can enter or see.
REACHABLE_FREE_M2 = {'maze_1': 383.52, 'maze_2': 343.75, 'maze_3': 374.57}
OUTER_FACE = 10.075   # outer faces of the outer walls, +/- m in the world frame
MARGIN = 0.10         # m of slack before a known cell counts as "in the wrong place"
SEALED_ROOM = {'maze_2': (-3.925, 2.925, 4.075, 9.925)}   # x_min, x_max, y_min, y_max (world)


def parse_pgm(data):
    """PGM bytes (P5 binary or P2 text, maxval 255) -> (width, height, pixel bytes)."""
    tokens, i = [], 0
    while len(tokens) < 4:                      # magic, width, height, maxval
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':               # skip a comment line
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while data[j:j + 1] and not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255:
        raise ValueError(f'expected maxval 255, got {maxval}')
    if magic == b'P5':
        pixels = data[i + 1:i + 1 + w * h]      # exactly one whitespace byte after maxval
    elif magic == b'P2':
        pixels = bytes(int(v) for v in data[i:].split()[:w * h])
    else:
        raise ValueError(f'not a PGM file (magic {magic!r})')
    if len(pixels) != w * h:
        raise ValueError(f'PGM has {len(pixels)} pixels, expected {w * h}')
    return w, h, pixels


def make_png(w, h, pixels):
    """8-bit greyscale PNG bytes, rows top to bottom (same order as the PGM)."""
    raw = b''.join(b'\x00' + pixels[r * w:(r + 1) * w] for r in range(h))

    def chunk(tag, body):
        return (struct.pack('>I', len(body)) + tag + body
                + struct.pack('>I', zlib.crc32(tag + body) & 0xFFFFFFFF))

    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 9))
            + chunk(b'IEND', b''))


def main(argv):
    if not argv or argv[0] in ('-h', '--help'):
        print(__doc__)
        return 1
    base = os.path.expanduser(argv[0])
    if base.endswith('.yaml'):
        base = base[:-5]
    maze = argv[1] if len(argv) > 1 else None
    if maze is not None and maze not in REACHABLE_FREE_M2:
        print(f'unknown maze {maze!r}; use one of {sorted(REACHABLE_FREE_M2)}')
        return 1
    sx, sy = (float(argv[2]), float(argv[3])) if len(argv) >= 4 else (-8.5, -9.2)

    with open(base + '.yaml') as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(base + '.yaml'), image)
    with open(image, 'rb') as f:
        w, h, pixels = parse_pgm(f.read())
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    mode = meta.get('mode', 'trinary')
    cell = res * res

    # map_saver trinary pixels: free 254, occupied 0, unknown 205
    free = occ = 0
    col_min, col_max, row_min, row_max = w, -1, h, -1
    outside = sealed = 0
    room = SEALED_ROOM.get(maze)
    for row in range(h):
        y_world = oy + (h - 1 - row + 0.5) * res + sy      # image row 0 is the top of the map
        start = row * w
        for col in range(w):
            v = pixels[start + col]
            if v >= 250:
                free += 1
            elif v <= 5:
                occ += 1
            else:
                continue                                   # unknown
            col_min, col_max = min(col_min, col), max(col_max, col)
            row_min, row_max = min(row_min, row), max(row_max, row)
            x_world = ox + (col + 0.5) * res + sx
            if abs(x_world) > OUTER_FACE + MARGIN or abs(y_world) > OUTER_FACE + MARGIN:
                outside += 1
            elif room and (room[0] + MARGIN < x_world < room[1] - MARGIN
                           and room[2] + MARGIN < y_world < room[3] - MARGIN):
                sealed += 1
    unknown = w * h - free - occ

    print(f'map           : {base}.yaml  (mode {mode}, image {os.path.basename(image)})')
    if mode != 'trinary':
        print('  WARNING: not trinary mode; free/occupied counts assume 254 / 0 pixels')
    print(f'size          : {w} x {h} cells at {res} m = {w * res:.2f} x {h * res:.2f} m')
    print(f'origin        : ({ox:.3f}, {oy:.3f}) in the robot map frame')
    print(f'known area    : {(free + occ) * cell:.2f} m2  (free {free * cell:.2f} m2, '
          f'occupied {occ * cell:.2f} m2), unknown {unknown * cell:.2f} m2')
    if col_max < 0:
        print('known region  : none (the map is empty)')
    else:
        x0, x1 = ox + col_min * res, ox + (col_max + 1) * res
        y0, y1 = oy + (h - 1 - row_max) * res, oy + (h - row_min) * res
        print(f'known region  : x {x0:.2f}..{x1:.2f}, y {y0:.2f}..{y1:.2f} m (map frame) '
              f'= {x1 - x0:.2f} x {y1 - y0:.2f} m')
        print(f'                world x {x0 + sx:.2f}..{x1 + sx:.2f}, y {y0 + sy:.2f}..{y1 + sy:.2f} '
              f'(start {sx}, {sy}); the maze is x and y -{OUTER_FACE}..{OUTER_FACE}')
    if maze:
        area = REACHABLE_FREE_M2[maze]
        print(f'coverage      : free {free * cell:.2f} / reachable free floor {area} m2 '
              f'= {100.0 * free * cell / area:.1f} %')
        print(f'outside maze  : {outside} known cells ({outside * cell:.2f} m2) beyond the outer walls '
              f'(should be 0: the lidar cannot see out)')
        if room:
            print(f'sealed room   : {sealed} known cells ({sealed * cell:.2f} m2) inside maze_2\'s sealed room '
                  f'(should be 0)')
    png = base + '_view.png'
    with open(png, 'wb') as f:
        f.write(make_png(w, h, pixels))
    print(f'picture       : {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
