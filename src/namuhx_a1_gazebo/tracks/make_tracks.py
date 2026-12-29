#!/usr/bin/env python3
"""Build a Gazebo world, a Nav2 map and a centerline from each tracks/<name>/track.yaml.

  python3 make_tracks.py                 Build every track
  python3 make_tracks.py circle_track    Build the named tracks only
  python3 make_tracks.py --list          List tracks
  python3 make_tracks.py --check         Fail if a generated file is out of date

The world and the map come from the same shapes, so they always agree.
The Small House launcher fixes the output names (small_house.world, home2.*) and the
start pose: A1 spawns at (0, 0) facing +x. See README.md for the track.yaml format.
"""

import argparse
from collections import deque
from math import atan2, ceil, cos, floor, hypot, pi, radians, sin
from pathlib import Path
import sys
from xml.sax.saxutils import quoteattr

import yaml

ROOT = Path(__file__).resolve().parent
RESOLUTION = 0.05       # Map cell size [m]
MARGIN = 0.5            # Unknown border around the map [m]
START_CLEARANCE = 0.35  # Keep this radius around the spawn point empty [m]
MIN_THICKNESS = 0.1     # Thinner walls could leave holes in the map [m]
RING_SEGMENTS = 72
PATH_STEP = 0.05        # Distance between centerline points [m]
FREE, OCCUPIED, UNKNOWN = 254, 0, 205
COLORS = {
    'gray': (0.35, 0.38, 0.42),
    'orange': (0.85, 0.35, 0.19),
    'blue': (0.22, 0.45, 0.75),
    'green': (0.30, 0.58, 0.35),
}


class TrackError(ValueError):
    """The track.yaml file describes a map that A1 cannot use."""


# --- Shapes -----------------------------------------------------------------
# A shape has distance(x, y) to its surface (negative inside), bounds() for its extent,
# and parts() for the world. To support a new shape, write one class and add it to SHAPES.

class Cylinder:
    def __init__(self, center, radius):
        self.x, self.y = pair(center, 'center')
        self.radius = positive(radius, 'radius', MIN_THICKNESS / 2)

    def distance(self, x, y):
        return hypot(x - self.x, y - self.y) - self.radius

    def bounds(self):
        r = self.radius
        return self.x - r, self.y - r, self.x + r, self.y + r

    def parts(self, height):
        yield (f'<cylinder><radius>{self.radius:.4f}</radius>'
               f'<length>{height}</length></cylinder>', self.x, self.y, 0.0)


class Box:
    def __init__(self, center, size, yaw_deg=0):
        self.x, self.y = pair(center, 'center')
        self.sx, self.sy = (positive(v, 'size', MIN_THICKNESS) for v in pair(size, 'size'))
        self.yaw = radians(number(yaw_deg, 'yaw_deg'))

    def distance(self, x, y):
        dx, dy = x - self.x, y - self.y
        c, s = cos(self.yaw), sin(self.yaw)
        ox = abs(c * dx + s * dy) - self.sx / 2
        oy = abs(c * dy - s * dx) - self.sy / 2
        return hypot(max(ox, 0), max(oy, 0)) + min(max(ox, oy), 0)

    def bounds(self):
        c, s = abs(cos(self.yaw)), abs(sin(self.yaw))
        hx, hy = (c * self.sx + s * self.sy) / 2, (s * self.sx + c * self.sy) / 2
        return self.x - hx, self.y - hy, self.x + hx, self.y + hy

    def parts(self, height):
        yield (f'<box><size>{self.sx:.4f} {self.sy:.4f} {height}</size></box>',
               self.x, self.y, self.yaw)


class Ring:
    """A circular wall. Radius is measured to its inner face."""

    def __init__(self, center, radius, thickness=0.1):
        self.x, self.y = pair(center, 'center')
        self.radius = positive(radius, 'radius')
        self.thickness = positive(thickness, 'thickness', MIN_THICKNESS)

    def distance(self, x, y):
        r = hypot(x - self.x, y - self.y)
        return max(self.radius - r, r - self.radius - self.thickness)

    def bounds(self):
        r = self.radius + self.thickness
        return self.x - r, self.y - r, self.x + r, self.y + r

    def parts(self, height):
        middle = self.radius + self.thickness / 2
        length = 2 * (self.radius + self.thickness) * sin(pi / RING_SEGMENTS) + 0.02
        for k in range(RING_SEGMENTS):
            a = 2 * pi * k / RING_SEGMENTS
            yield (f'<box><size>{self.thickness:.4f} {length:.4f} {height}</size></box>',
                   self.x + middle * cos(a), self.y + middle * sin(a), a)


class CylinderCircle:
    """Equally spaced cylinders on a circle."""

    def __init__(self, center, circle_radius, count, radius, start_deg=0):
        cx, cy = pair(center, 'center')
        circle_radius = positive(circle_radius, 'circle_radius')
        if type(count) is not int or count < 1:
            raise TrackError('count must be a positive integer')
        start = radians(number(start_deg, 'start_deg'))
        angles = [start + 2 * pi * k / count for k in range(count)]
        self.items = [Cylinder([cx + circle_radius * cos(a), cy + circle_radius * sin(a)], radius)
                      for a in angles]

    def distance(self, x, y):
        return min(item.distance(x, y) for item in self.items)

    def bounds(self):
        return enclose(item.bounds() for item in self.items)

    def parts(self, height):
        for item in self.items:
            yield from item.parts(height)


SHAPES = {'cylinder': Cylinder, 'box': Box, 'ring': Ring, 'cylinder_circle': CylinderCircle}


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not abs(value) < 1e6:
        raise TrackError(f'{name} must be a number, got {value!r}')
    return float(value)


def positive(value, name, minimum=0.0):
    value = number(value, name)
    if value <= 0 or value < minimum:
        raise TrackError(f'{name} must be at least {minimum} and above 0, got {value}')
    return value


def pair(value, name):
    if not isinstance(value, list) or len(value) != 2:
        raise TrackError(f'{name} must be [x, y], got {value!r}')
    return number(value[0], name), number(value[1], name)


def enclose(bounds):
    x0, y0, x1, y1 = zip(*bounds)
    return min(x0), min(y0), max(x1), max(y1)


# --- Track definition --------------------------------------------------------

class Item:
    """One shapes entry: its geometry plus the options shared by every shape."""

    def __init__(self, entry):
        if not isinstance(entry, dict):
            raise TrackError(f'Each shape must be a mapping, got {entry!r}')
        options = dict(entry)
        kind = options.pop('type', None)
        if kind not in SHAPES:
            raise TrackError(f'Unknown type {kind!r}. Use one of {", ".join(SHAPES)}')
        self.name = str(options.pop('name', kind))
        self.height = positive(options.pop('height', 0.5), 'height')
        self.mapped = options.pop('mapped', True)
        if not isinstance(self.mapped, bool):
            raise TrackError('mapped must be true or false')
        color = options.pop('color', 'gray')
        if color not in COLORS:
            raise TrackError(f'Unknown color {color!r}. Use one of {", ".join(COLORS)}')
        self.color = COLORS[color]
        try:
            self.shape = SHAPES[kind](**options)
        except TypeError as error:
            raise TrackError(f'{self.name}: {error}') from None
        except TrackError as error:
            raise TrackError(f'{self.name}: {error}') from None


def load(folder):
    data = yaml.safe_load((folder / 'track.yaml').read_text(encoding='utf-8'))
    if not isinstance(data, dict) or not isinstance(data.get('shapes'), list) or not data['shapes']:
        raise TrackError('track.yaml needs a non-empty shapes list')
    if unknown := set(data) - {'description', 'shapes', 'centerline'}:
        raise TrackError(f'Unknown key: {", ".join(map(str, sorted(unknown, key=str)))}')
    items = [Item(entry) for entry in data['shapes']]
    names = [item.name for item in items]
    if len(names) != len(set(names)):
        raise TrackError('Give every shape a different name')
    return str(data.get('description', '')), items, data.get('centerline')


# --- Nav2 map ------------------------------------------------------------------

def occupancy(items):
    """Return width, height, origin and PGM pixels. Only space A1 can reach is free."""
    x0, y0, x1, y1 = enclose(item.shape.bounds() for item in items)
    x0, y0 = min(x0, 0) - MARGIN, min(y0, 0) - MARGIN
    x1, y1 = max(x1, 0) + MARGIN, max(y1, 0) + MARGIN
    # Align cells to the origin, so the same shape always falls on the same cells.
    left, bottom = floor(x0 / RESOLUTION), floor(y0 / RESOLUTION)
    width, height = ceil(x1 / RESOLUTION) - left, ceil(y1 / RESOLUTION) - bottom

    grid = [[UNKNOWN] * width for _ in range(height)]
    for item in items:
        bx0, by0, bx1, by1 = item.shape.bounds()
        for row in range(floor(by0 / RESOLUTION) - bottom, ceil(by1 / RESOLUTION) - bottom + 1):
            for col in range(floor(bx0 / RESOLUTION) - left, ceil(bx1 / RESOLUTION) - left + 1):
                x, y = (col + left + 0.5) * RESOLUTION, (row + bottom + 0.5) * RESOLUTION
                if item.shape.distance(x, y) <= 0:
                    if hypot(x, y) < START_CLEARANCE:
                        raise TrackError(f'{item.name} is within {START_CLEARANCE} m of the start')
                    if item.mapped:
                        grid[row][col] = OCCUPIED

    queue = deque([(-bottom, -left)])
    grid[-bottom][-left] = FREE
    while queue:
        row, col = queue.popleft()
        if row in (0, height - 1) or col in (0, width - 1):
            raise TrackError('The track is not closed: free space reaches the edge of the map')
        for r, c in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            if grid[r][c] == UNKNOWN:
                grid[r][c] = FREE
                queue.append((r, c))
    pixels = b''.join(bytes(row) for row in reversed(grid))  # PGM starts at the largest y.
    return width, height, (left * RESOLUTION, bottom * RESOLUTION), pixels


# --- Centerline ----------------------------------------------------------------

def centerline(entry):
    """Return a closed loop of (x, y, yaw), starting at the point nearest to the start pose."""
    if not isinstance(entry, dict) or set(entry) not in ({'center', 'radius'}, {'points'}):
        raise TrackError('centerline needs either center and radius, or points')
    if 'points' in entry:
        if not isinstance(entry['points'], list) or len(entry['points']) < 3:
            raise TrackError('centerline points needs at least three [x, y] corners')
        corners = [pair(p, 'centerline point') for p in entry['points']]
        loop = []
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
            count = max(1, round(hypot(bx - ax, by - ay) / PATH_STEP))
            loop += [(ax + (bx - ax) * k / count, ay + (by - ay) * k / count)
                     for k in range(count)]
    else:
        cx, cy = pair(entry['center'], 'centerline center')
        radius = positive(entry['radius'], 'centerline radius', 0.5)
        count = round(2 * pi * radius / PATH_STEP)
        loop = [(cx + radius * cos(2 * pi * k / count), cy + radius * sin(2 * pi * k / count))
                for k in range(count)]
    first = min(range(len(loop)), key=lambda k: hypot(*loop[k]))
    loop = loop[first:] + loop[:first]
    return [(x, y, atan2(ny - y, nx - x)) for (x, y), (nx, ny) in zip(loop, loop[1:] + loop[:1])]


# --- Gazebo world --------------------------------------------------------------

HEADER = """<?xml version="1.0" encoding="utf-8"?>
<!-- Generated by make_tracks.py. Edit track.yaml instead. -->
<sdf version="1.11">
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <physics name="5ms" type="ignored">
      <max_step_size>0.005</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
      <cast_shadows>false</cast_shadows>
    </light>
"""


def link(name, geometry, pose, color, collide=True):
    shape = f'<geometry>{geometry}</geometry>'
    collision = f'\n        <collision name="collision">{shape}</collision>' if collide else ''
    rgba = ' '.join(map(str, (*color, 1)))
    return f"""      <link name={quoteattr(name)}>
        <pose>{pose}</pose>{collision}
        <visual name="visual">{shape}
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>
"""


def model(name, links):
    return (f'    <model name={quoteattr(name)}>\n      <static>true</static>\n'
            f'{"".join(links)}    </model>\n')


def world(items):
    x0, y0, x1, y1 = enclose(item.shape.bounds() for item in items)
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 + 2, y1 - y0 + 2

    def plate(grow, thickness):
        return f'<box><size>{sx + grow:.4f} {sy + grow:.4f} {thickness}</size></box>'

    models = [
        # The contact checker treats a model named ground_plane as the floor.
        model('ground_plane', [link('floor', plate(0, 0.1), f'{cx:.4f} {cy:.4f} -0.05 0 0 0',
                                    (0.80, 0.80, 0.78))]),
        # The dashboard needs a HouseWall* model and hides it by default. This decorative
        # skirt fills that role, so the track walls themselves stay visible.
        model('HouseWall_skirt', [link('skirt', plate(0.4, 0.02),
                                       f'{cx:.4f} {cy:.4f} -0.12 0 0 0', (0.5, 0.5, 0.5), False)]),
    ]
    for item in items:
        models.append(model(f'track_{item.name}', [
            link(f'part_{k}', geometry, f'{x:.4f} {y:.4f} {item.height / 2} 0 0 {yaw:.6f}',
                 item.color)
            for k, (geometry, x, y, yaw) in enumerate(item.shape.parts(item.height))
        ]))
    return HEADER + ''.join(models) + '  </world>\n</sdf>\n'


# --- Command line ----------------------------------------------------------------

def build(folder):
    """Return every generated file for one track as {relative path: bytes}."""
    _, items, line = load(folder)
    width, height, (ox, oy), pixels = occupancy(items)
    settings = (f'image: home2.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
                f'origin: [{ox:.3f}, {oy:.3f}, 0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    files = {
        'worlds/small_house.world': world(items).encode(),
        'maps/home2.pgm': f'P5\n{width} {height}\n255\n'.encode() + pixels,
        'maps/home2.yaml': settings.encode(),
    }
    if line is not None:
        rows = ''.join(f'{x:.4f},{y:.4f},{yaw:.5f}\n' for x, y, yaw in centerline(line))
        files['paths/centerline.csv'] = ('x,y,yaw\n' + rows).encode()
    return files


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('tracks', nargs='*', help='Track folder names (default: all)')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--list', action='store_true', help='List tracks and exit')
    action.add_argument('--check', action='store_true', help='Compare files without writing')
    args = parser.parse_args()

    found = {path.parent.name: path.parent for path in sorted(ROOT.glob('*/track.yaml'))}
    if missing := [name for name in args.tracks if name not in found]:
        parser.error(f'No track.yaml for {", ".join(missing)}. Found: {", ".join(found) or "none"}')

    failed = False
    for name in args.tracks or found:
        folder = found[name]
        try:
            if args.list:
                print(f'{name}: {load(folder)[0]}')
                continue
            files = build(folder)
        except (TrackError, yaml.YAMLError) as error:
            print(f'{name}: {error}', file=sys.stderr)
            failed = True
            continue
        if args.check:
            stale = [path for path, content in files.items()
                     if not (folder / path).is_file() or (folder / path).read_bytes() != content]
            print(f'{name}: {"out of date: " + ", ".join(stale) if stale else "OK"}')
            failed |= bool(stale)
            continue
        for path, content in files.items():
            (folder / path).parent.mkdir(parents=True, exist_ok=True)
            (folder / path).write_bytes(content)
        print(f'{name}: built. Use it with: export A1_MAP_DIR="{folder}"')
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
