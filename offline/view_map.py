#!/usr/bin/env python3
"""Shows the map and the path written by lidar_map_offline.

    view_map.py recording.bin            reads recording.bin.map.ply and recording.bin.trajectory.csv
    view_map.py recording.bin --save map.png     writes a picture instead of opening a window
    view_map.py --ply a.ply --trajectory a.csv   the files by name

The window is interactive: the 3D view can be rotated with the mouse, every view zoomed and panned.
Needs numpy and matplotlib. The map is in the frame of the first scan: x to the right, y up, z forward
(metres); the colour is the height (y).
"""
import argparse
import csv
import sys

import numpy as np


def read_ply(path):
    """the vertices of a PLY written by lidar_map_offline (binary little endian, float properties and uchar colours)"""
    with open(path, 'rb') as f:
        count = 0
        fields = []
        while True:
            line = f.readline().decode('ascii').strip()
            if line.startswith('element vertex'):
                count = int(line.split()[2])
            elif line.startswith('property'):
                _, kind, name = line.split()
                fields.append((name, {'float': '<f4', 'uchar': 'u1'}[kind]))
            elif line == 'end_header':
                break
            elif line == '':
                raise ValueError('not a PLY file: ' + path)
        return np.frombuffer(f.read(), dtype=np.dtype(fields), count=count)


def read_trajectory(path):
    """the path: the corrected poses when the file has them (lidar_map_offline --close-loops), else the estimated ones"""
    with open(path) as f:
        rows = [r for r in csv.DictReader(f) if r['outcome'] in ('accepted', 'first')]
    corrected = bool(rows) and rows[0].get('corrected_x_mm', '') != ''
    prefix = 'corrected' if corrected else 'pose'
    get = lambda key: np.array([float(r[key]) for r in rows])
    return {'t': get('seconds'), 'x': get(prefix + '_x_mm') / 1000, 'y': get(prefix + '_y_mm') / 1000,
            'z': get(prefix + '_z_mm') / 1000, 'yaw': get(prefix + '_yaw_deg'), 'corrected': corrected}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('recording', nargs='?', help='the recording given to lidar_map_offline')
    parser.add_argument('--ply')
    parser.add_argument('--trajectory')
    parser.add_argument('--save', help='write the picture to this file instead of opening a window')
    parser.add_argument('--slice', type=float, default=0.15, help='half height of the slice in the floor plan, metres')
    parser.add_argument('--point-size', type=float, default=None)
    args = parser.parse_args()
    ply = args.ply or (args.recording + '.map.ply' if args.recording else None)
    trajectory = args.trajectory or (args.recording + '.trajectory.csv' if args.recording else None)
    if ply is None:
        parser.error('give the recording or --ply')

    import matplotlib
    if args.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    v = read_ply(ply)
    path = read_trajectory(trajectory) if trajectory else None
    size = args.point_size or max(1.0, min(14.0, 60000.0 / max(len(v), 1)))
    colour = dict(c=v['y'], cmap='viridis', s=size)

    fig = plt.figure(figsize=(17, 13))
    grid = fig.add_gridspec(3, 3, width_ratios=[1.25, 1.25, 1.0], height_ratios=[1, 1, 0.75])

    top = fig.add_subplot(grid[:2, :2])
    sc = top.scatter(v['x'], v['z'], **colour)
    if path is not None:
        top.plot(path['x'], path['z'], 'r-', lw=1.2, label='path of the sensor (corrected)' if path['corrected'] else 'path of the sensor')
        top.plot(path['x'][0], path['z'][0], 'o', color='lime', ms=9, mec='k', label='start')
        top.plot(path['x'][-1], path['z'][-1], 's', color='red', ms=8, mec='k', label='end')
        top.legend(loc='upper right')
    top.set_title(f'from above: {len(v)} voxels (x right, z forward, metres), colour = height')
    top.set_aspect('equal'); top.grid(alpha=0.3)
    fig.colorbar(sc, ax=top, shrink=0.6, label='height y (m)')

    ax3 = fig.add_subplot(grid[0, 2], projection='3d')
    ax3.scatter(v['x'], v['z'], v['y'], **{**colour, 's': size * 0.6})
    if path is not None:
        ax3.plot(path['x'], path['z'], path['y'], 'r-', lw=1)
    ax3.set_xlabel('x'); ax3.set_ylabel('z'); ax3.set_zlabel('y (up)')
    ax3.set_title('3D (drag to rotate)')
    spans = [np.ptp(v['x']), np.ptp(v['z']), np.ptp(v['y'])]
    ax3.set_box_aspect(spans)

    plan = fig.add_subplot(grid[1, 2])
    cut = np.abs(v['y']) < args.slice
    plan.scatter(v['x'][cut], v['z'][cut], c='k', s=size)
    if path is not None:
        plan.plot(path['x'], path['z'], 'r-', lw=1)
    plan.set_title(f'floor plan: only the voxels within {args.slice * 100:.0f} cm of the height of the sensor')
    plan.set_aspect('equal'); plan.grid(alpha=0.3)

    front = fig.add_subplot(grid[2, 0])
    front.scatter(v['x'], v['y'], **colour)
    front.set_title('from the front (x right, y up): the height of the walls, floor and ceiling')
    front.set_aspect('equal'); front.grid(alpha=0.3)
    side = fig.add_subplot(grid[2, 1])
    side.scatter(v['z'], v['y'], **colour)
    side.set_title('from the side (z forward, y up)')
    side.set_aspect('equal'); side.grid(alpha=0.3)
    if path is not None:
        rise = fig.add_subplot(grid[2, 2])
        rise.plot(path['t'], path['y'] * 100, label='height of the sensor (cm)')
        rise.plot(path['t'], path['yaw'] / 3.6, label='yaw / 3.6 (deg)', alpha=0.6)
        rise.set_title('pose over time'); rise.set_xlabel('seconds'); rise.legend(); rise.grid(alpha=0.3)

    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=110)
        print('written', args.save)
    else:
        plt.show()


if __name__ == '__main__':
    sys.exit(main())
