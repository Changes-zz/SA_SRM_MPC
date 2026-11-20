"""Plot recorded robot and obstacle paths and sampled center distance."""
import argparse
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('episode'); args = parser.parse_args()
    path = Path(args.episode)
    odom = list(csv.DictReader((path/'odom.csv').open()))
    rows = list(csv.DictReader((path/'obstacle_distances.csv').open()))
    if not odom or not rows: raise ValueError('missing robot or obstacle observations')
    fig, (ax, distance) = plt.subplots(1, 2, figsize=(12, 4.5))
    ax.plot([float(x['x']) for x in odom], [float(x['y']) for x in odom], label='robot')
    for name in sorted({x['id'] for x in rows}):
        group = [x for x in rows if x['id'] == name]
        ax.plot([float(x['obstacle_x']) for x in group], [float(x['obstacle_y']) for x in group], label=name)
        closest = min(group, key=lambda x: float(x['center_distance']))
        ax.scatter([float(closest['robot_x']), float(closest['obstacle_x'])],
                   [float(closest['robot_y']), float(closest['obstacle_y'])], s=20)
        t0 = float(group[0]['obstacle_stamp'])
        distance.plot([float(x['obstacle_stamp'])-t0 for x in group],
                      [float(x['center_distance']) for x in group], label=name)
    ax.set(xlabel='world x (m)', ylabel='world y (m)', title='Recorded paths')
    ax.axis('equal'); ax.grid(); ax.legend()
    distance.axhline(.5, color='red', linestyle='--', label='0.5 m collision envelope')
    distance.set(xlabel='simulation time from first observation (s)', ylabel='sampled center distance (m)')
    distance.grid(); distance.legend()
    fig.tight_layout()
    output = path/'r3_scene.png'
    if output.exists(): raise FileExistsError(output)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == '__main__': main()
