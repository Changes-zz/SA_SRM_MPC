"""Plot robot and observed obstacle traces from verify_interactive_demo.py."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    with (args.directory/'trajectory.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    def values(field):
        return np.array([float(r[field]) for r in rows])
    x, y, phase = values('x'), values('y'), values('phase')
    fig, ax = plt.subplots(figsize=(8, 5.5))
    for phase_id, name, color in [(0, 'Goal 1', '#0868ac'), (1, 'Goal 2', '#e66101')]:
        selected = phase == phase_id
        ax.plot(x[selected], y[selected], color=color, label=name)
    ax.plot(values('obstacle_x'), values('obstacle_y'), '--', color='#777777', label='Obstacle observations')
    ax.scatter([0, 4, 3], [0, 0, -1], marker='*', s=110, c=['black', '#0868ac', '#e66101'], zorder=5)
    ax.set(xlabel='World x (m)', ylabel='World y (m)', title='Gazebo demo: observed robot and obstacle')
    ax.axis('equal')
    ax.grid(alpha=.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(args.directory/'trajectory.png', dpi=160)


if __name__ == '__main__':
    main()
