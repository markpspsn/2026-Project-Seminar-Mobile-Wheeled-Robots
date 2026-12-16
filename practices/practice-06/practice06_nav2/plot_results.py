"""Plot all five Webots trajectories in map coordinates."""

import argparse
import csv
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import matplotlib
matplotlib.use('Agg')
import matplotlib.patheffects as path_effects
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml

from practice06_nav2.experiment import PACKAGE


def plot(results, output):
    maps = Path(get_package_share_directory(PACKAGE)) / 'maps'
    info = yaml.safe_load((maps / 'digits_10.yaml').read_text())
    occupancy = np.asarray(Image.open(maps / info['image']))
    x0, y0, _ = info['origin']
    height, width = occupancy.shape
    size = info['resolution']
    extent = (x0, x0 + width * size, y0, y0 + height * size)
    figure, axes = plt.subplots(2, 3, figsize=(13.4, 8.7), layout='constrained')
    figure.suptitle('Вариант 10. Траектории пяти запусков Nav2', fontsize=17)
    for run, ax in enumerate(axes.flat, 1):
        if run == 6:
            ax.axis('off')
            break
        folder = results / f'run-{run:02d}'
        report = json.loads((folder / 'summary.json').read_text())
        with (folder / 'trajectory.csv').open() as file:
            data = list(csv.DictReader(file))
        points = np.asarray(report['route']['poses'])[:, :2]
        ax.imshow(occupancy, cmap='gray', vmin=0, vmax=255, extent=extent,
                  interpolation='nearest', alpha=0.78)
        ax.plot(*points.T, '--', color='#b46c19', linewidth=1.15, label='Целевой маршрут')
        ax.plot([float(s['x_m']) for s in data], [float(s['y_m']) for s in data],
                color='#084ea1', linewidth=2.05, label='Истинная траектория')
        ax.scatter(*points.T, s=17, color='#9b460b', edgecolor='white', linewidth=0.5,
                   zorder=4, label='Целевые точки')
        for number, (x, y) in enumerate(points, 1):
            ax.annotate(
                str(number), (x, y),
                xytext=(-5 if x > 1.4 else 5, -5 if y > 1.0 else 5),
                textcoords='offset points', ha='right' if x > 1.4 else 'left',
                va='top' if y > 1.0 else 'bottom', fontsize=8, color='#783e15', zorder=5,
                path_effects=[path_effects.withStroke(linewidth=1.8, foreground='white')],
            )
        status = 'успех' if report['success'] else 'ошибка'
        duration = f'{report["duration_s"]:.2f}'.replace('.', ',')
        ax.set(title=f'Запуск {run} · {duration} с · {status}',
               xlabel='X, м', ylabel='Y, м', aspect='equal',
               xlim=extent[:2], ylim=extent[2:])
        ax.set_xticks(range(-3, 4))
        ax.set_yticks(range(-3, 4))
        ax.grid(alpha=0.13)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    axes.flat[5].legend(handles, labels, loc='center', frameon=False, fontsize=12)
    figure.savefig(output, dpi=150, facecolor='white')
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plot(args.results, args.output)
