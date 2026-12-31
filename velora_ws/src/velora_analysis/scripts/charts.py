#!/usr/bin/env python3
"""The same look for all the graphs, and the folder where they are saved."""
import os

import matplotlib
matplotlib.use('Agg')                          # draw to a file, no window needed
import matplotlib.pyplot as plt                # noqa: E402

RESULTS = os.path.expanduser('~/velora_results')
BURGUNDY, BLUE = '#9C2F52', '#2A78D6'
SHADES = ('#CF8CA3', '#A8456A', '#641E35')     # light to dark: short to long reach
INK, MUTED, GRID, IVORY = '#202126', '#69656A', '#E4DFDD', '#F1E8E5'

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 11, 'text.color': INK, 'axes.labelcolor': MUTED,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.edgecolor': GRID, 'axes.grid': True,
    'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True, 'axes.spines.top': False,
    'axes.spines.right': False, 'xtick.major.size': 0, 'ytick.major.size': 0, 'lines.linewidth': 2,
    'lines.solid_capstyle': 'round', 'legend.frameon': False})


def chart(title, subtitle, size=(9, 5.2)):
    figure, axes = plt.subplots(figsize=size, constrained_layout=True)
    axes.set_title(f'{title}\n', loc='left', fontsize=15, fontweight='bold')
    axes.text(0, 1.03, subtitle, transform=axes.transAxes, color=MUTED, fontsize=10.5)
    return figure, axes


def save(figure, name):
    os.makedirs(RESULTS, exist_ok=True)
    path = os.path.join(RESULTS, name)
    figure.savefig(path, dpi=150, facecolor='white')
    plt.close(figure)
    print(f'saved {path}')
