#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Draw docs/imu_axes.png: where the two IMUs sit on the board and where their axes point.

Outline, holes, connectors, the place and pad 1 of each IMU come from the KiCad board
file; names, quarter turns and places are those of board.h. The figure is only drawn
when pcb_check finds the two in agreement. Needs matplotlib. Reads the KiCad project
and writes docs/imu_axes.png in the firmware folder, nothing else.

    python docs/imu_axes.py [--pcb DIR]
"""
import argparse
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(FIRMWARE))
import pcb_check  # noqa: E402  (beside build.py)

COLOURS = ('#1f5f99', '#b5401f')
ARROW = 3.6  # mm


def turned(vector, quarters):
    x, y = vector
    for _ in range(quarters % 4):
        x, y = -y, x
    return x, y


def axis_name(vector):
    return {(1, 0): '+x', (-1, 0): '\u2212x', (0, 1): '+y', (0, -1): '\u2212y'}[vector]


def body_size(tree, reference):
    """Width and height (mm, footprint axes) of the package outline on F.Fab."""
    for footprint in pcb_check.nodes(tree, 'footprint'):
        properties = {item[1]: item[2] for item in pcb_check.nodes(footprint, 'property')}
        if properties.get('Reference') != reference:
            continue
        xs, ys = [], []
        for kind in ('fp_line', 'fp_rect', 'fp_poly'):
            for item in pcb_check.nodes(footprint, kind):
                if pcb_check.value(item, 'layer') != 'F.Fab':
                    continue
                points = [pcb_check.node(item, key) for key in ('start', 'end')]
                points += pcb_check.nodes(pcb_check.node(item, 'pts') or [], 'xy')
                for point in points:
                    if point:
                        xs.append(float(point[1]))
                        ys.append(float(point[2]))
        if xs:
            return max(xs) - min(xs), max(ys) - min(ys)
    raise ValueError('no package outline on F.Fab for ' + reference)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pcb', type=Path, default=FIRMWARE.parent / 'bird3-fc-pcb',
                        help='KiCad project folder of the board (only read)')
    args = parser.parse_args()
    project = args.pcb.resolve()

    messages = []
    if pcb_check.compare(FIRMWARE, project, HERE, report=messages.append):
        print('\n'.join(line for line in messages if line.startswith('FAIL')))
        raise SystemExit('board.h and the KiCad project disagree: no figure drawn')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

    tree = pcb_check.parse((project / (pcb_check.PROJECT + '.kicad_pcb')).read_text(encoding='utf-8'))
    board = pcb_check.Board(tree)
    pins, _unused, _reserved, facts = pcb_check.header_facts((FIRMWARE / 'board.h').read_text(encoding='utf-8'))
    half_x, half_y = board.size[0]/2, board.size[1]/2
    radius = 0.0
    for arc in pcb_check.nodes(tree, 'gr_arc'):
        if pcb_check.value(arc, 'layer') == 'Edge.Cuts':
            radius = max(radius, abs(float(pcb_check.node(arc, 'start')[1]) - float(pcb_check.node(arc, 'end')[1])))

    figure, axes = plt.subplots(figsize=(8.1, 8.6), dpi=100)
    axes.set_aspect('equal')
    axes.axis('off')
    axes.set_xlim(-half_x - 3.4, half_x + 3.4)
    axes.set_ylim(-half_y - 3.0, half_y + 3.0)
    figure.subplots_adjust(left=0.01, right=0.99, bottom=0.01, top=0.895)
    axes.add_patch(FancyBboxPatch((-half_x + radius, -half_y + radius), 2*(half_x - radius), 2*(half_y - radius),
                                  boxstyle=f'round,pad={radius}', fill=False, linewidth=2.5, edgecolor='#1d3a2f'))
    axes.plot([-0.5, 0.5], [0, 0], color='black', linewidth=1.5)
    axes.plot([0, 0], [-0.5, 0.5], color='black', linewidth=1.5)

    for reference, footprint in sorted(board.footprints.items()):
        x, y = footprint['place'][0]/1000, footprint['place'][1]/1000
        if reference.startswith('H'):
            try:
                diameter = float(str(footprint['value']).split()[0])
            except ValueError:
                diameter = 4.0
            axes.add_patch(Circle((x, y), diameter/2, fill=False, linewidth=1.5, edgecolor='#666666'))
        elif reference.startswith('J') and reference[1:].isdigit():
            name = reference + ' ' + str(footprint['value']).replace('J_', '').replace('_', ' ')
            if half_x - abs(x) < half_y - abs(y):
                axes.text(math.copysign(half_x + 1.7, x), y, name, rotation=90, ha='center', va='center',
                          fontsize=12, color='#444444')
            else:
                axes.text(x, math.copysign(half_y + 1.4, y), name, ha='center', va='center', fontsize=12, color='#444444')

    chips = []
    for index, reference in ((1, 'U2'), (2, 'U3')):
        footprint = board.footprints[reference]
        centre = (footprint['place'][0]/1000, footprint['place'][1]/1000)
        quarters = facts[f'B3_IMU{index}_QUARTERS']
        bus = next(row['function'].split('_')[0] for row in pins if row['signal'] == f'IMU{index}_SCK')
        chips.append((index, reference, footprint, centre, quarters, bus))
    upper = max(chips, key=lambda chip: chip[3][1])[0]

    for index, reference, footprint, centre, quarters, bus in chips:
        colour = COLOURS[index - 1]
        width, height = body_size(tree, reference)
        if round(footprint['rotation']/90) % 2:
            width, height = height, width
        axes.add_patch(Rectangle((centre[0] - width/2, centre[1] - height/2), width, height, facecolor='#e8e8e8',
                                 edgecolor=colour, linewidth=2))
        pad = footprint['pad_places']['1']
        # the dot sits a little inside the corner that holds pad 1
        axes.add_patch(Circle((centre[0] + 0.72*(pad[0]/1000 - centre[0]), centre[1] + 0.72*(pad[1]/1000 - centre[1])),
                              0.28, color=colour))
        directions = {'X': turned((1, 0), quarters), 'Y': turned((0, 1), quarters)}
        for letter, (dx, dy) in directions.items():
            axes.annotate('', xy=(centre[0] + ARROW*dx, centre[1] + ARROW*dy), xytext=centre,
                          arrowprops=dict(arrowstyle='-|>', linewidth=2.5, color=colour, mutation_scale=16))
            axes.text(centre[0] + (ARROW + 1.0)*dx, centre[1] + (ARROW + 1.0)*dy, letter, ha='center', va='center',
                      fontsize=15, fontweight='bold', color=colour)
        lines = [
            f'{reference}  {footprint["value"]}  (IMU {index}, {bus})',
            f'chip X = board {axis_name(directions["X"])}, chip Y = board {axis_name(directions["Y"])}',
            f'imu{index}_quarters = {quarters}, at ({centre[0]:+.2f}, {centre[1]:+.2f}) mm'.replace('-', '\u2212'),
        ]
        if index == upper:
            anchor_x = min(max(centre[0], -7.0), 7.0)
            rows = [centre[1] + offset for offset in (9.6, 8.3, 7.0)]
        else:
            anchor_x = min(max(centre[0] + 4.0, -2.0), 7.5)
            rows = [centre[1] - offset for offset in (4.6, 5.9, 7.2)]
        for row, line in zip(rows, lines):
            axes.text(anchor_x, row, line, ha='center', va='center', fontsize=10.5, color=colour)

    origin = (-half_x + 5.5, -half_y + 7.5)
    for (dx, dy), label in (((1, 0), '+x  nose'), ((0, 1), '+y  left')):
        axes.annotate('', xy=(origin[0] + 5.5*dx, origin[1] + 5.5*dy), xytext=origin,
                      arrowprops=dict(arrowstyle='-|>', linewidth=3, color='black', mutation_scale=18))
        axes.text(origin[0] + 6.4*dx - 1.0*dy, origin[1] + 7.0*dy, label, ha='left' if dx else 'center', va='center', fontsize=13)
    axes.text(origin[0] + 2.2, origin[1] - 1.5, 'board axes', ha='center', va='center', fontsize=11)

    axes.set_title(f'{facts["B3_BOARD_NAME"]}, component side seen from above: IMU places and sensing axes\n'
                   'dot = pad 1, + = centre of the board\n'
                   '+z of the board and of both chips points towards the viewer', fontsize=11.5, pad=6)
    target = HERE / 'imu_axes.png'
    figure.savefig(target, dpi=100, facecolor='white')
    print(target)


if __name__ == '__main__':
    main()
