#!/usr/bin/env python3
# Copyright 2026 jerry
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""
Regenerate the ``QMainWindow State`` blob in coverage.rviz.

RViz stores the dock layout as ``QMainWindow::saveState()`` hex and restores it
by matching each dock's ``objectName``, which it sets to the panel name listed
under ``Panels``. Without the blob Qt splits the left column evenly.

Editing the layout by hand in RViz and saving the config would work too, but
that rewrites the whole file including every display and comment. This writes
only the one line.

Usage::

    QT_QPA_PLATFORM=offscreen python3 make_rviz_window_state.py [--write]

Without ``--write`` it prints the blob and the resulting dock heights so the
split can be checked before it is committed. Requires PyQt5, which is not a
package dependency: this is a maintenance tool, not part of the build.

A width smaller than a panel's own minimum is silently clamped by Qt -- the
Displays tree refuses to go below roughly 364 px -- so the width here is a
request, not a guarantee. The heights are the point of the file.
"""

import argparse
import pathlib
import re
import sys

from PyQt5.QtCore import QByteArray, Qt
from PyQt5.QtWidgets import (
    QApplication, QDockWidget, QMainWindow, QToolBar, QWidget)

# Top to bottom in the left dock. These must match the ``Name`` fields under
# ``Panels`` in coverage.rviz: Qt restores a dock by objectName and silently
# ignores one it cannot find.
PANELS = ['Displays', 'Coverage Task']

# Displays needs room for the display tree; the remainder belongs to the
# operator panel. Tool Properties is intentionally omitted from the default
# config and can be added from RViz's Panels menu when needed.
HEIGHTS = [300, 464]
# Measured, not derived. This window has no menu bar or status bar and RViz's
# does, so Qt restores a column about 22 px wider than the number saved here.
# 342 lands on the 364 px the left dock occupies without a saved state, which
# keeps this change about the vertical split and nothing else.
WIDTH = 342

WINDOW = (1200, 850)
CONFIG = pathlib.Path(__file__).resolve().parent.parent / 'rviz' / 'coverage.rviz'


def build(width, heights):
    """Return a QMainWindow laid out the way RViz lays out this config."""
    window = QMainWindow()
    window.resize(*WINDOW)
    window.setCentralWidget(QWidget())

    # RViz's tool toolbar is part of the saved state; recreating it keeps the
    # restored state from dropping the toolbar row.
    toolbar = QToolBar('Tools')
    toolbar.setObjectName('Tools')
    window.addToolBar(Qt.TopToolBarArea, toolbar)

    docks = []
    for name in PANELS:
        dock = QDockWidget(name, window)
        dock.setObjectName(name)
        dock.setWidget(QWidget())
        window.addDockWidget(Qt.LeftDockWidgetArea, dock)
        if docks:
            window.splitDockWidget(docks[-1], dock, Qt.Vertical)
        docks.append(dock)

    window.show()
    QApplication.processEvents()
    window.resizeDocks(docks, [width] * len(docks), Qt.Horizontal)
    window.resizeDocks(docks, heights, Qt.Vertical)
    QApplication.processEvents()
    return window, docks


def restored_heights(blob):
    """Lay the blob back out, so what is committed is what was measured."""
    window, docks = build(WIDTH, HEIGHTS)
    assert window.restoreState(QByteArray.fromHex(blob.encode())), \
        'the generated state does not restore'
    QApplication.processEvents()
    return [(dock.objectName(), dock.width(), dock.height()) for dock in docks]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--write', action='store_true',
        help='replace the QMainWindow State line in coverage.rviz')
    arguments = parser.parse_args()

    # Kept in a name on purpose: an unreferenced QApplication is collected
    # immediately and every widget after it fails to construct.
    application = QApplication([])
    assert application is not None
    window, _ = build(WIDTH, HEIGHTS)
    blob = bytes(window.saveState().toHex()).decode()

    for name, width, height in restored_heights(blob):
        print('{:16s} {}x{}'.format(name, width, height), file=sys.stderr)

    if not arguments.write:
        print(blob)
        return 0

    text = CONFIG.read_text()
    replaced, count = re.subn(
        r'  QMainWindow State: .*', '  QMainWindow State: ' + blob, text)
    if count != 1:
        print(
            'expected exactly one QMainWindow State line in {}, found {}'
            .format(CONFIG, count), file=sys.stderr)
        return 1
    CONFIG.write_text(replaced)
    print('updated {}'.format(CONFIG), file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
