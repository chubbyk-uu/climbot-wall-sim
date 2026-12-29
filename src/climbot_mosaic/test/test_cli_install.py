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

"""Hold the executable-file contract required by ``ros2 run``."""

import os
from pathlib import Path


def test_installed_program_sources_are_executable():
    scripts = Path(__file__).parents[1] / 'scripts'
    expected = {
        'build_initial_projection',
        'build_local_matches',
        'build_overlap_candidates',
        'build_pose_graph',
        'build_wall_mosaic',
        'evaluate_diagnostic_mosaic',
        'inspect_diagnostic_mosaic',
        'preflight_diagnostic_coverage',
        'summarize_archive_content',
        'validate_mosaic_inputs',
    }
    assert {path.name for path in scripts.iterdir()} == expected
    for name in expected:
        path = scripts / name
        assert os.access(path, os.X_OK), f'{path} is not executable'
        assert path.read_bytes().startswith(b'#!/usr/bin/env python3\n')
