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

"""Real launch and bidirectional bridge acceptance, with isolated DDS domain."""

from pathlib import Path
import subprocess
import sys
import uuid

import pytest


@pytest.mark.parametrize('mode', ['fixed_pressure', 'fan_ode'])
def test_pressure_bridge_and_all_live_fault_inputs(tmp_path, mode):
    """No mocked transport: require actual ROS commands and pressure messages."""
    tool = Path(__file__).resolve().parents[3] / 'tools/validate_vacuum_bridge.py'
    log = Path('/tmp') / ('climbot_s4_bridge_test_' + uuid.uuid4().hex + '.log')
    with log.open('w') as stream:
        result = subprocess.run([sys.executable, str(tool), '--mode', mode, '--output',
                                 str(tmp_path / 'evidence')], stdout=stream,
                                stderr=subprocess.STDOUT, timeout=90)
    assert result.returncode == 0, (
        f'Bridge acceptance failed; inspect {log}: {log.read_text()[-3000:]}')
