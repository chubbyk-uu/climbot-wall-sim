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

"""The actuator-facing watchdog must reject non-finite safety parameters."""

import subprocess

import pytest


BAD_NUMBERS = [
    ('command_timeout_s', '.nan'),
    ('command_timeout_s', '.inf'),
    ('publish_rate_hz', '.nan'),
    ('publish_rate_hz', '.inf'),
]


@pytest.mark.parametrize('name,value', BAD_NUMBERS)
def test_a_non_finite_safety_parameter_is_refused_at_startup(name, value):
    """A bad last-hop parameter must stop startup and identify itself."""
    result = subprocess.run(
        ['ros2', 'run', 'climbot_control', 'cmd_vel_watchdog_node',
         '--ros-args', '-p', '%s:=%s' % (name, value)],
        capture_output=True, text=True, timeout=30)
    assert result.returncode != 0, (
        '%s=%s was accepted; the wheel command watchdog is not fail-safe'
        % (name, value))
    output = result.stdout + result.stderr
    assert name in output or 'Watchdog timeout' in output, output[-500:]
    assert 'finite' in output, output[-500:]
