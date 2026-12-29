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

"""Keep committed project material free of machine-specific home directories."""

from pathlib import Path
import subprocess


REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
FORBIDDEN_PATH_MARKERS = (
    b'/' + b'home/',
    b'/' + b'Users/',
    b'\\' + b'Users\\',
)


def test_tracked_files_do_not_embed_private_home_paths():
    tracked = subprocess.check_output(
        ['git', '-C', str(REPOSITORY_ROOT), 'ls-files', '-z'])
    offenders = []
    for raw_path in tracked.split(b'\0'):
        if not raw_path:
            continue
        path = REPOSITORY_ROOT / raw_path.decode('utf-8')
        if not path.is_file():
            continue
        contents = path.read_bytes()
        if any(marker in contents for marker in FORBIDDEN_PATH_MARKERS):
            offenders.append(str(raw_path, 'utf-8'))
    assert not offenders, f'machine-specific home paths found in: {offenders}'
