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

"""Publish a JSON document whole or not at all, in one byte-stable form."""

import json
import os
from pathlib import Path
from uuid import uuid4


def json_text(document):
    """
    Render a document the one way every manifest in this repository renders it.

    ``allow_nan=False`` matters more than it looks: a NaN written here reads
    back as a number and compares false against everything, which is how an
    unusable bound can travel through a summary looking like a measurement.
    """
    return json.dumps(document, ensure_ascii=False, allow_nan=False,
                      indent=2, sort_keys=True) + '\n'


def write_json(path, document):
    """Write a JSON document atomically, leaving no partial file behind."""
    path = Path(path)
    temporary = path.with_name(f'.{path.name}.tmp-{uuid4().hex}')
    try:
        with open(temporary, 'w', encoding='utf-8') as handle:
            handle.write(json_text(document))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    return path
