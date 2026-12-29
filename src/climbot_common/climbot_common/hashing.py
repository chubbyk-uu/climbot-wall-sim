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

"""One definition of the digest that ties a stage's output to the next stage's input."""

import hashlib

#: Large enough that hashing a multi-gigabyte mosaic is bound by the disk
#: rather than by Python, small enough not to matter for a manifest.
_CHUNK_BYTES = 1 << 20


def sha256_bytes(payload):
    """Return the hex digest of a bytes-like payload."""
    return hashlib.sha256(payload).hexdigest()


def sha256_file(path):
    """Return the hex digest of a file, read in chunks so size does not matter."""
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(_CHUNK_BYTES), b''):
            digest.update(chunk)
    return digest.hexdigest()
