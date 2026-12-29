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

"""One digest definition, so a stage's output hash matches the next stage's input hash."""

import hashlib

from climbot_common.hashing import sha256_bytes, sha256_file
import pytest


def test_file_and_bytes_digests_agree_with_hashlib(tmp_path):
    payload = b'diagnostic wall truth\n'
    path = tmp_path / 'payload.bin'
    path.write_bytes(payload)
    expected = hashlib.sha256(payload).hexdigest()
    assert sha256_bytes(payload) == expected
    assert sha256_file(path) == expected


def test_a_file_larger_than_one_chunk_is_read_whole(tmp_path):
    """Chunked reading is why manifests can hash a mosaic, so it has to be exact."""
    payload = bytes(range(256)) * 8192
    path = tmp_path / 'large.bin'
    path.write_bytes(payload)
    assert len(payload) > (1 << 20)
    assert sha256_file(path) == hashlib.sha256(payload).hexdigest()


def test_an_empty_file_hashes_rather_than_failing(tmp_path):
    path = tmp_path / 'empty.bin'
    path.write_bytes(b'')
    assert sha256_file(path) == hashlib.sha256(b'').hexdigest()


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__]))
