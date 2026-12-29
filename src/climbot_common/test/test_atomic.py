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

"""A summary is published whole or not at all, in one byte-stable form."""

import json

from climbot_common.atomic import json_text, write_json
import pytest


def test_documents_are_rendered_in_one_stable_form():
    text = json_text({'b': 1, 'a': [2, 3]})
    assert text == '{\n  "a": [\n    2,\n    3\n  ],\n  "b": 1\n}\n'


def test_a_not_a_number_is_refused_rather_than_written():
    """A not-a-number reads back as a number and compares false against every threshold."""
    with pytest.raises(ValueError):
        json_text({'scale_error_ppm': float('nan')})


def test_writing_publishes_the_document_and_leaves_no_temporary(tmp_path):
    path = write_json(tmp_path / 'summary.json', {'status': 'completed'})
    assert json.loads(path.read_text(encoding='utf-8')) == {'status': 'completed'}
    assert [entry.name for entry in tmp_path.iterdir()] == ['summary.json']


def test_a_refused_document_leaves_the_previous_file_intact(tmp_path):
    path = write_json(tmp_path / 'summary.json', {'status': 'completed'})
    with pytest.raises(ValueError):
        write_json(path, {'status': float('inf')})
    assert json.loads(path.read_text(encoding='utf-8')) == {'status': 'completed'}
    assert [entry.name for entry in tmp_path.iterdir()] == ['summary.json']


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__]))
