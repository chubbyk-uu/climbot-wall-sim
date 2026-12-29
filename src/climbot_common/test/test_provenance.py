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

"""What a provenance field claims has to be something a program checked."""

import subprocess

from climbot_common.provenance import DEFAULT_PATHSPECS, git_state, runtime_source_state
import pytest


def _repository(root):
    """Build a one-commit repository with source under src and notes under docs."""
    def run(*arguments):
        subprocess.run(['git'] + list(arguments), cwd=root, check=True,
                       capture_output=True, text=True)

    run('init', '--quiet')
    run('config', 'user.email', 'test@example.invalid')
    run('config', 'user.name', 'test')
    (root / 'src').mkdir()
    (root / 'docs').mkdir()
    (root / 'src' / 'module.py').write_text('value = 1\n', encoding='utf-8')
    run('add', 'src/module.py')
    run('commit', '--quiet', '-m', 'initial')
    return root


def test_clean_tree_is_traceable_and_says_what_it_checked(tmp_path):
    repository = _repository(tmp_path)
    state = git_state(path=repository)
    assert state['source_modified'] is False
    assert state['traceable'] is True
    assert state['checked_pathspecs'] == list(DEFAULT_PATHSPECS)
    assert len(state['commit']) == 40


def test_untracked_source_counts_as_modified(tmp_path):
    """A new uncommitted file changes the result, so it cannot read as clean."""
    repository = _repository(tmp_path)
    (repository / 'src' / 'added.py').write_text('value = 2\n', encoding='utf-8')
    state = git_state(path=repository)
    assert state['source_modified'] is True
    assert state['traceable'] is False


def test_the_generator_directory_is_inside_the_default_pathspec(tmp_path):
    """
    A summary generator lives in tools, and a pathspec of src alone reported it clean.

    That is exactly how a formal summary came to name a commit that could not
    have produced its own fields, so tools is part of the default.
    """
    repository = _repository(tmp_path)
    (repository / 'tools').mkdir()
    (repository / 'tools' / 'summarise.py').write_text('value = 3\n', encoding='utf-8')
    assert git_state(path=repository)['source_modified'] is True
    assert git_state(pathspecs=('src',), path=repository)['source_modified'] is False


def test_changes_outside_the_pathspec_do_not_mark_a_run_modified(tmp_path):
    repository = _repository(tmp_path)
    (repository / 'docs' / 'note.md').write_text('scratch\n', encoding='utf-8')
    assert git_state(path=repository)['source_modified'] is False


def test_a_directory_without_git_reports_nulls_rather_than_guessing(tmp_path):
    state = git_state(path=tmp_path / 'absent')
    assert state == {
        'commit': None, 'branch': None, 'source_modified': None,
        'checked_pathspecs': list(DEFAULT_PATHSPECS), 'traceable': False,
    }


def test_runtime_copy_must_match_the_committed_source(tmp_path):
    """A clean checkout with an old installed module must not be traceable."""
    from types import SimpleNamespace

    repository = _repository(tmp_path)
    source = repository / 'src/climbot_mosaic/climbot_mosaic/example.py'
    source.parent.mkdir(parents=True)
    source.write_text('revision = 2\n', encoding='utf-8')
    subprocess.run(['git', 'add', str(source)], cwd=repository, check=True)
    subprocess.run(['git', 'commit', '--quiet', '-m', 'module'], cwd=repository, check=True)
    old_copy = repository / 'installed/example.py'
    old_copy.parent.mkdir()
    old_copy.write_text('revision = 1\n', encoding='utf-8')
    state = runtime_source_state(
        path=repository,
        modules={'climbot_mosaic.example': SimpleNamespace(__file__=str(old_copy))},
        entrypoint='')
    assert git_state(path=repository)['traceable'] is True
    assert state['source_matches_commit'] is False


def test_new_runtime_module_keeps_its_digest_without_claiming_commit_identity(tmp_path):
    import hashlib
    from types import SimpleNamespace

    repository = _repository(tmp_path)
    source = repository / 'src/climbot_mosaic/climbot_mosaic/new_module.py'
    source.parent.mkdir(parents=True)
    source.write_text('revision = 1\n', encoding='utf-8')
    state = runtime_source_state(
        path=repository,
        modules={'climbot_mosaic.new_module': SimpleNamespace(__file__=str(source))},
        entrypoint='')
    assert state['source_matches_commit'] is False
    assert state['files'][0]['matches_commit'] is False
    assert state['files'][0]['sha256'] == hashlib.sha256(source.read_bytes()).hexdigest()


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__]))
