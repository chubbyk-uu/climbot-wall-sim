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
Recover the acceptance domain from the frozen task instead of from an operator.

The gate asks whether every feature pixel inside the inspection region was
photographed.  While that region arrived as four numbers on a command line, the
person running the checker chose what the run would be judged against, and a
joint mosaic made of two archives could be judged against a region belonging to
neither.  So the region is walked out of the evidence itself:

    mosaic manifest -> processed runs -> source archives -> frozen task

Every link is checked by hash.  A processed run whose manifest digest is not
among the ones the mosaic recorded did not go into that mosaic, and an archive
whose digest is not the one the processed run recorded is not the archive that
run came from.  Either way the answer is a refusal, not a region.
"""

import json
import math
from pathlib import Path
from typing import Any

from climbot_common.hashing import sha256_file
from climbot_mosaic.stage_provenance import (
    STAGE_PROVENANCE_FILENAME,
    STAGE_PROVENANCE_FORMAT_VERSION,
)


class EvidenceChainError(Exception):
    """Raised when the chain from mosaic back to frozen task cannot be closed."""


def _document(path: Path, description: str) -> dict[str, Any]:
    try:
        document = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError) as error:
        raise EvidenceChainError(f'{description} is unreadable: {error}') from error
    if not isinstance(document, dict):
        raise EvidenceChainError(f'{description} is not a JSON object.')
    return document


def _polygon(points: Any, description: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(points, list) or len(points) < 3:
        raise EvidenceChainError(f'{description} needs at least three points.')
    polygon = []
    for point in points:
        if not isinstance(point, dict):
            raise EvidenceChainError(f'{description} has a non-object point.')
        try:
            x, y = float(point['x']), float(point['y'])
        except (KeyError, TypeError, ValueError) as error:
            raise EvidenceChainError(
                f'{description} has a point without an x and a y.') from error
        # A NaN vertex compares false against every bound, so a region built
        # from one excuses the whole wall while reporting that it checked it.
        if not math.isfinite(x) or not math.isfinite(y):
            raise EvidenceChainError(f'{description} has a non-finite point.')
        polygon.append((x, y))
    return tuple(polygon)


def _waypoints(points: Any, description: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(points, list) or len(points) < 2:
        raise EvidenceChainError(f'{description} needs at least two poses.')
    result = []
    for pose in points:
        position = pose.get('position') if isinstance(pose, dict) else None
        if not isinstance(position, dict):
            raise EvidenceChainError(f'{description} contains a pose without a position.')
        try:
            x, y = float(position['x']), float(position['y'])
        except (KeyError, TypeError, ValueError) as error:
            raise EvidenceChainError(f'{description} contains an invalid position.') from error
        if not math.isfinite(x) or not math.isfinite(y):
            raise EvidenceChainError(f'{description} contains a non-finite position.')
        result.append((x, y))
    return tuple(result)


def _archive_for_run(archive_root: Path, run_id: str) -> Path:
    matches = sorted(archive_root.glob(f'*/r*_{run_id}/manifest.json'))
    if len(matches) != 1:
        raise EvidenceChainError(
            f'archive root holds {len(matches)} archives for run {run_id}, expected exactly one.')
    return matches[0]


def resolve_frozen_tasks(mosaic_dir: Path, input_runs: tuple[Path, ...],
                         archive_root: Path) -> dict[str, Any]:
    """
    Walk a finished mosaic back to the frozen tasks that produced its frames.

    The processed-run directories have to be named because a mosaic manifest
    deliberately records run identity without host paths.  Naming the wrong one
    is caught: the set of processing-manifest digests must equal the set the
    mosaic recorded, so a run that was not in this mosaic cannot supply the
    region this mosaic is judged against.
    """
    mosaic = _document(mosaic_dir / 'mosaic_manifest.json', 'mosaic manifest')
    summary = mosaic.get('input_summary')
    if not isinstance(summary, dict):
        raise EvidenceChainError('mosaic manifest has no input summary.')
    recorded = summary.get('processing_manifest_sha256')
    if not isinstance(recorded, list) or not recorded:
        raise EvidenceChainError('mosaic manifest records no processed-run digests.')
    if not input_runs:
        raise EvidenceChainError('no processed run was named for the mosaic.')

    tasks = []
    seen = []
    for run in input_runs:
        manifest_path = Path(run).resolve() / 'processing_manifest.json'
        if not manifest_path.is_file():
            raise EvidenceChainError(f'processed run has no processing manifest: {run}.')
        digest = sha256_file(manifest_path)
        seen.append(digest)
        processing = _document(manifest_path, 'processing manifest')
        source = processing.get('source_archive')
        if not isinstance(source, dict):
            raise EvidenceChainError('processing manifest names no source archive.')
        run_id, expected = source.get('run_id'), source.get('manifest_sha256')
        if not isinstance(run_id, str) or not isinstance(expected, str):
            raise EvidenceChainError('source archive record is incomplete.')
        archive_path = _archive_for_run(Path(archive_root).resolve(), run_id)
        if sha256_file(archive_path) != expected:
            raise EvidenceChainError(
                f'archive {run_id} does not match the digest its processed run recorded.')
        archive = _document(archive_path, 'archive manifest')
        task = archive.get('task')
        if not isinstance(task, dict):
            raise EvidenceChainError(f'archive {run_id} carries no frozen task snapshot.')
        try:
            footprint = (float(task['detection_width_m']), float(task['detection_length_m']),
                         float(task['detection_forward_offset_m']))
        except (KeyError, TypeError, ValueError) as error:
            raise EvidenceChainError(
                f'archive {run_id} task snapshot has no camera footprint.') from error
        waypoints = _waypoints(task.get('waypoints'), 'frozen task waypoints')
        segment_types = task.get('segment_types')
        if not isinstance(segment_types, list) or len(segment_types) + 1 != len(waypoints) or \
                any(not isinstance(kind, int) for kind in segment_types):
            raise EvidenceChainError('frozen task segment types do not match its waypoints.')
        sweep_direction = task.get('sweep_direction')
        if sweep_direction not in (1, 2):
            raise EvidenceChainError('frozen task has an unsupported sweep direction.')
        tasks.append({
            'task_id': task.get('task_id'),
            'source_run_id': run_id,
            'archive_manifest_sha256': expected,
            'processing_manifest_sha256': digest,
            'coverage_region_m': _polygon(task.get('coverage_region'), 'frozen coverage region'),
            'motion_region_m': _polygon(task.get('motion_region'), 'frozen motion region'),
            'camera_footprint_m': footprint,
            'sweep_direction': sweep_direction,
            'waypoints_m': waypoints,
            'segment_types': tuple(segment_types),
        })

    if sorted(seen) != sorted(recorded):
        raise EvidenceChainError(
            'the processed runs named are not the ones this mosaic was built from.')
    return {'tasks': tuple(tasks)}


def _artifacts(section: Any) -> list[tuple[str, str]]:
    """Collect (name, digest) pairs from an inputs or outputs section."""
    found = []
    if isinstance(section, dict):
        values = section.values()
    elif isinstance(section, list):
        values = section
    else:
        return found
    for value in values:
        if isinstance(value, dict) and isinstance(value.get('name'), str) \
                and isinstance(value.get('sha256'), str):
            found.append((value['name'], value['sha256']))
        elif isinstance(value, (dict, list)):
            found.extend(_artifacts(list(value.values()) if isinstance(value, dict) else value))
    return found


def _verify_published_outputs(stage: str, directory: Path,
                              record: dict[str, Any]) -> list[tuple[str, str]]:
    """Rehash a stage's declared products instead of trusting its JSON record."""
    outputs = _artifacts(record.get('outputs'))
    if not outputs:
        raise EvidenceChainError(f'stage {stage} declares no output artifacts.')
    seen: set[str] = set()
    for name, expected in outputs:
        if name in seen:
            raise EvidenceChainError(f'stage {stage} declares duplicate output {name}.')
        seen.add(name)
        if Path(name).name != name:
            raise EvidenceChainError(f'stage {stage} declares an unsafe output name {name}.')
        path = directory / name
        if not path.is_file():
            raise EvidenceChainError(f'stage {stage} output {name} is absent.')
        if sha256_file(path) != expected:
            raise EvidenceChainError(
                f'stage {stage} output {name} no longer matches its provenance record.')
    return outputs


def verify_manifest_outputs(manifest_path: Path) -> dict[str, Any]:
    """Verify every byte count and digest recorded by a mosaic manifest."""
    manifest_path = Path(manifest_path)
    manifest = _document(manifest_path, 'mosaic manifest')
    outputs = manifest.get('outputs')
    if not isinstance(outputs, dict) or not outputs:
        raise EvidenceChainError('mosaic manifest records no output products.')
    verified = {}
    for name, declaration in outputs.items():
        if not isinstance(name, str) or Path(name).name != name or \
                not isinstance(declaration, dict):
            raise EvidenceChainError('mosaic manifest has an invalid output declaration.')
        expected_digest, expected_bytes = declaration.get('sha256'), declaration.get('bytes')
        if not isinstance(expected_digest, str) or not isinstance(expected_bytes, int):
            raise EvidenceChainError(f'mosaic output {name} has no digest and byte count.')
        path = manifest_path.parent / name
        if not path.is_file():
            raise EvidenceChainError(f'mosaic output {name} is absent.')
        if path.stat().st_size != expected_bytes or sha256_file(path) != expected_digest:
            raise EvidenceChainError(
                f'mosaic output {name} no longer matches the mosaic manifest.')
        verified[name] = {'bytes': expected_bytes, 'sha256': expected_digest}
    return verified


def verify_inspection_tiles(summary_path: Path) -> int:
    """Rehash every native inspection tile pinned by an inspection summary."""
    summary_path = Path(summary_path)
    summary = _document(summary_path, 'diagnostic inspection summary')
    features = summary.get('features')
    if not isinstance(features, list):
        raise EvidenceChainError('diagnostic inspection summary records no feature list.')
    verified = 0
    seen: set[str] = set()
    for feature in features:
        if not isinstance(feature, dict):
            raise EvidenceChainError('diagnostic inspection summary has a malformed feature.')
        tiles = feature.get('native_tiles', [])
        if not isinstance(tiles, list):
            raise EvidenceChainError('diagnostic inspection summary has malformed native tiles.')
        for tile in tiles:
            if not isinstance(tile, dict):
                raise EvidenceChainError('diagnostic inspection summary has a malformed tile.')
            name, expected_bytes, expected_digest = (
                tile.get('file'), tile.get('bytes'), tile.get('sha256'))
            if not isinstance(name, str) or Path(name).is_absolute() or '..' in Path(name).parts:
                raise EvidenceChainError('diagnostic inspection summary has an unsafe tile path.')
            if name in seen:
                raise EvidenceChainError(f'diagnostic inspection tile {name} is duplicated.')
            seen.add(name)
            path = summary_path.parent / name
            if not path.is_file() or not isinstance(expected_bytes, int) or \
                    not isinstance(expected_digest, str):
                raise EvidenceChainError(f'diagnostic inspection tile {name} is incomplete.')
            if path.stat().st_size != expected_bytes or sha256_file(path) != expected_digest:
                raise EvidenceChainError(
                    f'diagnostic inspection tile {name} no longer matches its summary.')
            verified += 1
    return verified


def verify_stage_chain(stage_directories: dict[str, Path], *,
                       required_stages: tuple[str, ...] | None = None,
                       required_links: tuple[tuple[str, str, str], ...] | None = None,
                       require_traceable: bool = False) -> dict[str, Any]:
    """
    Read each stage's own provenance and check that the links between them hold.

    The optional required topology turns the generic checker into a formal
    evidence gate.  In both modes, declared products are rehashed from disk;
    comparing two declarations that happen to repeat the same stale digest is
    not evidence that either file still contains those bytes.
    """
    records: dict[str, dict[str, Any]] = {}
    for stage, directory in stage_directories.items():
        path = Path(directory) / STAGE_PROVENANCE_FILENAME
        if not path.is_file():
            raise EvidenceChainError(
                f'stage {stage} published no provenance record; it predates the chain '
                'and cannot be cited.')
        record = _document(path, f'{stage} provenance')
        if record.get('stage_provenance_format_version') != STAGE_PROVENANCE_FORMAT_VERSION:
            raise EvidenceChainError(f'stage {stage} has an unsupported provenance format.')
        if record.get('stage') != stage:
            raise EvidenceChainError(
                f'stage directory named {stage} contains provenance for {record.get("stage")}.')
        if require_traceable and record.get('git', {}).get('traceable') is not True:
            raise EvidenceChainError(
                f'stage {stage} was not produced from a traceable source tree.')
        records[stage] = record

    if required_stages is not None and set(records) != set(required_stages):
        missing = sorted(set(required_stages) - set(records))
        extra = sorted(set(records) - set(required_stages))
        raise EvidenceChainError(
            f'formal stage set is incomplete or unexpected; missing={missing}, extra={extra}.')

    produced: dict[str, tuple[str, str]] = {}
    for stage, record in records.items():
        directory = Path(stage_directories[stage])
        for name, digest in _verify_published_outputs(stage, directory, record):
            if name in produced:
                other = produced[name][0]
                raise EvidenceChainError(
                    f'output artifact {name} is ambiguously produced by {other} and {stage}.')
            produced[name] = (stage, digest)

    links = []
    for stage, record in records.items():
        inputs = _artifacts(record.get('inputs'))
        input_names = [name for name, _ in inputs]
        if len(input_names) != len(set(input_names)):
            raise EvidenceChainError(f'stage {stage} declares a duplicate input artifact name.')
        for name, digest in inputs:
            if name not in produced:
                continue
            upstream, expected = produced[name]
            if digest != expected:
                raise EvidenceChainError(
                    f'{stage} read a different {name} than {upstream} published; '
                    'the chain is broken between them.')
            links.append({'artifact': name, 'from': upstream, 'to': stage, 'sha256': digest})
    links = sorted(links, key=lambda link: (link['from'], link['to'], link['artifact']))
    if required_links is not None:
        actual = {(link['from'], link['to'], link['artifact']) for link in links}
        expected = set(required_links)
        if actual != expected or len(actual) != len(links):
            raise EvidenceChainError(
                'formal stage links are incomplete or unexpected; '
                f'missing={sorted(expected - actual)}, extra={sorted(actual - expected)}.')
    return {'stages': records, 'links': links}
