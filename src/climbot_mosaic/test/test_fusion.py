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

"""Small deterministic geometry tests for tiled mosaic fusion."""

import json
import os
from types import SimpleNamespace

import climbot_mosaic.fusion as fusion
from climbot_mosaic.fusion import (
    _process_tree_pss_bytes,
    _tasks,
    _tile_count,
    _tile_seam_adjacencies,
    _tiles_from_raw,
    _write_raw_tile,
    build_wall_mosaic,
    common_grid,
    encode_uncertainty,
    feather_map,
    FUSION_BASE_MEMORY_GB,
    FUSION_WORKER_MEMORY_MB,
    FusionError,
    hard_cut_ownership,
    interior_distance_map,
    RenderFrame,
    RenderGrid,
    resolve_jobs,
)
from climbot_mosaic.mosaic_inputs import FrameKey
import cv2
import numpy as np
import pytest


def _frame(index, bbox):
    return RenderFrame(FrameKey('run', index), f'{index}.png',
                       (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
                       bbox, (0.0, 0.0), (0.001, 0.001, 0.001))


def test_projection_scale_is_applied_about_the_frame_center():
    matrix = fusion._correction_matrix((0.01, -0.02, np.pi / 2), (2, 3), 1.1)
    np.testing.assert_allclose(matrix @ [2, 3, 1], [2.01, 2.98, 1], atol=1e-12)
    np.testing.assert_allclose(matrix @ [3, 3, 1], [2.01, 4.08, 1], atol=1e-12)


def test_scaled_graph_with_null_uncertainty_is_refused_cleanly(tmp_path, monkeypatch):
    key = {'source_run_id': 'run', 'frame_index': 0}
    label = {'wall_heading_rad': 0,
             'camera_pose': {'pose': {'position': {'x': 0, 'y': 0}}}}
    inputs = SimpleNamespace(frames=[SimpleNamespace(key=FrameKey('run', 0), label=label)])
    documents = {
        'pose_graph.json': {'pose_graph_format_version': 2, 'input_summary': {}},
        'initial_poses.json': {'poses': [{**key, 'x_m': 0, 'y_m': 0, 'wall_heading_rad': 0}]},
        'optimized_poses.json': {'poses': [{**key, 'projection_scale': 1,
                                           'correction': {}, 'posterior_std': None}]},
    }
    for name, document in documents.items():
        (tmp_path / name).write_text(json.dumps(document))
    monkeypatch.setattr(fusion, 'input_summary', lambda inputs: {})
    with pytest.raises(FusionError, match='posterior uncertainty'):
        fusion.read_pose_graph(tmp_path, inputs, (None,))


def test_common_grid_covers_both_pose_variants_exactly():
    grid = common_grid((_frame(0, (0.0, 0.0, 1.0, 1.0)),),
                       (_frame(0, (-0.1, 0.2, 1.1, 1.2)),), 0.1, 16)
    assert (grid.min_x_m, grid.min_y_m) == pytest.approx((-0.1, 0.0))
    assert grid.max_x_m >= 1.1 and grid.max_y_m >= 1.2
    assert (grid.width_px, grid.height_px) == (12, 12)


def test_feather_is_symmetric_and_has_full_weight_center():
    values = feather_map(20, 10, 0.2)
    np.testing.assert_array_equal(values, np.flipud(values))
    np.testing.assert_array_equal(values, np.fliplr(values))
    assert values[5, 10] == pytest.approx(1.0)
    assert 0.0 < values[0, 0] < 1.0


def test_hard_cut_prefers_interior_source_and_keeps_stable_ties():
    distance = interior_distance_map(7, 5)
    np.testing.assert_array_equal(distance, np.flipud(distance))
    np.testing.assert_array_equal(distance, np.fliplr(distance))
    owner = np.asarray(((3.0, 4.0), (2.0, 5.0)), np.float32)
    candidate = np.asarray(((4.0, 4.0), (1.0, 6.0)), np.float32)
    np.testing.assert_array_equal(
        hard_cut_ownership(owner, candidate),
        ((True, False), (False, True)))
    with pytest.raises(FusionError, match='share a shape'):
        hard_cut_ownership(owner, candidate[:, :1])


def test_hard_cut_seams_include_internal_and_tiled_neighbours():
    grid = RenderGrid(0.0, 0.0, 0.004, 0.004, 0.001, 4, 4, 2)
    owner = np.asarray(((1, 2), (3, 3)), np.uint16)
    rows, columns, axes = _tile_seam_adjacencies(
        owner, 0, 2, grid, np.asarray((1, 2), np.uint16), None)
    assert set(zip(rows.tolist(), columns.tolist(), axes.tolist())) == {
        (1, 1, 0),  # boundary from the preceding tile
        (0, 2, 0),  # internal horizontal owner transition
        (0, 2, 1),  # internal vertical owner transition
        (0, 3, 1),
    }


def test_spatial_task_index_preserves_exact_intersection_and_frame_order():
    grid = RenderGrid(-0.2, -0.1, 0.83, 0.77, 0.01, 103, 87, 16)
    frames = tuple(_frame(index, bbox) for index, bbox in enumerate((
        (-0.2, -0.1, -0.04, 0.06),
        (-0.0400000000001, 0.0599999999999, 0.4, 0.33),
        (0.39, 0.32, 0.83, 0.77),
        (0.1, -0.05, 0.11, 0.76),
    )))
    for _, row, column, candidates, _ in _tasks('initial', grid, frames, frames):
        top = grid.max_y_m - row * grid.resolution_m
        bottom = grid.max_y_m - min(row + grid.tile_size_px, grid.height_px) * grid.resolution_m
        left = grid.min_x_m + column * grid.resolution_m
        right = grid.min_x_m + min(
            column + grid.tile_size_px, grid.width_px) * grid.resolution_m
        expected = tuple(index for index, frame in enumerate(frames)
                         if frame.bbox_xy_m[2] > left and frame.bbox_xy_m[0] < right and
                         frame.bbox_xy_m[3] > bottom and frame.bbox_xy_m[1] < top)
        assert candidates == expected


def test_worker_image_cache_is_byte_bounded(tmp_path, monkeypatch):
    first = tmp_path / 'first.png'
    second = tmp_path / 'second.png'
    assert cv2.imwrite(str(first), np.full((4, 4), 10, np.uint8))
    assert cv2.imwrite(str(second), np.full((4, 4), 20, np.uint8))
    monkeypatch.setattr(fusion, '_WORKER_IMAGE_CACHE_BYTES', 16)
    grid = RenderGrid(0.0, 0.0, 0.004, 0.004, 0.001, 4, 4, 16)
    fusion._init_worker((), (), grid, 4, 4)
    np.testing.assert_array_equal(fusion._image(str(first)), np.full((4, 4), 10, np.uint8))
    np.testing.assert_array_equal(fusion._image(str(second)), np.full((4, 4), 20, np.uint8))
    assert list(fusion._WORKER_IMAGES) == [str(second)]
    assert fusion._WORKER_IMAGE_CACHE_USED_BYTES == 16


def test_resource_and_grid_contracts_reject_invalid_values():
    with pytest.raises(FusionError, match='resolution'):
        common_grid((_frame(0, (0.0, 0.0, 1.0, 1.0)),), (), 0.0)
    # A budget that cannot cover the run's fixed cost plus one worker falls
    # back to a single worker and says so. It does not refuse: the fixed cost
    # was fitted on the largest mosaic here, so a small job would be turned
    # away for memory it never uses. Nor does it pretend to have obeyed the
    # budget, which is what returning 1 in silence amounted to.
    for budget in (0.1, FUSION_BASE_MEMORY_GB):
        with pytest.warns(RuntimeWarning, match='soft budget'):
            assert resolve_jobs(None, budget) == 1
    # Beyond that the budget pays per worker, and the machine bounds the rest.
    processors = os.cpu_count() or 1
    assert resolve_jobs(64, 1024.0) == processors
    assert resolve_jobs(2, 1024.0) == 2
    generous = FUSION_BASE_MEMORY_GB + 10 * FUSION_WORKER_MEMORY_MB / 1024.0
    assert resolve_jobs(None, generous) == min(10, processors)


def test_preview_size_contract_rejects_too_small_panels(tmp_path):
    with pytest.raises(FusionError, match='preview_max_side_px'):
        build_wall_mosaic(
            tmp_path / 'result', tmp_path / 'work', None, None,
            0.001, 1, 1.0, preview_max_side_px=511)


def test_ctrl_c_removes_atomic_staging_and_rebuildable_cache(tmp_path, monkeypatch):
    frame = _frame(0, (0.0, 0.0, 0.004, 0.004))
    grid = RenderGrid(0.0, 0.0, 0.004, 0.004, 0.001, 4, 4, 16)
    monkeypatch.setattr(fusion, 'project_inputs', lambda _inputs: object())
    monkeypatch.setattr(fusion, 'read_pose_graph',
                        lambda _path, _inputs, _projections: ((frame,), (frame,)))
    monkeypatch.setattr(fusion, 'common_grid',
                        lambda _initial, _optimized, _resolution: grid)

    def interrupted_pool(*_arguments):
        raise KeyboardInterrupt

    output = tmp_path / 'result'
    work = tmp_path / 'work'
    inputs = SimpleNamespace(camera=SimpleNamespace(width=4, height=4))
    with pytest.raises(KeyboardInterrupt):
        build_wall_mosaic(
            output, work, inputs, tmp_path / 'graph', 0.001, 1, 1.0,
            render_pool_factory=interrupted_pool)
    assert not output.exists()
    assert not tuple(tmp_path.glob('.result.tmp-*'))
    assert not tuple(work.glob('fusion-*'))


def test_uncertainty_encoding_has_precision_range_and_explicit_nodata():
    encoded = encode_uncertainty(np.asarray((0.0, 0.001, 1.0, np.nan), np.float32))
    np.testing.assert_array_equal(encoded, (0, 100, 65534, 65535))


def test_process_tree_memory_sampler_observes_current_process():
    assert _process_tree_pss_bytes(os.getpid()) > 0


def test_raw_auxiliary_tile_cache_preserves_tile_order(tmp_path):
    grid = RenderGrid(0.0, 0.0, 0.02, 0.017, 0.001, 20, 17, 16)
    path = tmp_path / 'tiles.dat'
    descriptor = os.open(path, os.O_RDWR | os.O_CREAT | os.O_TRUNC, 0o600)
    try:
        tile_bytes = grid.tile_size_px ** 2 * np.dtype(np.uint16).itemsize
        os.ftruncate(descriptor, _tile_count(grid) * tile_bytes)
        for index, (row, column) in enumerate(((0, 0), (0, 16), (16, 0), (16, 16))):
            _write_raw_tile(
                descriptor, np.full((16, 16), index + 1, np.uint16), grid, row, column)
    finally:
        os.close(descriptor)
    tiles = tuple(_tiles_from_raw(path, np.dtype(np.uint16), grid))
    assert [int(tile[0, 0]) for tile in tiles] == [1, 2, 3, 4]
