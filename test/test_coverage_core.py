import importlib.util
from pathlib import Path
import unittest


MODULE_PATH = (
    Path(__file__).parents[1]
    / "src"
    / "sweepbot_planner"
    / "src"
    / "coverage_core.py"
)
SPEC = importlib.util.spec_from_file_location("coverage_core", MODULE_PATH)
coverage_core = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(coverage_core)


class CoverageCoreTest(unittest.TestCase):
    def test_decomposition_preserves_every_free_cell(self):
        width, height = 12, 8
        free = [True] * (width * height)
        for y in range(2, 6):
            free[y * width + 5] = False
        expected = {
            (x, y)
            for y in range(height)
            for x in range(width)
            if free[y * width + x]
        }
        regions = coverage_core.decompose_free_space(
            free, width, height, min_area_cells=5, max_slab_width=4
        )
        actual = set().union(*(region.cells for region in regions))
        self.assertEqual(expected, actual)
        self.assertEqual(sum(map(len, (region.cells for region in regions))), len(actual))

    def test_region_paths_remain_collision_free(self):
        width, height = 10, 7
        free = [True] * (width * height)
        for y in range(1, 6):
            free[y * width + 4] = False
        regions = coverage_core.decompose_free_space(free, width, height, max_slab_width=3)
        for region in regions:
            path = coverage_core.boustrophedon_path(region, lane_step=2, sample_step=2)
            self.assertTrue(path)
            self.assertTrue(all(point in region.cells for point in path))

    def test_turn_inset_keeps_lane_ends_away_from_boundary(self):
        cells = {(x, y) for x in range(5) for y in range(10)}
        region = coverage_core.CoverageRegion(0, cells)
        path = coverage_core.boustrophedon_path(
            region, lane_step=2, sample_step=1, turn_inset=2
        )
        self.assertTrue(path)
        self.assertTrue(all(2 <= y <= 7 for _, y in path))

    def test_lane_layout_does_not_append_a_dense_boundary_lane(self):
        cells = {(x, y) for x in range(20) for y in range(30)}
        region = coverage_core.CoverageRegion(0, cells)
        path = coverage_core.boustrophedon_path(
            region, lane_step=9, sample_step=1, turn_inset=2
        )
        vertical_counts = {}
        for x, y in path:
            vertical_counts.setdefault(x, set()).add(y)
        full_lanes = sorted(x for x, ys in vertical_counts.items() if len(ys) >= 20)
        self.assertEqual(full_lanes, [0, 9, 18])

    def test_exact_tsp_returns_minimum_open_order(self):
        costs = [
            [0, 2, 9, 9],
            [2, 0, 2, 9],
            [9, 2, 0, 2],
            [9, 9, 2, 0],
        ]
        order = coverage_core.held_karp_order(costs, [0, 10, 10, 10])
        self.assertEqual(order, [0, 1, 2, 3])


if __name__ == "__main__":
    unittest.main()
