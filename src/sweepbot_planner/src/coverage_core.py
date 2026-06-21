#!/usr/bin/env python3
"""ROS-independent cellular coverage helpers.

The decomposition is a raster form of vertical trapezoidal decomposition: a
new slab starts whenever the number of free-space intervals in a map column
changes.  Connected free components inside every slab become coverage cells.
"""
from dataclasses import dataclass
import math
from collections import deque


@dataclass
class CoverageRegion:
    region_id: int
    cells: set

    @property
    def centroid(self):
        count = max(1, len(self.cells))
        return (
            sum(cell[0] for cell in self.cells) / count,
            sum(cell[1] for cell in self.cells) / count,
        )


def _column_interval_count(free, width, height, x):
    count = 0
    inside = False
    for y in range(height):
        available = free[y * width + x]
        if available and not inside:
            count += 1
        inside = available
    return count


def _components_in_slab(free, width, height, left, right):
    remaining = {
        (x, y)
        for x in range(left, right + 1)
        for y in range(height)
        if free[y * width + x]
    }
    components = []
    while remaining:
        seed = remaining.pop()
        component = {seed}
        stack = [seed]
        while stack:
            x, y = stack.pop()
            for neighbor in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                nx, ny = neighbor
                if left <= nx <= right and 0 <= ny < height and neighbor in remaining:
                    remaining.remove(neighbor)
                    component.add(neighbor)
                    stack.append(neighbor)
        components.append(component)
    return components


def decompose_free_space(free, width, height, min_area_cells=1, max_slab_width=0):
    """Return obstacle-free slab components covering all retained free cells."""
    if not free or width <= 0 or height <= 0:
        return []
    counts = [_column_interval_count(free, width, height, x) for x in range(width)]
    slabs = []
    start = 0
    for x in range(1, width):
        topology_changed = counts[x] != counts[x - 1]
        width_reached = max_slab_width > 0 and x - start >= max_slab_width
        if topology_changed or width_reached:
            slabs.append((start, x - 1))
            start = x
    slabs.append((start, width - 1))

    raw = []
    tiny = []
    for left, right in slabs:
        for component in _components_in_slab(free, width, height, left, right):
            (raw if len(component) >= min_area_cells else tiny).append(component)

    # Do not silently lose narrow reachable space. Attach tiny fragments to a
    # touching retained region; keep them standalone when no neighbor exists.
    for fragment in tiny:
        touching = []
        for index, region in enumerate(raw):
            if any(
                (x - 1, y) in region or (x + 1, y) in region
                or (x, y - 1) in region or (x, y + 1) in region
                for x, y in fragment
            ):
                touching.append(index)
        if touching:
            target = max(touching, key=lambda index: len(raw[index]))
            raw[target].update(fragment)
        else:
            raw.append(fragment)
    return [CoverageRegion(i, cells) for i, cells in enumerate(raw)]


def _runs(values):
    values = sorted(values)
    if not values:
        return []
    result = []
    start = previous = values[0]
    for value in values[1:]:
        if value != previous + 1:
            result.append((start, previous))
            start = value
        previous = value
    result.append((start, previous))
    return result


def boustrophedon_path(region, lane_step=1, sample_step=1, turn_inset=0):
    """Generate a clipped Z path along the region's longer bounding-box axis."""
    if not region.cells:
        return []
    min_x = min(x for x, _ in region.cells)
    max_x = max(x for x, _ in region.cells)
    min_y = min(y for _, y in region.cells)
    max_y = max(y for _, y in region.cells)
    if max_x - min_x > max_y - min_y:
        transposed = CoverageRegion(
            region.region_id, {(y, x) for x, y in region.cells}
        )
        return [
            (y, x)
            for x, y in _vertical_boustrophedon(
                transposed, lane_step, sample_step, turn_inset
            )
        ]
    return _vertical_boustrophedon(region, lane_step, sample_step, turn_inset)


def _vertical_boustrophedon(region, lane_step, sample_step, turn_inset):
    lane_step = max(1, int(lane_step))
    sample_step = max(1, int(sample_step))
    turn_inset = max(0, int(turn_inset))
    min_x = min(x for x, _ in region.cells)
    max_x = max(x for x, _ in region.cells)
    span = max_x - min_x
    lane_count = max(1, int(math.ceil((span + 1) / lane_step)))
    covered_span = (lane_count - 1) * lane_step
    offset = max(0, (span - covered_span) // 2)
    lane_xs = [min_x + offset + index * lane_step for index in range(lane_count)]

    result = []
    upward = True
    for x in lane_xs:
        runs = _runs(y for cx, y in region.cells if cx == x)
        if not upward:
            runs.reverse()
        for low, high in runs:
            if high - low >= 2 * turn_inset:
                low += turn_inset
                high -= turn_inset
            elif turn_inset:
                low = high = (low + high) // 2
            ys = range(low, high + 1, sample_step) if upward else range(high, low - 1, -sample_step)
            points = [(x, y) for y in ys]
            terminal = (x, high if upward else low)
            if not points or points[-1] != terminal:
                points.append(terminal)
            if result and points and _manhattan(result[-1], points[0]) > 1:
                connector = _path_inside_region(result[-1], points[0], region.cells)
                result.extend(connector[1:-1])
            result.extend(points)
        upward = not upward
    return remove_consecutive_duplicates(result)


def _manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _path_inside_region(start, goal, allowed):
    queue = deque([start])
    parent = {start: None}
    while queue:
        current = queue.popleft()
        if current == goal:
            path = []
            while current is not None:
                path.append(current)
                current = parent[current]
            return list(reversed(path))
        x, y = current
        for neighbor in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if neighbor in allowed and neighbor not in parent:
                parent[neighbor] = current
                queue.append(neighbor)
    return [start, goal]


def held_karp_order(costs, start_costs=None):
    """Exact open-path TSP order; no return edge is added."""
    n = len(costs)
    if n == 0:
        return []
    start_costs = start_costs or [0.0] * n
    dp = {(1 << j, j): (start_costs[j], (j,)) for j in range(n)}
    for size in range(2, n + 1):
        next_dp = {}
        for mask in range(1, 1 << n):
            if mask.bit_count() != size:
                continue
            for end in range(n):
                if not mask & (1 << end):
                    continue
                previous_mask = mask ^ (1 << end)
                candidates = []
                for previous in range(n):
                    state = dp.get((previous_mask, previous))
                    if state is not None and math.isfinite(costs[previous][end]):
                        candidates.append((state[0] + costs[previous][end], state[1] + (end,)))
                if candidates:
                    next_dp[(mask, end)] = min(candidates, key=lambda item: item[0])
        dp.update(next_dp)
    full = (1 << n) - 1
    options = [state for (mask, _), state in dp.items() if mask == full]
    return list(min(options, key=lambda item: item[0])[1]) if options else []


def nearest_neighbor_order(costs, start_costs=None):
    n = len(costs)
    if n == 0:
        return []
    start_costs = start_costs or [0.0] * n
    current = min(range(n), key=lambda i: start_costs[i])
    order = [current]
    remaining = set(range(n)) - {current}
    while remaining:
        current = min(remaining, key=lambda i: costs[current][i])
        remaining.remove(current)
        order.append(current)
    return order


def remove_consecutive_duplicates(cells):
    result = []
    for cell in cells:
        if not result or result[-1] != cell:
            result.append(cell)
    return result
