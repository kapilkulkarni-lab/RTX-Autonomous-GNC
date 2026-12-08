"""SEARCHING's path, from the repo's search planners (search_planners.py), chosen by the
`search_pattern` parameter. Field frame (ENU, meters). The coverage memory is a
camera_model.CoverageGrid marked with both cameras' projected footprints.

  lawnmower   (default) parallel rows (`search_rows_along`), row spacing from the down
              camera's footprint width across the rows; rows already covered are skipped,
              the rest are flown in order from the corner nearest the drone, entering each
              row at its nearer end
  inset_lawnmower  rows tiling the whole field (the flight area grown by wall_margin_m) with
              the fewest rows for the row spacing, each row at the center of its strip;
              row ends 0.6 x half the down footprint from the wall (never closer than
              wall_margin_m) so the corners are still seen at any yaw. A row is skipped only
              when its whole strip, wall to wall, is covered; the rest are flown starting
              with the row nearest the drone, each entered at its nearer end
  frontier    nearest unseen ground first, starting from the coverage memory
  zone_sweep  zones by distance from the current position (for comparison; it does not skip
              covered ground except to stop once the area is covered)
"""
import math
from typing import List, NamedTuple, Sequence, Tuple

import numpy as np

from gnc_offboard import search_planners as sp
from gnc_offboard.camera_model import CoverageGrid

PATTERNS = ('lawnmower', 'inset_lawnmower', 'frontier', 'zone_sweep')
ROWS_ALONG = ('x', 'y')
COVERED_GOAL = 0.995      # "covered" means 99.5% of the cells (the goal frontier uses)
INSET_END_FRACTION = 0.6  # inset rows end this fraction of half the footprint from the wall

Row = Tuple[Tuple[float, float], Tuple[float, float]]


def _cells_in(coverage: CoverageGrid, x0, x1, y0, y1):
    c = coverage.centres
    return (coverage.valid & (c[..., 0] >= x0) & (c[..., 0] <= x1)
            & (c[..., 1] >= y0) & (c[..., 1] <= y1))


def _covered(coverage: CoverageGrid, mask) -> bool:
    total = int(np.count_nonzero(mask))
    return total == 0 or np.count_nonzero(coverage.searched & mask) >= COVERED_GOAL * total


def area_covered(coverage: CoverageGrid, area: sp.Area) -> bool:
    return _covered(coverage, _cells_in(coverage, area.xmin, area.xmax, area.ymin, area.ymax))


def lawnmower_rows(area: sp.Area, start: Sequence[float], spacing_m: float,
                   rows_along: str = 'x') -> List[Row]:
    """The lawnmower's rows, in order from the corner nearest `start` (same rows as
    search_planners.lawnmower)."""
    if rows_along not in ROWS_ALONG:
        raise ValueError(f'search_rows_along must be x or y, got {rows_along!r}')
    cf = sp.CornerFrame(area, start, swap=(rows_along == 'y'))
    return [(cf.to_field(0.0, v), cf.to_field(cf.U, v))
            for v in sp._row_positions(cf.V, spacing_m)]


def row_covered(coverage: CoverageGrid, row: Row, swath_m: float) -> bool:
    """A row is covered when its swath (the row line +- swath_m / 2) is covered."""
    (ax, ay), (bx, by) = row
    half = swath_m / 2.0
    if abs(ay - by) < 1e-9:          # row along x
        mask = _cells_in(coverage, min(ax, bx), max(ax, bx), ay - half, ay + half)
    else:                            # row along y
        mask = _cells_in(coverage, ax - half, ax + half, min(ay, by), max(ay, by))
    return _covered(coverage, mask)


def lawnmower_skipping(area: sp.Area, start: Sequence[float], coverage: CoverageGrid,
                       spacing_m: float, rows_along: str) -> List[Tuple[float, float]]:
    """Lawnmower without the rows already covered; each row entered at its nearer end."""
    path, cur = [], tuple(start)
    for row in lawnmower_rows(area, start, spacing_m, rows_along):
        if row_covered(coverage, row, spacing_m):
            continue
        a, b = row
        if math.dist(cur, b) < math.dist(cur, a):
            a, b = b, a
        path += [a, b]
        cur = b
    return sp.simplify(path)


class InsetRow(NamedTuple):
    """One inset_lawnmower row: its two ends, its position across the rows, and the strip
    it covers across the rows (lo, hi). Across = field y for rows along x, field x for y."""
    row: Row
    across: float
    strip: Tuple[float, float]


def _field_of(area: sp.Area, wall_margin_m: float) -> sp.Area:
    m = wall_margin_m
    return sp.Area(area.xmin - m, area.xmax + m, area.ymin - m, area.ymax + m)


def _order_from_nearest(rows: List[InsetRow], across: float, v0: float,
                        v1: float) -> List[InsetRow]:
    """The row nearest `across` first, then on toward the farther wall (field span v0..v1);
    rows on the near side of the first one, if any, last, nearest first."""
    rows = sorted(rows, key=lambda r: r.across)
    if not rows:
        return []
    k = min(range(len(rows)), key=lambda i: (abs(rows[i].across - across), i))
    if across - v0 <= v1 - across:
        return rows[k:] + rows[:k][::-1]
    return rows[:k + 1][::-1] + rows[k + 1:]


def _spans(field: sp.Area, rows_along: str):
    """(along-row span, across-row span) of the field."""
    if rows_along == 'x':
        return (field.xmin, field.xmax), (field.ymin, field.ymax)
    return (field.ymin, field.ymax), (field.xmin, field.xmax)


def inset_lawnmower_rows(area: sp.Area, start: Sequence[float], footprint_m: float,
                         spacing_m: float, wall_margin_m: float,
                         rows_along: str = 'x') -> List[InsetRow]:
    """inset_lawnmower's rows, starting with the row nearest `start`.

    The field (the flight area grown by wall_margin_m) is cut across the rows into the fewest
    equal strips no wider than spacing_m, n = ceil(field size across the rows / spacing_m);
    each row runs along the center of its strip (kept inside the flight area). Each end stops
    INSET_END_FRACTION * footprint_m / 2 from the wall, but never closer than wall_margin_m."""
    if rows_along not in ROWS_ALONG:
        raise ValueError(f'search_rows_along must be x or y, got {rows_along!r}')
    if not (spacing_m > 0 and footprint_m > 0):
        raise ValueError('footprint_m and spacing_m must be positive')
    field = _field_of(area, wall_margin_m)
    (u0, u1), (v0, v1) = _spans(field, rows_along)
    (_, _), (fv0, fv1) = _spans(area, rows_along)

    n = max(1, math.ceil((v1 - v0) / spacing_m - 1e-9))
    w = (v1 - v0) / n
    inset = max(INSET_END_FRACTION * footprint_m / 2.0, wall_margin_m)
    a, b = u0 + inset, u1 - inset
    if a > b:                      # field too short for the inset: a single point mid-way
        a = b = (u0 + u1) / 2.0

    def point(u, v):
        return (u, v) if rows_along == 'x' else (v, u)

    rows = []
    for i in range(n):
        lo, hi = v0 + i * w, v0 + (i + 1) * w
        v = min(max((lo + hi) / 2.0, fv0), fv1)
        rows.append(InsetRow((point(a, v), point(b, v)), v, (lo, hi)))
    sv = start[1] if rows_along == 'x' else start[0]
    return _order_from_nearest(rows, sv, v0, v1)


def strip_covered(coverage: CoverageGrid, row: InsetRow, field: sp.Area,
                  rows_along: str) -> bool:
    """The row's whole strip, wall to wall along the row, is covered."""
    lo, hi = row.strip
    if rows_along == 'x':
        mask = _cells_in(coverage, field.xmin, field.xmax, lo, hi)
    else:
        mask = _cells_in(coverage, lo, hi, field.ymin, field.ymax)
    return _covered(coverage, mask)


def inset_lawnmower_skipping(area: sp.Area, start: Sequence[float], coverage: CoverageGrid,
                             footprint_m: float, spacing_m: float, wall_margin_m: float,
                             rows_along: str) -> List[Tuple[float, float]]:
    """inset_lawnmower without the rows whose strips are already covered, starting with the
    nearest row still to fly; each row entered at its nearer end."""
    field = _field_of(area, wall_margin_m)
    rows = [r for r in inset_lawnmower_rows(area, start, footprint_m, spacing_m,
                                            wall_margin_m, rows_along)
            if not strip_covered(coverage, r, field, rows_along)]
    sv = start[1] if rows_along == 'x' else start[0]
    path, cur = [], tuple(start)
    for r in _order_from_nearest(rows, sv, *_spans(field, rows_along)[1]):
        a, b = r.row
        if math.dist(cur, b) < math.dist(cur, a):
            a, b = b, a
        path += [a, b]
        cur = b
    return sp.simplify(path)


def plan_search(pattern: str, area: sp.Area, start_xy: Sequence[float], coverage: CoverageGrid,
                footprint_m: float, spacing_m: float, wall_pad_m: float,
                obstacles: List[Tuple[float, float, float]], clearance_m: float,
                rows_along: str = 'x') -> List[Tuple[float, float]]:
    """Waypoints (x, y) from `start_xy` (not included). [] means the area is covered.

    footprint_m: the down camera's footprint width (frontier's square footprint,
    inset_lawnmower's row ends); spacing_m: row spacing (lawnmower, inset_lawnmower,
    zone_sweep); wall_pad_m: wall_margin_m (the field is `area` grown by it)."""
    start = area.clamp(tuple(start_xy))
    if pattern == 'frontier':
        return sp.frontier(area, start, footprint_m, pad=wall_pad_m, cell=coverage.resolution,
                           obstacles=obstacles, clearance=clearance_m,
                           goal=COVERED_GOAL, seen=coverage.is_seen)
    if area_covered(coverage, area):
        return []
    if pattern == 'lawnmower':
        path = lawnmower_skipping(area, start, coverage, spacing_m, rows_along)
        if not path:
            return []
    elif pattern == 'inset_lawnmower':
        path = inset_lawnmower_skipping(area, start, coverage, footprint_m, spacing_m,
                                        wall_pad_m, rows_along)
        if not path:
            return []
    elif pattern == 'zone_sweep':
        path = sp.zone_sweep(area, start, spacing_m, pad=wall_pad_m)
    else:
        raise ValueError(f'search_pattern must be one of {PATTERNS}, got {pattern!r}')
    path, _failed = sp.avoid_obstacles(path, start, obstacles, clearance_m, area)
    return path
