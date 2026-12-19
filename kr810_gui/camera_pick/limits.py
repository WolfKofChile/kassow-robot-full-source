"""Suggest camera-pick offset limits from a reach check (spec 2026-12-09 §5).

``path_ok(dx, dy) -> bool`` says whether a disc offset (mm, BASE) can be
served: verify move at the capture Z, diagonal to the approach point and the
final descent all pass the singularity guard. Each direction is scanned in
``step_mm`` steps up to the cap, then the four corners are checked; a failing corner
is fixed one step at a time on the side (X or Y) that uses the larger share of its cap.
Returns {"x": [min, max], "y": [min, max]} or None when an axis side has no reach.
"""


def _scan(path_ok, axis, sign, cap, step):
    best, v = 0.0, step
    while v <= cap + 1e-9:
        dx, dy = (sign * v, 0.0) if axis == 0 else (0.0, sign * v)
        if not path_ok(dx, dy):
            break
        best, v = v, v + step
    return best


def suggest_limits(path_ok, caps, step_mm=5.0):
    lim = [[-_scan(path_ok, 0, -1, caps[0], step_mm), _scan(path_ok, 0, 1, caps[0], step_mm)],
           [-_scan(path_ok, 1, -1, caps[1], step_mm), _scan(path_ok, 1, 1, caps[1], step_mm)]]
    while True:
        if any(v == 0.0 for side in lim for v in side):
            return None
        bad = next(((ix, iy) for ix in (0, 1) for iy in (0, 1) if not path_ok(lim[0][ix], lim[1][iy])), None)
        if bad is None:
            return {"x": [float(lim[0][0]), float(lim[0][1])], "y": [float(lim[1][0]), float(lim[1][1])]}
        ix, iy = bad
        # one step off the side that uses the larger share of its cap; never shrink a side to zero
        sides = sorted(((abs(lim[a][i]) / caps[a], a, i) for a, i in ((0, ix), (1, iy))), reverse=True)
        sides = [(a, i) for _, a, i in sides if abs(lim[a][i]) > step_mm + 1e-9]
        if not sides:
            return None
        a, i = sides[0]
        lim[a][i] -= step_mm if lim[a][i] > 0 else -step_mm
