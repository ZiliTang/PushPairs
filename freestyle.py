"""General polygons and nested delivery tasks. No planner calls in generation."""
from copy import deepcopy
import math, random
from functools import lru_cache
import shapely as sh
import tasks as t

FAMILIES = ("bare", "crowd", "triple")


def decompose(points):
    """Simple loop (no holes) -> convex pieces, using constrained triangles then merging."""
    outline = sh.Polygon(points)
    if not outline.is_valid or outline.area < 1e-8:
        raise ValueError("invalid outline")
    pieces = list(sh.get_parts(sh.constrained_delaunay_triangles(outline)))
    while True:
        merge = None
        for i, a in enumerate(pieces):
            for j in range(i):
                b = pieces[j]
                if not a.touches(b):
                    continue
                union = a.union(b)
                if (
                    union.geom_type == "Polygon"
                    and union.convex_hull.area - union.area < 1e-12
                ):
                    merge = (i, j, union.convex_hull)
                    break
            if merge:
                break
        if not merge:
            break
        i, j, q = merge
        pieces[j] = q
        pieces.pop(i)
    assert abs(sum(p.area for p in pieces) - outline.area) < 1e-8
    return [list(map(list, p.exterior.coords[:-1])) for p in pieces]


def from_outline(points, position, angle=0.0, mass=1.0, goal=None):
    """Place the polygon's area centroid at position, then rotate by angle (radians)."""
    if mass <= 0:
        raise ValueError("mass must be positive")
    x, y = sh.Polygon(points).centroid.coords[0]
    return dict(
        mass=mass,
        parts=decompose([[a - x, b - y] for a, b in points]),
        state=[*position, angle, 0.0, 0.0, 0.0],
        goal=goal,
    )


def jagged(r, x, y):
    n = r.randint(7, 13)
    alpha = r.uniform(0.56, 1.0)
    while True:
        raw = []
        for i in range(n):
            a = math.tau * (i + r.uniform(-0.2, 0.2)) / n
            h = r.uniform(0.36, 0.62) if i % 2 else r.uniform(0.7, 1.12)
            raw.append([h * math.cos(a), alpha * h * math.sin(a)])
        poly = sh.Polygon(raw)
        if poly.area < 0.95 * poly.convex_hull.area:
            break
    item = from_outline(
        raw, [x, y], r.uniform(-math.pi, math.pi), r.uniform(0.70, 1.70)
    )
    s = r.uniform(0.34, 0.49) / t.radius(item)
    for p in item["parts"]:
        for a in p:
            a[0] *= s
            a[1] *= s
    return item


@lru_cache(maxsize=4)
def base(seed):
    r = random.Random("B5.1/" + str(seed))
    u = r.uniform
    W, H = 8.0, 6.0
    room = sh.box(0, 0, W, H)
    for _ in range(100):
        walls = []
        pieces = []
        for i in range(r.randint(5, 9)):
            x, y = u(0.6, 7.4), u(0.55, 5.45)
            d = u(0.36, 0.91)
            b = u(0.35, 0.78)
            theta = u(0, math.pi)
            raw = []
            for j in range(8):
                a = j * math.pi / 4
                dx, dy = d * u(0.73, 1) * math.cos(a), d * b * u(0.73, 1) * math.sin(a)
                raw.append(
                    (
                        x + dx * math.cos(theta) - dy * math.sin(theta),
                        y + dx * math.sin(theta) + dy * math.cos(theta),
                    )
                )
            p = sh.MultiPoint(raw).convex_hull
            if room.contains(p) and all(q.distance(p) > 0.12 for q in pieces):
                walls.append(list(map(list, p.exterior.coords[:-1])))
                pieces.append(p)
        if len(walls) < 4:
            continue
        union = sh.union_all(pieces)
        free = room.buffer(-0.51).difference(union.buffer(0.51, join_style="mitre"))
        region = max(sh.get_parts(free), key=lambda p: p.area, default=None)
        if region is None or region.area < 14:
            continue
        pts = []
        for _ in range(320):
            x, y = u(0.53, 7.47), u(0.53, 5.47)
            if not sh.contains_xy(region, x, y):
                continue
            if any(math.hypot(x - a, y - b) < 1.04 for a, b in pts):
                continue
            if len(pts) >= 3 and any(
                math.hypot(x - a, y - b) < 2.35 for a, b in pts[:3]
            ):
                continue
            pts.append((x, y))
            if len(pts) == 6:
                break
        if len(pts) != 6:
            continue
        items = [jagged(r, *point) for point in pts[:3]]
        goals = []
        for k, (x, y) in enumerate(pts[3:]):
            sz = u(0.54, 0.66)
            if not room.contains(
                sh.box(x - sz, y - sz, x + sz, y + sz)
            ) or union.intersects(sh.box(x - sz, y - sz, x + sz, y + sz)):
                break
            if any(max(abs(x - a), abs(y - b)) <= sz + 0.66 for a, b in pts[3 : 3 + k]):
                break
            goals.append(
                dict(
                    center=[x, y],
                    **(
                        dict(kind="circle", radius=sz)
                        if r.random() < 0.5
                        else dict(kind="rect", half=[sz, sz])
                    )
                )
            )
        if len(goals) != 3:
            continue
        for _ in range(120):
            x, y = u(0.25, 7.75), u(0.25, 5.75)
            if union.distance(sh.Point(x, y)) > 0.18 and all(
                math.hypot(x - a, y - b) > 0.66 for a, b in pts[:3]
            ):
                break
        else:
            continue
        robot = [x, y, 0.0, 0.0]
        for _ in range(65):
            if len(items) >= 7:
                break
            x, y = u(0.48, 7.52), u(0.48, 5.52)
            if (
                sh.Point(x, y).distance(union) < 0.44
                or math.dist(robot[:2], [x, y]) < 0.61
            ):
                continue
            if any(
                math.dist([x, y], o["state"][:2]) < t.radius(o) + 0.46 for o in items
            ):
                continue
            q = t.body(r, x, y, "convex")
            factor = u(0.28, 0.39) / t.radius(q)
            q["parts"] = [[[a * factor, b * factor] for a, b in p] for p in q["parts"]]
            items.append(q)
        if len(items) != 7:
            continue
        scene = dict(
            size=[W, H], walls=walls, robot=robot, objects=items, step=0, limit=600
        )
        for i in range(3):
            items[i]["goal"] = goals[i]
        if t.certify(scene):
            return scene
    raise RuntimeError(seed)


def make(family, seed, variant):
    if family not in FAMILIES or variant not in (0, 1):
        raise ValueError
    scene = deepcopy(base(seed))
    items = scene["objects"]
    goals = [o["goal"] for o in items[:3]]
    for j in range(3):
        items[j]["goal"] = (
            goals[(j + variant) % 3] if j == 0 or family == "triple" else None
        )
    if family == "bare":
        del items[3:]
    random.Random("reindex" + str(seed)).shuffle(items)
    return scene
