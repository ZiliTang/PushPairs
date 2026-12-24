"""Randomized planar delivery scenes. make(family,seed,variant) uses variant only for goals."""
import math
import random
import shapely as sh
from shapely.affinity import rotate, translate
from sim import vertices

FAMILIES = ("open", "detour", "gate", "blocker", "pair")


def box(x, y, w, h):
    return [
        [x - w / 2, y - h / 2],
        [x + w / 2, y - h / 2],
        [x + w / 2, y + h / 2],
        [x - w / 2, y + h / 2],
    ]


def body(r, x, y, kind=None):
    u = r.uniform
    kind = kind or r.choice(["rect", "convex", "convex", "L", "T"])
    if kind == "rect":
        polys = [box(0, 0, 1, u(0.4, 0.95))]
    elif kind == "convex":
        n = r.randint(4, 8)
        pts = []
        for i in range(n):
            a = (i + u(-0.18, 0.18)) * math.tau / n
            d = u(0.66, 1.15)
            pts.append((d * math.cos(a), d * math.sin(a)))
        polys = [list(sh.MultiPoint(pts).convex_hull.exterior.coords)[:-1]]
    elif kind == "L":
        v = u(0.29, 0.49)
        polys = [box(v / 2, 0.5, v, 1), box((1 + v) / 2, v / 2, 1 - v, v)]
    elif kind == "T":
        v = u(0.3, 0.48)
        polys = [box(0.5, 1 - v / 2, 1, v), box(0.5, (1 - v) / 2, v, 1 - v)]
    elif kind == "plus":
        v = u(0.28, 0.48)
        polys = [
            box(0.5, 0.5, v, 1),
            box((1 - v) / 4, 0.5, (1 - v) / 2, v),
            box((3 + v) / 4, 0.5, (1 - v) / 2, v),
        ]
    elif kind == "U":
        v = u(0.20, 0.33)
        polys = [
            box(0.5, v / 2, 1, v),
            box(v / 2, (1 + v) / 2, v, 1 - v),
            box(1 - v / 2, (1 + v) / 2, v, 1 - v),
        ]
    else:
        raise ValueError(kind)
    cx, cy = sh.union_all([sh.Polygon(p) for p in polys]).centroid.coords[0]
    scale = u(0.32, 0.49) / max(math.hypot(a - cx, b - cy) for p in polys for a, b in p)
    parts = [[[scale * (a - cx), scale * (b - cy)] for a, b in p] for p in polys]
    return dict(
        parts=parts,
        mass=u(0.7, 1.65),
        state=[x, y, u(-math.pi, math.pi), 0, 0, 0],
        goal=None,
    )


def shape(o):
    x, y, a = o["state"][:3]
    return translate(
        rotate(
            sh.union_all([sh.Polygon(p) for p in o["parts"]]),
            a,
            origin=(0, 0),
            use_radians=True,
        ),
        x,
        y,
    )


def radius(o):
    return max(math.hypot(*v) for p in o["parts"] for v in p)


def goal(r, o, x, y):
    rad = radius(o)
    if r.random() < 0.5:
        return dict(kind="circle", center=[x, y], radius=rad + r.uniform(0.12, 0.25))
    return dict(
        kind="rect",
        center=[x, y],
        half=[rad + r.uniform(0.07, 0.24), rad + r.uniform(0.07, 0.24)],
    )


def certify(obs):
    # Sufficient geometric path for each circumscribed disk in free space of static obstacles.
    # This ignores movable objects and pusher reachability.
    W, H = obs["size"]
    walls = sh.union_all([sh.Polygon(p) for p in obs["walls"]])
    room = sh.box(0, 0, W, H)
    things = [shape(o) for o in obs["objects"]] + [
        sh.Point(obs["robot"][:2]).buffer(0.14)
    ]
    for i, q in enumerate(things):
        if not room.buffer(-0.02).contains(q) or (
            not walls.is_empty and walls.distance(q) < 0.02
        ):
            return False
        if any(q.distance(b) < 0.025 for b in things[:i]):
            return False
    for o in obs["objects"]:
        if o["goal"] is None:
            continue
        pad = radius(o) + 0.015
        inside = room.buffer(-pad).difference(walls.buffer(pad, join_style="mitre"))
        if not any(
            c.contains(sh.Point(o["state"][:2]))
            and c.contains(sh.Point(o["goal"]["center"]))
            for c in sh.get_parts(inside)
        ):
            return False
    return True


def make(family, seed, variant=0, *, novel=False):
    if family not in FAMILIES or variant not in (0, 1):
        raise ValueError((family, variant))
    r = random.Random(f"B1.1/{family}/{int(seed)}")
    u = r.uniform
    for _ in range(100):
        n = 2 if family == "pair" else 1
        targets = [
            body(
                r,
                u(1.03, 1.88),
                u(0.94, 4.06) if n == 1 else u(1.0, 1.87) + i * 2.11,
                r.choice(["plus", "U"]) if novel else None,
            )
            for i in range(n)
        ]
        obstacles = []
        fixed = []
        if family == "detour":
            x, y = u(2.8, 3.22), u(2.2, 2.8)
            fixed.append(box(x, y, u(0.35, 0.94), u(1.17, 1.85)))
        if family in ("gate", "blocker"):
            mid = u(1.54, 3.46)
            gap = 2 * max(map(radius, targets)) + u(0.26, 0.67)
            lo, hi = mid - gap / 2, mid + gap / 2
            fixed = [box(3, lo / 2, 0.34, lo), box(3, (5 + hi) / 2, 0.34, 5 - hi)]
            if family == "blocker":
                obstacles = [body(r, 3, mid + u(-0.08, 0.08), "rect")]
        if family == "pair":
            if r.random() < 0.6:
                fixed = [box(3, u(2.1, 2.9), u(0.37, 0.85), u(0.58, 1.3))]
            else:
                obstacles = [body(r, 3, u(1.3, 3.7))]
        obs = dict(
            size=[6.0, 5.0],
            walls=fixed,
            objects=targets + obstacles,
            step=0,
            robot=[u(0.32, 2.15), u(0.32, 4.68), 0.0, 0.0],
            limit=300 if n == 1 else 480,
        )
        sign = r.choice([-1, 1])
        for i, o in enumerate(targets):
            o["goal"] = goal(
                r, o, u(4.36, 5.08), 2.5 + sign * (-1) ** (i + variant) * u(0.76, 1.57)
            )
        # Rotate entire scene by a random multiple of 90 degrees, including the goal axes.
        for _turn in range(r.randrange(4)):
            W, H = obs["size"]
            obs["size"] = [H, W]

            def turn(x, y):
                return [H - y, x]

            obs["robot"][:2] = turn(*obs["robot"][:2])
            obs["walls"] = [[turn(*p) for p in wall] for wall in obs["walls"]]
            for o in obs["objects"]:
                o["state"][:2] = turn(*o["state"][:2])
                o["state"][2] += math.pi / 2
                g = o["goal"]
                if g:
                    g["center"] = turn(*g["center"])
                    if g["kind"] == "rect":
                        g["half"].reverse()
        r.shuffle(obs["objects"])
        if certify(obs):
            return obs
    raise RuntimeError((family, seed))
