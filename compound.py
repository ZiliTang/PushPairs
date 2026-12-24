"""B3: more than one constraint can be active. Generated without replay of any solver."""
import math, random
import shapely as sh
import tasks as t
from harder import passage, turn, stick
from copy import deepcopy

FAMILIES = ("queue", "screen", "angled", "exchange")


def disc(r, x, y):
    n = r.randint(8, 12)
    R = r.uniform(0.27, 0.305)
    poly = [
        [R * math.cos(i * math.tau / n), R * math.sin(i * math.tau / n)]
        for i in range(n)
    ]
    return dict(
        parts=[poly],
        mass=r.uniform(0.92, 1.34),
        state=[x, y, r.uniform(-math.pi, math.pi), 0, 0, 0],
        goal=None,
    )


def angled_wall(mid, slant, gap, d):
    # Cut a tilted finite-width strip with parallel ends through a 6 m tall room.
    # The throat has length d and normal clearance gap.
    c, s = math.cos(slant), math.sin(slant)

    def pt(x, y):
        return [4 + x * c - y * s, mid + x * s + y * c]

    res = []
    for u, boundary in [(gap / 2, 6.0), (-gap / 2, 0.0)]:

        def side(x):
            return pt(x, (boundary - mid - s * x) / c)

        poly = [pt(-d / 2, u), pt(d / 2, u), side(d / 2), side(-d / 2)]
        if u < 0:
            poly.reverse()
        res.append(poly)
    return res


def make(family, seed, variant=0):
    if family not in FAMILIES or variant not in (0, 1):
        raise ValueError()
    r = random.Random(f"compound1/{family}/{int(seed)}")
    u = r.uniform
    for _try in range(500):
        fixed = []
        items = []
        sign = r.choice([-1, 1]) * (-1) ** variant
        limit = 600
        if family == "queue":
            # No two targets can pass in the corridor. A parked one may also obstruct the pusher.
            mid = u(2.0, 4.0)
            gap = u(0.73, 0.83)
            fixed = passage(6.03, mid, gap, 3.94)
            for i in (0, 1):
                o = disc(r, u(1.37, 2.91), u(1.02, 2.3) + i * 2.45)
                o["goal"] = dict(
                    kind="rect",
                    center=[6.21 + sign * (-1) ** i * 0.93, mid],
                    half=[0.51, gap / 2],
                )
                items.append(o)
        elif family == "screen":
            mid = u(2.53, 3.47)
            fixed = passage(4.24, mid, 1.13, 0.55)
            target = t.body(r, u(1.15, 2.08), u(1.22, 4.78))
            target["goal"] = t.goal(r, target, 6.42, 3 + sign * u(0.74, 1.83))
            # A movable gate panel wider than the opening, no clearance for the pusher behind.
            bar = dict(
                parts=[t.box(0, 0, u(0.24, 0.34), u(1.85, 2.55))],
                mass=u(1.26, 2.4),
                state=[3.62, mid + u(-0.22, 0.22), u(-0.087, 0.087), 0, 0, 0],
                goal=None,
            )
            items = [target, bar]
            limit = 400
        elif family == "angled":
            o, w, h = stick(r)
            angle = r.choice([-1, 1]) * u(0.18, 0.48)
            mid = u(2.57, 3.43)
            fixed = angled_wall(mid, angle, h + u(0.11, 0.23), u(0.62, 0.94))
            o["state"][0:2] = [1.38, u(1.34, 4.66)]
            o["goal"] = dict(
                kind="rect",
                center=[6.58, 3 + sign * u(0.55, 1.35)],
                half=[w / 2 + 0.095, h / 2 + 0.105],
            )
            items = [o]
            limit = 400
        elif family == "exchange":
            points = [
                (u(1.12, 1.84), u(1.08, 1.87)),
                (u(6.11, 6.8), u(1.20, 2.08)),
                (u(3.44, 4.48), u(4.53, 4.97)),
            ]
            for i, p in enumerate(points):
                o = t.body(r, *p)
                o["goal"] = t.goal(r, o, *points[(i + sign) % 3])
                items.append(o)
            fixed = [t.box(4.0, u(2.14, 2.54), u(0.86, 1.42), u(1.26, 1.8))]
            items.append(t.body(r, u(2.28, 2.85), u(2.0, 3.44)))
        obs = dict(
            size=[8.0, 6.0],
            walls=fixed,
            objects=items,
            step=0,
            robot=[u(0.35, 3.12), u(0.36, 5.64), 0.0, 0.0],
            limit=limit,
        )
        r.shuffle(items)
        for _ in range(r.randrange(4)):
            turn(obs)
        # Both candidates must pass the SAME check; exchange targets share a common clear disk.
        check = deepcopy(obs)
        if family == "angled":
            check["objects"][0]["goal"] = None
        if t.certify(check):
            if family == "angled":
                # Rotation at start, approach outside strip, translation along slit, rotation at goal.
                # Keep a full swept disk outside the strip for the end turns and approach.
                r0 = t.radius(o) + 0.03
                if (
                    min(
                        (4 - 1.38) * math.cos(angle) - 1.95 * abs(math.sin(angle)),
                        (6.58 - 4) * math.cos(angle) - 1.8 * abs(math.sin(angle)),
                    )
                    < r0 + 0.48
                ):
                    continue
            return obs
    raise RuntimeError((family, seed))
