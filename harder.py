"""Second development suite: constrained geometry, multi-object interference."""
import random, math
from copy import deepcopy
import shapely as sh
import tasks as t

FAMILIES = ("slit", "dock", "swap", "store", "maze")


def turn(obs):
    w, h = obs["size"]

    def rot(x, y):
        return [h - y, x]

    obs["size"] = [h, w]
    obs["robot"][:2] = rot(*obs["robot"][:2])
    obs["walls"] = [[rot(*p) for p in poly] for poly in obs["walls"]]
    for o in obs["objects"]:
        o["state"][:2] = rot(*o["state"][:2])
        o["state"][2] += math.pi / 2
        g = o["goal"]
        if g:
            g["center"] = rot(*g["center"])
            if g["kind"] == "rect":
                g["half"].reverse()


def passage(x, y, gap, d):
    a, b = y - gap / 2, y + gap / 2
    return [t.box(x, a / 2, d, a), t.box(x, (6 + b) / 2, d, 6 - b)]


def stick(r):
    u = r.uniform
    w, h = u(0.99, 1.49), u(0.24, 0.43)
    return (
        dict(
            parts=[t.box(0, 0, w, h)],
            mass=u(0.87, 1.74),
            state=[u(1.36, 2.03), u(1.1, 4.9), u(-math.pi, math.pi), 0, 0, 0],
            goal=None,
        ),
        w,
        h,
    )


def make(family, seed, variant=0):
    if family not in FAMILIES or variant not in [0, 1]:
        raise ValueError()
    r = random.Random(f"hard1/{family}/{int(seed)}")
    u = r.uniform
    for _try in range(500):
        fixed = []
        items = []
        sign = r.choice([-1, 1]) * (-1) ** variant
        link = None
        if family in ("slit", "dock"):
            o, w, h = stick(r)
            items.append(o)
            if family == "slit":
                mid = u(1.6, 4.4)
                gap = h + u(0.085, 0.25)
                fixed = passage(4, mid, gap, u(0.59, 1.08))
                o["goal"] = dict(
                    kind="circle",
                    center=[6.57, 3 + sign * u(0.8, 1.72)],
                    radius=t.radius(o) + u(0.12, 0.28),
                )
            else:
                half = [w / 2 + u(0.055, 0.11), h / 2 + u(0.045, 0.10)]
                if sign < 0:
                    half.reverse()
                fixed = [t.box(3.9, u(2.0, 4.0), u(0.47, 0.82), u(0.94, 1.72))]
                o["goal"] = dict(
                    kind="rect", center=[u(6.21, 6.73), u(1.33, 4.67)], half=half
                )
        if family == "swap":
            # Both objects need to pass in opposite directions through a shared bottleneck.
            for i in (0, 1):
                o = t.body(r, 1.65 + 4.7 * i, u(1.36, 4.64))
                o["goal"] = t.goal(
                    r, o, 6.35 - 4.7 * i, 3 + sign * (-1) ** i * u(0.82, 1.67)
                )
                items.append(o)
            fixed = passage(
                4,
                u(1.90, 4.1),
                2 * max(map(t.radius, items)) + u(0.17, 0.42),
                u(0.58, 1.05),
            )
        if family == "store":
            # Two deliveries through a gate occupied by a third body. A fourth may block access.
            mid = u(2.57, 3.43)
            for i in (0, 1):
                o = t.body(r, u(0.98, 1.95), u(1.12, 2.56) + i * 2.22)
                o["goal"] = t.goal(r, o, 6.48, 3 + sign * (-1) ** i * u(0.89, 1.75))
                items.append(o)
            items.extend(
                [t.body(r, 3.67, mid), t.body(r, u(2.32, 2.83), mid + u(-1.0, 1.0))]
            )
            fixed = passage(
                3.67,
                mid,
                max(2 * max(map(t.radius, items)), 0.89) + u(0.13, 0.34),
                u(0.47, 0.72),
            )
        if family == "maze":
            o = t.body(r, u(1, 1.56), u(1.1, 4.9))
            o["goal"] = t.goal(r, o, 6.8, 3 + sign * u(0.98, 1.67))
            items.append(o)
            # Two alternating gaps force a reversal of the direction of pushing.
            for i in (0, 1):
                l = u(4.18, 4.71)
                fixed.append(
                    t.box(
                        2.57 + i * 2.86,
                        l / 2 if i == 0 else 6 - l / 2,
                        u(0.32, 0.58),
                        l,
                    )
                )
        obs = dict(
            size=[8.0, 6.0],
            walls=fixed,
            objects=items,
            step=0,
            robot=[u(0.39, 2.95), u(0.36, 5.64), 0.0, 0.0],
            limit=600 if family in ("swap", "store") else 400,
        )
        r.shuffle(items)
        for _ in range(r.randrange(4)):
            turn(obs)
        if family == "slit":
            # External disk cannot pass. Rotation is possible in both unobstructed chambers.
            # The stick is strictly narrower than the throat and can translate along it.
            check = deepcopy(obs)
            check["objects"][0]["goal"] = None
            if t.certify(check):
                return obs
        elif t.certify(obs):
            return obs
    raise RuntimeError((family, seed))
