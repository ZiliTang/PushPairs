"""One single-file tunnel with two large rooms. No way to pass each other inside."""
import math, random
from tasks import box, certify
from compound import disc
from harder import turn

FAMILIES = ("tunnel", "footway", "junction")


def make(family, seed, variant=0):
    if family not in FAMILIES or variant not in (0, 1):
        raise ValueError
    r = random.Random("passage08/" + str(seed))
    u = r.uniform
    for _ in range(120):
        mid = u(2.34, 3.66)
        gap = u(0.703, 0.748)
        width = u(1.55, 2.37)
        extra = u(0.38, 0.44)
        a, b = mid - gap / 2, mid + gap / 2
        edge = 6.0 - extra if family == "footway" else 6.0
        walls = [box(4, a / 2, width, a), box(4, (b + edge) / 2, width, edge - b)]
        x = u(3.80, 4.20)
        first = disc(r, x, mid + u(-0.02, 0.02))
        second = disc(r, u(1.05, 1.89), u(1.12, 4.88))
        dock = dict(kind="rect", center=[x, mid], half=[0.49, gap / 2])
        far = dict(
            kind="circle", center=[u(6.22, 6.89), u(1.17, 4.83)], radius=u(0.51, 0.66)
        )
        first["goal"], second["goal"] = (dock, far) if not variant else (far, dock)
        items = [first, second]
        p = [u(0.58, 2.24), u(0.44, 5.56), 0.0, 0.0]
        if family == "junction":
            third = disc(r, u(6.2, 6.88), u(1.17, 4.83))
            third["goal"] = dict(
                kind="circle", center=list(second["state"][:2]), radius=0.58
            )
            items.append(third)
        o = dict(
            size=[8.0, 6.0], walls=walls, objects=items, robot=p, step=0, limit=600
        )
        r.shuffle(items)
        for _ in range(r.randrange(4)):
            turn(o)
        if certify(o):
            return o
    raise RuntimeError
