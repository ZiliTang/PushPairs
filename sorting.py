"""Reorder items inside a single-file channel. Both ends allow turning."""
from tasks import box, certify
from compound import disc
from harder import turn
import random

FAMILIES = ("reverse2", "reverse3", "shuffle3")


def make(family, seed, variant=0):
    assert family in FAMILIES and variant in (0, 1)
    r = random.Random("reorder1/" + str(seed))
    u = r.uniform
    n = 2 if family == "reverse2" else 3
    mid = u(2.37, 3.63)
    gap = u(0.71, 0.77)
    width = u(3.3, 3.7)
    a, b = mid - gap / 2, mid + gap / 2
    walls = [box(4.5, a / 2, width, a), box(4.5, (6 + b) / 2, width, 6 - b)]
    d = u(1.03, 1.11)
    positions = [4.5 + d * (i - (n - 1) / 2) for i in range(n)]
    if family == "shuffle3":
        index = [1, 2, 0] if variant else [2, 0, 1]
    else:
        index = list(range(n - 1, -1, -1))
    objects = []
    for i, x in enumerate(positions):
        o = disc(r, x, mid + u(-0.025, 0.025))
        cx = positions[index[i]]
        if family != "shuffle3":
            cx += (-1) ** variant * (0.41 if n == 2 else 0.32)
        o["goal"] = dict(kind="rect", center=[cx, mid], half=[0.49, gap / 2])
        objects.append(o)
    obs = dict(
        size=[9.0, 6.0],
        walls=walls,
        objects=objects,
        step=0,
        limit=600,
        robot=[u(0.4, 2.16), u(0.58, 5.42), 0.0, 0.0],
    )
    r.shuffle(objects)
    for _ in range(r.randrange(4)):
        turn(obs)
    assert certify(obs)
    return obs
