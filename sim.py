"""B1 public rigid-body model, SI units. No RNG. step() is one 200 ms decision."""
import math
import pymunk as pm

RADIUS = 0.14
DT = 1 / 60
N = 12


def vertices(item):
    x, y, a, *_ = item["state"]
    c, s = math.cos(a), math.sin(a)
    return [
        (x + c * u - s * v, y + s * u + c * v)
        for part in item["parts"]
        for u, v in part
    ]


def fits(item):
    g = item["goal"]
    if g is None:
        return True
    x, y = g["center"]
    if g["kind"] == "circle":
        return all(
            (u - x) ** 2 + (v - y) ** 2 <= g["radius"] ** 2 for u, v in vertices(item)
        )
    w, h = g["half"]
    return all(abs(u - x) <= w and abs(v - y) <= h for u, v in vertices(item))


def done(obs):
    for item in obs["objects"]:
        if item["goal"] is None:
            continue
        vx, vy, w = item["state"][3:]
        if vx * vx + vy * vy > 0.08**2 or abs(w) > 0.20 or not fits(item):
            return False
    return True


class World:
    def __init__(self, obs):
        sp = self.space = pm.Space()
        sp.iterations = 16
        sp.collision_slop = 0.0005
        sp.damping = math.exp(-4.0)
        self.scene = obs
        self.k = obs["step"]
        w, h = obs["size"]
        for poly in obs["walls"]:
            shape = pm.Poly(sp.static_body, poly)
            shape.friction = 0.50
            sp.add(shape)
        bound = [(0, 0), (w, 0), (w, h), (0, h), (0, 0)]
        for u, v in zip(bound, bound[1:]):
            shape = pm.Segment(sp.static_body, u, v, 0.0)
            shape.friction = 0.5
            sp.add(shape)
        self.bodies = []
        for item in obs["objects"]:
            m = item["mass"]
            area = sum(abs(pm.area_for_poly(p)) for p in item["parts"])
            I = sum(
                pm.moment_for_poly(m * abs(pm.area_for_poly(p)) / area, p)
                for p in item["parts"]
            )
            b = pm.Body(m, I)
            x, y, a, vx, vy, o = item["state"]
            b.position = (x, y)
            b.angle = a
            b.velocity = (vx, vy)
            b.angular_velocity = o
            sp.add(b)
            for part in item["parts"]:
                shape = pm.Poly(b, part)
                shape.friction = 0.67
                sp.add(shape)
            self.bodies.append(b)
        bot = self.bot = pm.Body(1, math.inf)
        bot.position = obs["robot"][:2]
        bot.velocity = obs["robot"][2:]
        disk = pm.Circle(bot, RADIUS)
        disk.friction = 0.71
        sp.add(bot, disk)

    def step(self, action):
        ax, ay = map(float, action)
        speed = math.hypot(ax, ay)
        if not math.isfinite(speed):
            raise ValueError("invalid command")
        if speed > 1:
            ax /= speed
            ay /= speed
        b = self.bot
        for _ in range(N):
            vx, vy = b.velocity
            fx, fy = 26 * (ax - vx), 26 * (ay - vy)
            fac = 18 / max(18, math.hypot(fx, fy))
            b.force = (fac * fx, fac * fy)
            self.space.step(DT)
        self.k += 1

    def obs(self):
        b = self.bot
        return dict(
            self.scene,
            step=self.k,
            robot=[*b.position, *b.velocity],
            objects=[
                dict(
                    o,
                    state=[
                        *body.position,
                        body.angle,
                        *body.velocity,
                        body.angular_velocity,
                    ],
                )
                for body, o in zip(self.bodies, self.scene["objects"])
            ],
        )

    def success(self):
        return done(self.obs())
