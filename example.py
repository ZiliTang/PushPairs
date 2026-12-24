"""Minimal policy interface demo. Approach the back of the first object and push."""
import math
from sim import fits


class Policy:
    def act(self, obs):
        x, y = obs["robot"][:2]
        for item in obs["objects"]:
            if not fits(item):
                bx, by = item["state"][:2]
                gx, gy = item["goal"]["center"]
                dx, dy = gx - bx, gy - by
                scale = max(math.hypot(dx, dy), 1e-8)
                dx, dy = dx / scale, dy / scale
                if (x - bx) * dx + (y - by) * dy < -0.1:
                    return bx - x + 0.5 * dx, by - y + 0.5 * dy
                return bx - 0.6 * dx - x, by - 0.6 * dy - y
        return 0.0, 0.0
