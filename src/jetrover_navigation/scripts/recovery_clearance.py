"""Check the area swept by the padded footprint during a straight retreat."""
import math


def reverse_clear(grid, pose, bounds, distance, stop_margin=0.):
    # In robot coordinates a straight retreat sweeps one longer rectangle.
    data, width, height, resolution, origin_x, origin_y = grid
    x, y, yaw = pose
    rear, front, right, left = bounds
    cos, sin = math.cos(yaw), math.sin(yaw)
    half = resolution / 2
    margin = half * (abs(cos) + abs(sin))

    def occupied(start_x, end_x):
        corners = [(x + u * cos - v * sin, y + u * sin + v * cos)
                   for u in (start_x, end_x) for v in (right, left)]
        x0, x1 = (math.floor((fn(p[0] for p in corners) - origin_x) / resolution)
                  for fn in (min, max))
        y0, y1 = (math.floor((fn(p[1] for p in corners) - origin_y) / resolution)
                  for fn in (min, max))
        if x0 < 0 or y0 < 0 or x1 >= width or y1 >= height:
            return None
        blocked = set()
        for j in range(y0, y1 + 1):
            for i in range(x0, x1 + 1):
                cost = data[j * width + i]
                if 0 <= cost < 100:
                    continue
                dx = origin_x + (i + .5) * resolution - x
                dy = origin_y + (j + .5) * resolution - y
                u, v = dx * cos + dy * sin, -dx * sin + dy * cos
                if start_x - margin <= u <= end_x + margin and right - margin <= v <= left + margin:
                    if cost < 0 or u <= margin:
                        return None
                    blocked.add((i, j))
        return blocked

    start = occupied(rear, front)
    sweep = occupied(rear - distance - stop_margin, front)
    end = occupied(rear - distance, front - distance)
    return start is not None and sweep == start and end is not None and not end
