"""Baseline50 Hermite return reversed for lowering; no ROS imports."""
import numpy as np

BIN_REACH = 'move above bin opening'
BIN_LOWER = 'lower vertically into bin'
BIN_OPEN = 'open gripper to release'


def ease(u):
    u = min(1., max(0., u))
    return u * u * u * (10 + u * (-15 + 6 * u))


class Path:
    def __init__(self, knots):
        self.points = np.asarray(knots, dtype=float)
        if self.points.shape != (7, 5) or not np.isfinite(self.points).all():
            raise ValueError('Expected seven finite calibrated five-joint poses')
        self.slopes = np.zeros_like(self.points)
        # Derivatives with respect to normalized segment coordinate.
        for i in range(1, 6):
            for j in range(5):
                a = self.points[i, j] - self.points[i - 1, j]
                b = self.points[i + 1, j] - self.points[i, j]
                self.slopes[i, j] = 2 * a * b / (a + b) if a * b > 0 else 0.

    def sample(self, u):
        t = min(1., max(0., u)) * 6
        i = min(5, int(t))
        s = t - i
        a, b = self.points[i:i + 2]
        va, vb = self.slopes[i:i + 2]
        return ((2 * s**3 - 3 * s * s + 1) * a + (s**3 - 2 * s * s + s) * va
                + (-2 * s**3 + 3 * s * s) * b + (s**3 - s * s) * vb)


def home_angles(config):
    if config.get('carry_only') and 'home_rad' in config:
        angles = np.asarray(config['home_rad'], dtype=float)
        if angles.shape != (5,) or not np.isfinite(angles).all():
            raise ValueError('Expected five finite HOME joint angles')
        return angles
    return config['return_knots_rad'][-1]


def carry_segment(config, actual, home):
    # Peak speed of the quintic interpolation is 1.875 times its mean.
    speed = float(config.get('align_max_speed_rad_s', .25))
    if not np.isfinite(speed) or speed <= 0:
        raise ValueError('Invalid carry alignment speed')
    align_time = max(float(config['align_seconds']), 1.875 * \
                     float(np.max(np.abs(home[:5] - actual[:5]))) / speed)
    return 'align carry at HOME', align_time, lambda u: actual + (home - actual) * ease(u)


def segments(config, actual):
    actual = np.asarray(actual, dtype=float)
    vertical_drop = config.get('bin_drop') and 'vertical_knots_rad' in config
    held = float(config['hold_rad'] if vertical_drop else actual[5])
    if not 0 <= held <= 1.5:
        raise ValueError('Gripper out of range')

    def pose(q, g): return np.r_[q, g]
    home = pose(home_angles(config), held)
    if config.get('carry_only'):
        return [carry_segment(config, actual, home)]

    path = Path(config['return_knots_rad'])
    low = pose(path.sample(0.), held)
    opened = float(config['open_rad'])
    if not 0 <= opened <= 1.5:
        raise ValueError('Gripper out of range')
    if vertical_drop:
        outbound = Path([*config['return_knots_rad'][:-1], actual[:5]])
        vertical = Path(config['vertical_knots_rad'])
        release = vertical.sample(1.)
        return [
            (BIN_REACH, config['lower_seconds'], lambda u: pose(outbound.sample(1 - u), held)),
            (BIN_LOWER, config['vertical_seconds'], lambda u: pose(vertical.sample(u), held)),
            (BIN_OPEN, config['open_seconds'], lambda u: pose(release, held + (opened - held) * ease(u))),
            ('raise vertically from bin', config['vertical_seconds'], lambda u: pose(vertical.sample(1 - u), opened)),
            ('return empty arm HOME', config['return_seconds'], lambda u: pose(path.sample(u), opened)),
        ]
    if config.get('reset_only', False):
        return [
            carry_segment(config, actual, home),
            ('open empty gripper at HOME', config['open_seconds'],
             lambda u: pose(home[:5], held + (opened - held) * ease(u))),
        ]
    return [
        carry_segment(config, actual, home),
        (BIN_REACH if config.get('bin_drop') else 'lower at HOME release position',
         config['lower_seconds'], lambda u: pose(path.sample(1 - u), held)),
        (BIN_OPEN, config['open_seconds'],
         lambda u: pose(low[:5], held + (opened - held) * ease(u))),
        ('release pause', config['release_pause_seconds'], lambda u: pose(low[:5], opened)),
        ('return empty arm HOME', config['return_seconds'], lambda u: pose(path.sample(u), opened)),
    ]
