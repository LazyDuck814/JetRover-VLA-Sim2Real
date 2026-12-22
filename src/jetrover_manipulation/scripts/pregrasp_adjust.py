"""One small base-frame XYZ correction before closing; nominal USD kinematics."""
import numpy as np
import time
from place_geometry import FloorGuard


class PreGraspAdjust:
    def __init__(self):
        self.opened = False
        self.peak_open = 0.
        self.used = False
        self.bias = np.zeros(5)
        self.home = np.array([0., -.837, 2.0365, 1.1917, 0.])
        self.distance = 1.

    def trigger(self, actual, sent, target):
        self.opened |= actual[5] >= 1.
        self.peak_open = max(self.peak_open, float(actual[5]), float(sent[5]))
        away = np.max(np.abs(actual[:5] - self.home)) > .25
        # Catch the initial sustained closing request, before the former 1.0rad
        # crossing where policy arm targets may already have started lifting.
        threshold = min(1.35, self.peak_open - .12)
        return not self.used and self.opened and away and sent[5] > threshold and target[5] <= threshold

    def corrected_target(self, target):
        result = target.copy()
        # Fade the tiny joint correction during arm return, reaching zero at HOME.
        factor = min(1., float(np.max(np.abs(target[:5] - self.home))) / self.distance)
        result[:5] += self.bias * factor
        return result

    def plan(self, actual):
        guard = FloorGuard(minimum=.001)
        start = actual.copy()
        reference = guard.gripper_pose(start)
        desired = reference.copy()
        desired[:3, 3] += guard.base[:3, :3] @ np.array([-.006, 0., -.005])
        q = start.copy()

        def residual(q):
            pose = guard.gripper_pose(q)
            rotation = desired[:3, :3] @ pose[:3, :3].T
            angular = np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                                rotation[1, 0] - rotation[0, 1]]) * .5
            return np.r_[desired[:3, 3] - pose[:3, 3], angular * .1]
        for _ in range(30):
            error = residual(q)
            jac = np.empty((6, 5))
            for j in range(5):
                plus = q.copy()
                minus = q.copy()
                plus[j] += 1e-5
                minus[j] -= 1e-5
                jac[:, j] = (residual(plus) - residual(minus)) / (2e-5)
            step = np.linalg.lstsq(jac, -error, rcond=None)[0]
            q[:5] += np.clip(step, -.03, .03)
            if np.max(np.abs(step)) < 1e-8:
                break
        error = residual(q)
        if (not np.isfinite(q).all() or np.max(np.abs(q[:5])) > 2.08
                or np.linalg.norm(error[:3]) > .0002 or np.linalg.norm(error[3:]) > .0009):
            raise ValueError('Small XYZ correction cannot preserve this arm pose')
        lowest = min(guard.clearance(start + (q - start) * u)[0] for u in np.linspace(0, 1, 15))
        if lowest < .001:
            raise ValueError('Small XYZ correction would touch the nominal floor')
        self.bias = q[:5] - start[:5]
        self.distance = max(.01, float(np.max(np.abs(start[:5] - self.home))))
        return q, dict(delta_xyz_m=(guard.base[:3, :3].T @ (guard.gripper_pose(q)[:3, 3] - reference[:3, 3])).tolist(),
                       minimum_floor_clearance_m=lowest, joint_bias_rad=self.bias.tolist())


class PreGraspIncomplete(RuntimeError):
    def __init__(self, message, last):
        super().__init__(message)
        self.last_target = last.copy()


def execute_adjust(node, last, start, corrected, limit_target, record):
    """Open at the current arm pose, shift, then close; no model calls here."""
    opened = start.copy()
    opened[5] = 1.5
    shifted = corrected.copy()
    shifted[5] = 1.5
    closed = shifted.copy()
    closed[5] = .5
    for label, seconds, goal in [('open', .45, opened), ('shift', .7, shifted), ('close', .8, closed)]:
        _, actual, begin = node.snapshot()
        tick = begin
        origin = last.copy()
        close_command_time = None
        closed_since = None
        while True:
            _, actual, now = node.snapshot()
            if now - tick < 1e9 / 30:
                time.sleep(.002)
                continue
            u = min(1., (now - begin) / 1e9 / seconds)
            # Smooth arm translation; linear grip motion stays within its rate.
            blend = u * u * u * (10 + u * (-15 + 6 * u)) if label == 'shift' else u
            wanted = origin + (goal - origin) * blend
            last = limit_target(wanted, last, min((now - tick) / 1e9, .05))
            tick = now
            node.command(last, now)
            record({'event': 'pregrasp_command', 'phase': label, 'sim_ns': now,
                    'actual': actual.tolist(), 'sent': last.tolist()})
            command_complete = u >= 1 and np.max(np.abs(last - goal)) < 1e-6
            if command_complete and label != 'close':
                break
            if command_complete:
                if close_command_time is None:
                    close_command_time = now
                    print(
                        '[CLOSE WAIT] Arm held at grasp pose; waiting for measured r_joint <=0.65 rad.', flush=True)
                closed_since = (
                    now if closed_since is None else closed_since) if actual[5] <= .65 else None
                if closed_since is not None and now - closed_since >= 200_000_000:
                    record({'event': 'pregrasp_closed', 'sim_ns': now, 'actual': actual.tolist(),
                            'sent': last.tolist(), 'object_success_verified': False})
                    print(
                        '[CLOSE READY] Measured closing range reached; arm may resume policy motion.', flush=True)
                    break
                if now - close_command_time >= 2_000_000_000:
                    raise PreGraspIncomplete(
                        'Gripper did not reach closing range; arm lift withheld', last)
    return last
