"""Limit inward wrist tilt and reach error during the final real grasp descent."""
import math

import numpy as np

from servo_mapping import TICK_RAD


UPPER_ARM_M = .12941645
FOREARM_M = .12944463
# Fingertip reference from the baseline50 training geometry.
SHOULDER_Z_M = .119091082 + .07740269 + .0338648
TOOL_AXIAL_M = .1579529437045981
TOOL_OFFSET_M = .00518546512366252
MAX_FORWARD_CORRECTION_M = .008
MAX_JOINT_CORRECTION_RAD = .12
MAX_BASE_CORRECTION_RAD = 3 * TICK_RAD
DESCENT_HEIGHT_TOLERANCE_M = .002


def tool_offset(pitch, roll):
    normal = TOOL_OFFSET_M * math.cos(roll)
    return (math.sin(pitch) * TOOL_AXIAL_M + math.cos(pitch) * normal,
            math.cos(pitch) * TOOL_AXIAL_M - math.sin(pitch) * normal)


def fingertip(q):
    shoulder, elbow, wrist, roll = q[1:5]
    pitch = shoulder + elbow + wrist
    x, z = tool_offset(pitch, roll)
    return (UPPER_ARM_M * math.sin(shoulder) + FOREARM_M * math.sin(shoulder + elbow) + x,
            SHOULDER_Z_M + UPPER_ARM_M * math.cos(shoulder) + FOREARM_M * math.cos(shoulder + elbow) + z,
            pitch)


def solve_wrist(x, z, pitch):
    cosine = (x*x + z*z - UPPER_ARM_M**2 - FOREARM_M**2) / (2 * UPPER_ARM_M * FOREARM_M)
    if not -1. < cosine < 1.:
        return None
    elbow = math.acos(cosine)
    shoulder = math.atan2(x, z) - math.atan2(FOREARM_M * math.sin(elbow), UPPER_ARM_M + FOREARM_M * cosine)
    return np.array([shoulder, elbow, pitch - shoulder - elbow])


class VerticalDescent:
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor_x = None

    def correct(self, target, actual, last):
        actual_x, actual_z, actual_pitch = fingertip(actual)
        if actual_z > .085 or abs(actual_pitch - math.pi) > .20:
            self.reset()
            return target
        target_pose = fingertip(target)
        _, target_z, pitch = target_pose
        last_x, last_z, _ = fingertip(last)
        if (target_z < .015 or abs(pitch - math.pi) > .20
                or target_z > max(actual_z, last_z) + DESCENT_HEIGHT_TOLERANCE_M):
            return target

        corrected = self._correct_geometry(target, target_pose, actual_x, last_x, target_z < last_z).copy()
        # Aim for the calibrated joint-1 position using measured rather than
        # commanded position. Limit the feedback to three servo pulses.
        corrected[0] += np.clip(target[0] - actual[0], -MAX_BASE_CORRECTION_RAD, MAX_BASE_CORRECTION_RAD)

        # Correct the joints that are actually lagging on the inward side.
        # Use at most half of the measured tracking error per joint to avoid
        # chasing transient differences between the feedback and command rates.
        inward_lag = np.maximum(actual[1:4] - last[1:4], 0.)
        total_lag = float(np.sum(inward_lag))
        if actual_pitch > math.pi and total_lag > 0.:
            gain = min(.5, (actual_pitch - math.pi) / total_lag)
            minimum = np.maximum(-2.08, target[1:4] - MAX_JOINT_CORRECTION_RAD)
            corrected[1:4] = np.maximum(minimum, corrected[1:4] - gain * inward_lag)
        return corrected

    def _correct_geometry(self, target, target_pose, actual_x, last_x, descending):
        target_x, target_z, pitch = target_pose
        corrected = target
        if pitch > math.pi:
            corrected = target.copy()
            corrected[3] = max(-2.08, target[3] - min(pitch - math.pi, MAX_JOINT_CORRECTION_RAD))
            target_x, target_z, pitch = fingertip(corrected)
        if not descending:
            return corrected
        if self.anchor_x is None:
            self.anchor_x = actual_x
        # Keep the descent line and compensate when the measured arm follows
        # the last command on its inward side. The offset is not accumulated.
        inward_target = max(0., self.anchor_x - target_x)
        inward_tracking = max(0., last_x - actual_x)
        correction = min(MAX_FORWARD_CORRECTION_M, inward_target + inward_tracking)
        if correction <= .001 or target[2] <= 0.:
            return corrected
        ox, oz = tool_offset(pitch, target[4])
        z = target_z - SHOULDER_Z_M - oz
        for fraction in (1., .5, .25):
            x = target_x + fraction * correction - ox
            angles = solve_wrist(x, z, pitch)
            if angles is None:
                continue
            if np.max(np.abs(angles - target[1:4])) <= MAX_JOINT_CORRECTION_RAD and np.max(np.abs(angles)) <= 2.08:
                result = corrected.copy()
                result[1:4] = angles
                return result
        return corrected
