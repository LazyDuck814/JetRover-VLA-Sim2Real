"""Manufacturer 240-degree servo calibration; model gripper endpoints are explicit."""
import math
TICK_RAD = math.radians(240) / 1000
NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint']
IDS = [1, 2, 3, 4, 5, 10]


def joint_angle_to_pulse(angle):
    pulse = 500 - float(angle) / TICK_RAD
    if not 0 <= pulse <= 1000:
        raise ValueError('Servo pulse outside 0..1000')
    return pulse


def model_to_pulse(values, config):
    if len(values) != 6 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError('Six finite model joints required')
    pulses = [joint_angle_to_pulse(v) for v in values[:5]]
    g = config['gripper']
    slope = (g['open_pulse'] - g['closed_pulse']) / (g['open_rad'] - g['closed_rad'])
    pulses.append(g['closed_pulse'] + (values[5] - g['closed_rad']) * slope)
    if any(v < 0 or v > 1000 for v in pulses):
        raise ValueError('Servo pulse outside 0..1000')
    return pulses


def pulse_to_model(pulses, config):
    if len(pulses) != 6 or any(not math.isfinite(float(v)) or v < 0 or v > 1000 for v in pulses):
        raise ValueError('Invalid measured servo pulses')
    q = [(500 - v) * TICK_RAD for v in pulses[:5]]
    g = config['gripper']
    q.append(g['closed_rad'] + (pulses[5] - g['closed_pulse']) * \
             (g['open_rad'] - g['closed_rad']) / (g['open_pulse'] - g['closed_pulse']))
    return q
