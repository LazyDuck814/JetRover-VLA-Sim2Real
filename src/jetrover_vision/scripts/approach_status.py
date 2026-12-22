"""Convert detections into lateral alignment and approach range measurements."""
import math


def frame_stamp_ns(result):
    stamp = result.get('stamp') or {}
    return stamp.get('sec', 0) * 1_000_000_000 + stamp.get('nanosec', 0)


def within_center_band(result, margin_ratio):
    width = result['width']
    return abs(result['grasp_x'] - width // 2) <= int(width * margin_ratio)


class GraspConfirmation:
    FINAL_M = .030
    OVERSHOOT_M = .003

    def __init__(self):
        self.close_view = None
        self.misses = 0
        self.last_missing = 0
        self.steering_margin = None
        self.final_alignment = False
        self.too_close_stamp = None
        self.overshoot = None

    def update_distance(self, result, distance, centered, stopped):
        """Keep final alignment through depth jitter, turns and missed frames."""
        if not result.get('wrist_ready') or not result['depth_valid']:
            return
        depth = result['distance_m']
        # Align before the last 10 cm so yaw corrections have room for chassis drift.
        self.final_alignment |= depth <= distance + .10
        if not self.final_alignment:
            return
        too_close = depth < distance - self.OVERSHOOT_M
        result['reached'] = centered and not too_close and depth <= distance
        if not too_close:
            self.too_close_stamp = None
            return
        stamp = result.get('depth_stamp_ns') or frame_stamp_ns(result)
        if stopped and self.too_close_stamp is not None and stamp > self.too_close_stamp:
            self.overshoot = depth
        self.too_close_stamp = stamp
        result['range_block'] = 'too_close'

    def remember(self, result, distance, drive_margin):
        self.misses = 0
        self.last_missing = 0
        self.close_view = None
        if (result.get('wrist_ready') and result['depth_valid']
                and distance - self.OVERSHOOT_M <= result['distance_m'] <= distance
                and within_center_band(result, drive_margin)):
            self.close_view = result

    def lost_close_view(self, result, now_ns):
        view = self.close_view
        if not view:
            return False
        stamp = frame_stamp_ns(result)
        if (result.get('conflicting_id') or now_ns - frame_stamp_ns(view) > 1_000_000_000
                or now_ns < frame_stamp_ns(view) - 50_000_000):
            self.close_view = None
            return False
        if (result.get('stale', True) or stamp <= max(frame_stamp_ns(view), self.last_missing)
                or not -50_000_000 <= now_ns - stamp <= 500_000_000):
            return False
        self.last_missing = stamp
        self.misses += 1
        bottom = view['box'][3] >= .92 * view['height']
        return self.misses >= (2 if bottom else 3)

    def retain_steering(self, result):
        """Carry only the steering band across an RGB-only frame, never the distance."""
        if not result['found']:
            self.steering_margin = None
        elif result['depth_valid']:
            self.steering_margin = result.get('steering_margin')
        elif self.steering_margin is not None:
            result['steering_margin'] = self.steering_margin
            if within_center_band(result, self.steering_margin):
                result['direction'] = 'center'


class PostStopFrames:
    """Admit only frames captured after the base settles."""

    def __init__(self, settling=.15):
        self.settling_ns = round(settling * 1_000_000_000)
        self.min_frame_ns = 0

    def stop(self, ros_now_ns):
        self.min_frame_ns = ros_now_ns + self.settling_ns

    def accepts(self, result):
        return frame_stamp_ns(result) >= self.min_frame_ns


def adapt_status(source, distance_threshold=.35, center_margin_ratio=.02, target_x=None,
                 base_frame='base_link', camera_depth_offset=0., drive_center_margin=None,
                 base_tolerance=None):
    result = dict(source)
    result.update(direction='', reached=False, depth_valid=False, depth_from_memory=False)
    if not source.get('found') or source.get('stale', True):
        result['found'] = False
        return result
    box = source.get('box')
    width = source.get('width', 0)
    if not box or len(box) != 4 or width <= 0:
        result['found'] = False
        return result
    grasp_x = int(round((box[0] + box[2]) / 2))
    center_margin = int(width * center_margin_ratio)
    result['grasp_x'] = grasp_x
    result['direction'] = ('left' if grasp_x < width // 2 - center_margin else
                           'right' if grasp_x > width // 2 + center_margin else 'center')
    point = source.get('target_xyz_camera')
    if source.get('depth_valid') and point and len(point) == 3:
        distance = float(point[2])
        if math.isfinite(distance) and distance > 0:
            distance += camera_depth_offset
            result.update(depth_valid=True, distance_m=distance,
                          reached=distance <= distance_threshold and result['direction'] == 'center')
            if target_x is None and drive_center_margin is not None and distance > distance_threshold + GraspConfirmation.FINAL_M:
                result['steering_margin'] = drive_center_margin
                if within_center_band(result, drive_center_margin):
                    result['direction'] = 'center'
    base = source.get('target_xyz_base')
    valid = (source.get('base_valid') is True and source.get('base_frame') == base_frame
             and isinstance(base, (list, tuple)) and len(base) == 3
             and all(isinstance(v, (int, float)) and math.isfinite(v) for v in base))
    result['base_forward_m'] = float(base[0]) if valid else None
    if target_x is not None:
        if valid and base_tolerance is not None:
            # Aim at the measured bin wall in chassis coordinates, independent of wrist pitch.
            lateral = base[1]
            result['direction'] = ('left' if lateral > base_tolerance else
                                   'right' if lateral < -base_tolerance else 'center')
            result['base_lateral_m'] = lateral
        result['reached'] = bool(valid and result['depth_valid']
                                 and 0 < base[0] <= target_x and result['direction'] == 'center')
        if not valid:
            result['found'] = False
            result['depth_valid'] = False
    return result


class RealApproach:
    def __init__(self):
        self.clear()

    def clear(self):
        self.center = None
        self.distance = None
        self.expires = 0.
        self.last_depth_stamp = None

    def observe(self, result, now, threshold):
        if not result['found']:
            self.distance = None
            return False
        left, top, right, bottom = result['box']
        center = (result['grasp_x'], round(top + .72 * (bottom - top)))
        if self.center and (abs(center[0] - self.center[0]) > max(20, (right - left) / 2)
                            or abs(center[1] - self.center[1]) > max(20, (bottom - top) / 2)):
            self.clear()
        if result['depth_valid']:
            self.center = center
            self.distance = result['distance_m']
            stamp = result.get('depth_stamp_ns')
            new_depth = stamp is not None and (self.last_depth_stamp is None or stamp > self.last_depth_stamp)
            if new_depth:
                self.expires = now + 1.
                self.last_depth_stamp = stamp
            return bool(result['reached'])
        if self.distance is not None and now <= self.expires:
            result.update(depth_from_memory=True, depth_valid=True, distance_m=self.distance)
            # Keep the base stopped if the last measurement already reached the target.
            result['reached'] = self.distance <= threshold and result['direction'] == 'center'
        return False
