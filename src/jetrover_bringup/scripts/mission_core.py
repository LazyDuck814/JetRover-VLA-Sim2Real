"""Pure event-driven mission sequence. No ROS or robot model dependency."""
import math


class TargetWindow:
    """Confirm distinct image timestamps inside a horizontal handover window."""

    def __init__(self, margin=.15, seconds=.2, frames=3, top=.1):
        if not 0 <= margin < .5 or not 0 <= top < 1 or seconds < 0 or frames < 1:
            raise ValueError('Invalid target handover window')
        self.margin, self.seconds, self.frames = margin, seconds, frames
        self.top = top
        self.reset()

    def reset(self):
        self.first = self.last = None
        self.count = 0
        self.ready = False

    def stamp_inside(self, target):
        try:
            w, h = float(target['width']), float(target['height'])
            x1, y1, x2, y2 = map(float, target['box'])
            stamp = target['stamp']
            now = int(stamp['sec']) + int(stamp['nanosec']) * 1e-9
            inside = (all(math.isfinite(v) for v in (w, h, x1, y1, x2, y2, now))
                      and w > 0 and h > 0 and self.margin * w <= x1 < x2 <= (1 - self.margin) * w
                      and self.top * h <= y1 < y2 <= h)
        except (KeyError, TypeError, ValueError, OverflowError):
            return None
        return now if inside else None

    def allows_entry(self, target):
        return self.stamp_inside(target) is not None and target['box'][3] < target['height']

    def update(self, target, valid):
        now = self.stamp_inside(target) if valid else None
        if now is None:
            self.reset()
            return False
        if self.last is not None and now == self.last:
            return self.ready
        if self.last is None or now < self.last or now - self.last > .5:
            self.reset()
            self.first = now
        self.last = now
        self.count += 1
        self.ready = self.count >= self.frames and now - self.first >= self.seconds - 1e-8
        return self.ready


class Mission:
    TERMINAL_STATES = frozenset(('IDLE', 'DONE', 'FAILED', 'RECOVERY_REQUIRED'))
    CHILD_STATES = {
        'approach': 'APPROACHING', 'grasp': 'GRASPING',
        'carry': 'CARRYING_HOME',
        'approach_pose': 'SETTING_APPROACH_POSE',
        'carry_pose': 'SETTING_CARRY_POSE', 'bin_approach': 'ALIGNING_BIN', 'bin_drop': 'DROPPING_IN_BIN',
    }
    ARM_STATES = frozenset(('GRASPING', 'RESETTING_GRASP', 'CARRYING_HOME',
                            'SETTING_APPROACH_POSE', 'SETTING_CARRY_POSE', 'DROPPING_IN_BIN'))
    RETURN_STATES = frozenset(('SETTING_CARRY_POSE', 'CARRYING_HOME', 'REQUESTING_HOME', 'RETURNING_HOME',
                              'NAVIGATING_BIN', 'ALIGNING_BIN', 'DROPPING_IN_BIN'))

    def __init__(self, execute=False, prepare_on_start=True,
                 travel_pose=False, collection=False, bin_drop_ready=False,
                 requested_objects=()):
        self.state = 'WAIT_READY' if execute else 'IDLE'
        self.travel_pose = travel_pose
        self.collection = collection
        self.bin_drop_ready = bin_drop_ready
        self.bin_ready = False
        self.requested_objects = tuple(requested_objects)
        self.collected_objects = set()
        self.active_object = None
        self.completed_picks = 0
        self.approach_pose_ready = not (prepare_on_start and travel_pose)
        self.nav_revision = 0
        self.stop_revision = 0
        self.stop_ack = False
        self.idle_after_stop = False
        self.stop_purpose = 'approach'
        self.reason = ''

    @property
    def collection_complete(self):
        if self.requested_objects:
            return not self.remaining_objects
        return self.completed_picks >= 1

    @property
    def remaining_objects(self):
        return set(self.requested_objects) - self.collected_objects

    def fail(self, reason):
        if self.state == 'FAILED':
            return []
        self.state = 'FAILED'
        self.reason = reason
        return ['hold', 'kill_child', 'stop_navigation']

    def prepare(self):
        if self.state == 'WAIT_READY' and not self.approach_pose_ready:
            self.state = 'SETTING_APPROACH_POSE'
            return ['hold', 'spawn_approach_pose']
        return []

    def ready(self):
        if self.state != 'WAIT_READY':
            return []
        if not self.approach_pose_ready:
            return self.prepare()
        self.state = 'STARTING_EXPLORATION'
        return ['hold', 'start_navigation']

    def target(self, valid, mapped=False, label=None):
        can_leave_ready = self.collection and self.state == 'WAIT_READY' and self.approach_pose_ready
        if not valid or not (self.state == 'EXPLORING' or can_leave_ready):
            return []
        if self.collection:
            if not self.bin_ready or self.collection_complete:
                return []
            if self.requested_objects and label not in self.remaining_objects:
                return []
            self.active_object = label
        return self.stop('object' if mapped else 'approach')

    def recover(self, reason):
        self.state, self.reason = 'RECOVERY_REQUIRED', reason
        return ['hold', 'kill_child', 'stop_navigation']

    def seek_bin(self):
        self.state = 'NAVIGATING_BIN'
        return ['hold', 'navigate_landmark']

    def request_home(self):
        self.state = 'REQUESTING_HOME'
        return ['hold', 'return_home']

    def landmark_result(self, ok):
        if self.state == 'NAVIGATING_OBJECT':
            if ok:
                return self.start_object_approach()
            self.state = 'WAIT_READY'
            return ['hold']
        if self.state == 'NAVIGATING_BIN':
            if not ok:
                return self.recover('Could not reach the bin while carrying the object')
            self.state = 'ALIGNING_BIN'
            return ['approach_velocity', 'spawn_bin_approach']
        return []

    def approach_lost(self):
        if self.state != 'APPROACHING':
            return []
        if self.travel_pose:
            self.state = 'SETTING_APPROACH_POSE'
            self.approach_pose_ready = False
            return ['hold', 'kill_child', 'spawn_approach_pose']
        self.state = 'STARTING_EXPLORATION'
        return ['hold', 'kill_child', 'start_navigation']

    def start_object_approach(self):
        self.state = 'APPROACHING'
        return ['approach_velocity', 'spawn_approach']

    def grasp_timeout(self):
        if self.state != 'GRASPING':
            return []
        self.state = 'RESETTING_GRASP'
        return ['hold', 'kill_child', 'spawn_carry']

    def stop(self, purpose):
        self.state = 'STOPPING_NAVIGATION'
        self.stop_revision = self.nav_revision
        self.stop_ack = self.idle_after_stop = False
        self.stop_purpose = purpose
        return ['hold', 'kill_child', 'stop_navigation']

    def handover(self):
        if self.state != 'STOPPING_NAVIGATION' or not (self.stop_ack and self.idle_after_stop):
            return []
        if self.stop_purpose == 'home':
            self.state = 'CARRYING_HOME'
            return ['hold', 'spawn_carry']
        if self.stop_purpose == 'object':
            self.state = 'NAVIGATING_OBJECT'
            return ['hold', 'navigate_landmark']
        return self.start_object_approach()

    def service(self, kind, ok):
        expected = {'start_navigation': 'STARTING_EXPLORATION',
                    'stop_navigation': 'STOPPING_NAVIGATION', 'return_home': 'REQUESTING_HOME'}
        if self.state != expected.get(kind):
            return []
        if not ok:
            return self.fail(kind + ' rejected')
        if kind == 'start_navigation':
            self.state = 'EXPLORING'
            return ['navigation_velocity']
        if kind == 'stop_navigation':
            self.stop_ack = True
            # Require an IDLE publication AFTER the stop service reply, not
            # an old/latched IDLE received during discovery or before cancel.
            self.idle_after_stop = False
            return self.handover()
        self.state = 'RETURNING_HOME'
        return ['navigation_velocity']

    def navigation(self, text):
        self.nav_revision += 1
        if 'CLOCK_RESET' in text:
            return self.fail(text)
        if (self.state == 'STOPPING_NAVIGATION' and self.stop_ack
                and text == 'IDLE' and self.nav_revision > self.stop_revision):
            self.idle_after_stop = True
            return self.handover()
        if self.state == 'RETURNING_HOME':
            if text == 'HOME_REACHED':
                self.state = 'DONE'
                return ['hold']
            if text in ('HOME_FAILED', 'GOAL_REJECTED') or text.startswith('GOAL_ERROR'):
                return self.fail(text)
        return []

    def child_exit(self, kind, code, marker):
        if kind == 'carry' and self.state == 'RESETTING_GRASP':
            if code == 0 and marker:
                return self.after_grasp()
            return self.recover(f'Arm return failed: exit={code}, completion={marker}')
        if self.state != self.CHILD_STATES.get(kind):
            return []
        if code != 0 or not marker:
            if kind in ('bin_approach', 'bin_drop'):
                return self.recover(f'{kind} failed: exit={code}, completion={marker}')
            return self.fail(f'{kind} failed: exit={code}, completion={marker}')
        if kind == 'approach_pose':
            self.approach_pose_ready = True
            self.state = 'WAIT_READY'
            return ['hold']
        if kind == 'approach':
            self.state = 'GRASPING'
            return ['hold', 'spawn_grasp']
        if kind == 'bin_approach':
            if not self.bin_drop_ready:
                return self.recover('Aligned at bin; no calibrated drop trajectory was supplied')
            self.state = 'DROPPING_IN_BIN'
            return ['hold', 'spawn_bin_drop']
        if kind == 'bin_drop':
            if self.requested_objects:
                if self.active_object not in self.remaining_objects:
                    return self.recover('Drop completed without an active, uncollected requested object')
                self.collected_objects.add(self.active_object)
            self.active_object = None
            self.completed_picks += 1
            if self.collection_complete:
                return self.request_home()
            self.state = 'WAIT_READY'
            self.approach_pose_ready = not self.travel_pose
            return self.prepare() or ['hold']
        if kind == 'grasp':
            return self.after_grasp()
        if self.collection and kind == 'carry_pose':
            return self.seek_bin()
        return self.request_home()

    def after_grasp(self):
        if self.travel_pose:
            self.state = 'SETTING_CARRY_POSE'
            return ['hold', 'spawn_carry_pose']
        return self.seek_bin() if self.collection else self.request_home()


def landmark_goal(record, standoff):
    """Face the landmark from the side on which it was observed."""
    x, y = record['position'][:2]
    dx, dy = x - record['origin'][0], y - record['origin'][1]
    distance = math.hypot(dx, dy)
    if distance < .05:
        raise ValueError('Landmark and observation origin are too close')
    return x - standoff * dx / distance, y - standoff * dy / distance, math.atan2(dy, dx)


class VelocitySelection:
    def __init__(self, timeout):
        self.timeout = timeout
        self.mode = 'hold'
        self.heartbeat = None
        self.command = None

    def select(self, mode, now):
        if mode not in ('hold', 'navigation', 'approach'):
            mode = 'hold'
        if mode != self.mode:
            self.command = None
        self.mode, self.heartbeat = mode, now

    def receive(self, source, msg, now):
        if source == self.mode and self.mode != 'hold':
            self.command = (msg, now)

    def output(self, now):
        if self.mode == 'hold' or self.heartbeat is None or now - self.heartbeat > self.timeout:
            return None
        if self.command is None or now - self.command[1] > self.timeout:
            return None
        return self.command[0]
