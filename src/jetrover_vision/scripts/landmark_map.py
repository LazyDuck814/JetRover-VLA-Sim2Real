"""Associate time-stamped detections in the map frame."""
import math
from statistics import median


class TrashboxTracker:
    def __init__(self, confirm_sec, max_gap_sec, tolerance_m):
        if (not math.isfinite(confirm_sec) or confirm_sec < 0
                or not all(math.isfinite(v) and v > 0 for v in (max_gap_sec, tolerance_m))):
            raise ValueError('Trashbox confirmation settings must be positive and finite')
        self.confirm_ns = round(confirm_sec * 1e9)
        self.max_gap_ns = round(max_gap_sec * 1e9)
        self.tolerance_m = tolerance_m
        self.reset()

    def reset(self):
        self.samples = []

    def observe(self, stamp_ns, position):
        if self.confirm_ns == 0:
            return tuple(position)
        if not all(math.isfinite(v) for v in position):
            return None
        if self.samples:
            _, anchor = self.samples[0]
            last_stamp = self.samples[-1][0]
            if stamp_ns <= last_stamp:
                return None
            if stamp_ns - last_stamp > self.max_gap_ns or math.dist(position[:2], anchor[:2]) > self.tolerance_m:
                self.reset()
        self.samples.append((stamp_ns, position))
        if len(self.samples) >= 3 and stamp_ns - self.samples[0][0] >= self.confirm_ns:
            point = tuple(median(axis) for axis in zip(*(xyz for _, xyz in self.samples)))
            self.reset()
            return point
        return None


class LandmarkMap:
    UPDATE_DISTANCE_M = .05

    def __init__(self, bin_label, bin_seconds, max_gap, bin_tolerance, unique_labels=(), object_seconds=.15):
        self.bin_label = bin_label
        self.bin_seconds = bin_seconds
        self.object_seconds = object_seconds
        self.max_gap = max_gap
        self.bin_tolerance = bin_tolerance
        self.unique_labels = frozenset(unique_labels)
        self.reset()

    def reset(self):
        self.tracks = []
        self.next_id = 1

    def observe(self, label, stamp, point, origin, used):
        if not all(math.isfinite(value) for value in (*point, *origin)):
            return None
        tolerance = self.bin_tolerance if label == self.bin_label else .12
        unique = label in self.unique_labels
        if unique:
            track = next((track for track in self.tracks if track['label'] == label), None)
            if track is not None and (track['id'] in used or stamp <= track['stamp']):
                return None
        else:
            candidates = [(math.dist(track['anchor'][:2], point[:2]), track['id'], track)
                          for track in self.tracks if track['label'] == label and track['id'] not in used]
            distance, _, track = min(candidates, default=(math.inf, 0, None))
            if distance > tolerance:
                track = None
        if track is None:
            self.tracks[:] = [row for row in self.tracks if row['record'] is not None or
                              stamp - row['stamp'] <= round(self.max_gap * 1e9)]
            seconds = self.bin_seconds if label == self.bin_label else self.object_seconds
            track = dict(id=self.next_id, label=label, anchor=point, record=None, stamp=stamp,
                         filter=TrashboxTracker(seconds, self.max_gap, tolerance))
            self.next_id += 1
            self.tracks.append(track)
        used.add(track['id'])
        track['stamp'] = stamp
        confirmed = track['filter'].observe(stamp, point)
        if confirmed is not None and (track['record'] is None or (unique and
                math.dist(track['anchor'][:2], confirmed[:2]) >= self.UPDATE_DISTANCE_M)):
            track['anchor'] = confirmed
            track['record'] = dict(id=track['id'], label=label, position=confirmed, origin=origin)
        return track['id'] if track['record'] is not None else None

    def records(self):
        return [track['record'] for track in self.tracks if track['record'] is not None]
