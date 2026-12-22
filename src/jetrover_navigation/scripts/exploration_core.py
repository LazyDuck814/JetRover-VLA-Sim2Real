"""Map pose and HOME persistence for the frontier bridge."""
import json
import math
from pathlib import Path


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def planar_pose(transform):
    return transform.translation.x, transform.translation.y, yaw(transform.rotation)


def save_home(filename, frame, pose, sim_time):
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    home = dict(frame=frame, x=pose[0], y=pose[1], yaw=pose[2], sim_time=sim_time)
    path.write_text(json.dumps(home, indent=2))
