"""Count real Gazebo robot-vs-fixture contacts independently of Nav2 outcome.

Contacts are supplied by the Integration-only fixture contact sensors via
ros_gz_bridge. The robot always touches the ground: do not mistake those
physics contacts for obstacle collisions. Count contiguous contact messages
with the same fixture as one collision episode, not a 100 Hz event flood.
"""
import re

FIXTURE = re.compile(r"nav2_lab_(?:box|human)_[0-9]{3}")


def _collision_name(value):
    return str(getattr(value, "name", value) or "")


def contacted_fixtures(contacts):
    """Return physical fixtures that have a contact involving scrobot."""
    matched = set()
    for contact in contacts:
        first = _collision_name(getattr(contact, "collision1", ""))
        second = _collision_name(getattr(contact, "collision2", ""))
        # Gazebo scoped collision names are model::link::collision.
        if "scrobot::" in first and FIXTURE.search(second):
            matched.add(FIXTURE.search(second).group())
        elif "scrobot::" in second and FIXTURE.search(first):
            matched.add(FIXTURE.search(first).group())
    return sorted(matched)


class CollisionMonitor:
    """Aggregates contacts for a single Integration trial."""
    def __init__(self, obstacle_count, episode_gap_s=0.25):
        self.obstacle_count = obstacle_count
        self.episode_gap_s = episode_gap_s
        self.samples = 0
        self.episodes = []
        self.last_seen = {}

    def add(self, contacts, sim_time_s, robot_pose=None, start_sim=None):
        self.samples += 1
        newly_started = []
        for name in contacted_fixtures(contacts):
            previous = self.last_seen.get(name)
            if previous is None or sim_time_s - previous > self.episode_gap_s:
                event = {
                    "obstacle": name,
                    "sim_s": round(sim_time_s, 5),
                    "t": round(max(0., sim_time_s - start_sim), 5)
                         if start_sim is not None else None,
                }
                if robot_pose is not None:
                    event["x"] = round(robot_pose["x"], 5)
                    event["y"] = round(robot_pose["y"], 5)
                self.episodes.append(event)
                newly_started.append(event)
            self.last_seen[name] = sim_time_s
        return newly_started

    def summary(self):
        # Empty cases have no obstacle sensor by design.
        available = self.samples > 0 or self.obstacle_count == 0
        return {
            "collision_count": len(self.episodes) if available else None,
            "collision_detected": bool(self.episodes) if available else None,
            "collision_monitor_samples": self.samples,
            "collision_monitor_available": available,
            "collision_obstacles": sorted({e["obstacle"] for e in self.episodes}),
        }
