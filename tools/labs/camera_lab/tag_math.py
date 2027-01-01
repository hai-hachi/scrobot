"""Standalone AprilTags Lab geometry and ground-truth comparisons.

The simulation tags have planar +X normals and 90 degree separation on
each pole. The detector uses camera optical frame (+Z forward, +X right).
The camera transform matches the RealSense mount on scrobot_description:
  screw xyz=(0.110, 0, 0.2275), pitch=+15 degrees
  screw -> link=(0.0106, 0.0175, 0.0125)
  link -> color=(0, 0.015, 0).
"""
from __future__ import annotations
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

# Use the Lighting Lab's CALIBRATED venue clearance and avoid positioning
# beyond the floor already published in the court SDF.
WS = Path(__file__).resolve().parents[3]
LIGHTING_CONFIG = WS / "tools/labs/configs/labs/lighting_lab.yaml"
PUBLISHED_COURT = WS / "src/scrobot_simulation/worlds/badminton_court.sdf"
COURT_LENGTH, COURT_WIDTH = 15.4, 7.2
ROBOT_EDGE_MARGIN = 0.30  # keep camera proxy inside the outer venue boundary


def venue_bounds(lighting_path=LIGHTING_CONFIG, court_path=PUBLISHED_COURT):
    settings = yaml.safe_load(Path(lighting_path).read_text(encoding="utf-8"))
    venue = settings["venue"]
    cx, cy = float(venue["clearance_x"]), float(venue["clearance_y"])
    if not all(math.isfinite(v) and v >= 0 for v in (cx, cy)):
        raise ValueError("Lighting Lab venue clearances must be finite and nonnegative")
    configured_x = COURT_LENGTH + 2 * cx
    configured_y = COURT_WIDTH + 2 * cy
    published = ET.parse(court_path).getroot().find(
        './/model[@name="court_floor"]/link/collision/geometry/box/size'
    )
    if published is None or not published.text:
        raise ValueError("Cannot find published court floor bounds")
    dimensions = [float(x) for x in published.text.split()]
    # Each lab consumes the current SAVED Lighting Lab YAML directly, not
    # the last published production floor. AprilTags Lab regenerates its
    # floor/walls to these calibrated dimensions at scene launch.
    floor_x = configured_x
    floor_y = configured_y
    if floor_x / 2 <= ROBOT_EDGE_MARGIN or floor_y / 2 <= ROBOT_EDGE_MARGIN:
        raise ValueError("Venue floor too small for robot placement")
    return {
        "clearance_x": cx, "clearance_y": cy,
        "floor_x": floor_x, "floor_y": floor_y,
        "limit_x": round(floor_x / 2 - ROBOT_EDGE_MARGIN, 5),
        "limit_y": round(floor_y / 2 - ROBOT_EDGE_MARGIN, 5),
        "lighting_config_matches_published_floor": (
            abs(configured_x - dimensions[0]) < 0.001 and
            abs(configured_y - dimensions[1]) < 0.001
        ),
    }


VENUE = venue_bounds()

POLE_RADIUS = 0.025
PLATE_QUIET_BORDER_FACTOR = 8 / 6
INWARD_ANGLE_DEG = 45.0
POLES = {0: (0.0, +3.05), 1: (0.0, -3.05),
         2: (0.0, +3.05), 3: (0.0, -3.05)}
CAMERA_OFFSET = (0.1206, 0.0325, 0.2400)
CAMERA_PITCH = math.radians(15.0)
MIN_DISTANCE, MAX_DISTANCE = 0.4, 12.0

TAG_DEFAULT = {
    "size": 0.10, "height": 0.15, "noise_sigma": 0.0,
    "tag_id": 0, "robot_x": 1.47, "robot_y": 1.58, "robot_yaw": 135.0,
    # Production localization and tag-approach parameters. These are saved
    # with the AprilTags Lab config and published only after explicit confirm.
    "max_tag_distance": 10.0,
    "relocalization_max_distance": 10.0,
    "max_detection_distance": 10.0,
    "default_target_distance": 0.90,
}


def validate(tag):
    if not isinstance(tag, dict) or (set(tag) - set(TAG_DEFAULT)):
        raise ValueError("Unexpected AprilTag settings keys")
    # Older saved AprilTags YAML files predate the production range fields.
    # Preserve backwards compatibility by filling those fields from defaults.
    tag = {**TAG_DEFAULT, **tag}
    result = {}
    for key, low, high in (
        ("size", 0.04, 0.25), ("height", 0.12, 1.50),
        ("noise_sigma", 0.0, 50.0),
        ("robot_x", -VENUE["limit_x"], VENUE["limit_x"]),
        ("robot_y", -VENUE["limit_y"], VENUE["limit_y"]),
        ("robot_yaw", -180.0, 180.0),
        ("max_tag_distance", 0.1, 20.0),
        ("relocalization_max_distance", 0.1, 20.0),
        ("max_detection_distance", 0.1, 20.0),
        ("default_target_distance", 0.1, 20.0),
    ):
        value = tag[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(key + " must be numeric")
        value = float(value)
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(key + f" must be in [{low}, {high}]")
        result[key] = value
    if result["relocalization_max_distance"] > result["max_tag_distance"]:
        raise ValueError(
            "Relocalization max distance cannot exceed the localizer max tag distance"
        )
    if result["default_target_distance"] > result["max_detection_distance"]:
        raise ValueError(
            "Default target distance cannot exceed the approach max detection distance"
        )
    if result["height"] < result["size"] * PLATE_QUIET_BORDER_FACTOR / 2 + 0.008:
        raise ValueError("Tag height must clear the court floor by 8 mm at the selected plate size")
    if type(tag["tag_id"]) is not int or tag["tag_id"] not in POLES:
        raise ValueError("Tag ID must be 0..3")
    result["tag_id"] = tag["tag_id"]
    return result


def heading(tag_id):
    a = math.radians(INWARD_ANGLE_DEG)
    return {0: -a, 1: a, 2: -math.pi + a, 3: math.pi - a}[tag_id]


def mount_radius(size, clearance=0.010):
    """Minimum plate-center offset to avoid intersection on same pole.

    Two surface planes with angle Δ=90° and equal normal offsets R intersect
    at a tangential distance R*tan(Δ/2) from each center. Keep that greater
    than half of the full textured plate width (active edge + quiet border),
    with a positive margin; also clear the actual 25 mm pole radius.
    """
    plate = size * PLATE_QUIET_BORDER_FACTOR
    delta = math.radians(90.0)
    return round(max(
        (plate / 2 + clearance) / math.tan(delta / 2),
        POLE_RADIUS + 0.006), 6)


def plate_separation_margin(size, radius):
    """Positive gap along the projected tangential intersection direction."""
    return radius * math.tan(math.pi / 4) - size * PLATE_QUIET_BORDER_FACTOR / 2


def tag_pose(tag_id, config):
    px, py = POLES[tag_id]
    a = heading(tag_id)
    r = mount_radius(config["size"])
    return {
        "x": px + r * math.cos(a),
        "y": py + r * math.sin(a),
        "z": config["height"], "yaw": a,
    }


def head_on_pose(tag_id, distance, config, heading_offset_deg=0.0):
    """Robot base pose, where distance is horizontal base-to-tag distance."""
    if not MIN_DISTANCE <= distance <= MAX_DISTANCE:
        raise ValueError("Head-on test distance outside [0.4, 12.0] m")
    t = tag_pose(tag_id, config)
    a = t["yaw"]
    x = t["x"] + distance * math.cos(a)
    y = t["y"] + distance * math.sin(a)
    yaw = (math.degrees(a) + 180 + heading_offset_deg + 180) % 360 - 180
    if not (-VENUE["limit_x"] <= x <= VENUE["limit_x"] and
            -VENUE["limit_y"] <= y <= VENUE["limit_y"]):
        raise ValueError(
            f"Robot pose ({x:.2f}, {y:.2f}) m would exceed the Lighting Lab "
            f"venue limits (+/-{VENUE['limit_x']:.2f} X, "
            f"+/-{VENUE['limit_y']:.2f} Y) m. "
            "Reduce sweep distance or publish a larger venue."
        )
    return {"robot_x": round(x, 5), "robot_y": round(y, 5),
            "robot_yaw": round(yaw, 5)}


def optical_vector(robot_x, robot_y, robot_yaw, world_vector):
    """World displacement -> camera optical frame with pitched robot mount."""
    theta = math.radians(robot_yaw)
    ct, st = math.cos(theta), math.sin(theta)
    wx, wy, wz = world_vector
    # inverse base yaw
    bx, by, bz = ct * wx + st * wy, -st * wx + ct * wy, wz
    # inverse camera pitch
    cp, sp = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    cx, cy, cz = cp * bx - sp * bz, by, sp * bx + cp * bz
    # camera frame X-forward/Y-left/Z-up -> optical X-right/Y-down/Z-forward
    return (-cy, -cz, cx)


def expected_translation(config):
    tag = tag_pose(config["tag_id"], config)
    theta = math.radians(config["robot_yaw"])
    ct, st = math.cos(theta), math.sin(theta)
    dx, dy, dz = CAMERA_OFFSET
    camera_x = config["robot_x"] + ct * dx - st * dy
    camera_y = config["robot_y"] + st * dx + ct * dy
    camera_z = dz
    return optical_vector(
        config["robot_x"], config["robot_y"], config["robot_yaw"],
        (tag["x"]-camera_x, tag["y"]-camera_y, tag["z"]-camera_z)
    )


def expected_normal(config):
    a = heading(config["tag_id"])
    return optical_vector(config["robot_x"], config["robot_y"],
                          config["robot_yaw"], (math.cos(a), math.sin(a), 0))


def rotate_quaternion(q, v):
    x, y, z, w = q
    # q v q^-1 using double cross product
    tx = 2 * (y*v[2] - z*v[1])
    ty = 2 * (z*v[0] - x*v[2])
    tz = 2 * (x*v[1] - y*v[0])
    return (v[0] + w*tx + y*tz - z*ty,
            v[1] + w*ty + z*tx - x*tz,
            v[2] + w*tz + x*ty - y*tx)


def optical_frame_matches(tf_parent, image_frame):
    """Only compare TF translation directly when its frame matches the image.

    Gazebo Harmonic's ros_gz_image bridge can publish 'color_optical_frame'
    even if the sensor SDF requests 'camera_color_optical_frame'.
    We must use the ACTUAL incoming image frame, not a hard-coded alias.
    """
    a = str(tf_parent or "").lstrip("/")
    b = str(image_frame or "").lstrip("/")
    return bool(a and b and a == b and a.endswith("_optical_frame"))


def comparison(config, position, quaternion=None):
    """Pose error vs known Gazebo geometry at the commanded static base pose.

    Translation is in camera optical axes. Normal-axis comparison uses
    unsigned plate normal (not full roll/pitch/yaw from tag texture rotation).
    """
    truth = expected_translation(config)
    if not all(math.isfinite(v) for v in position):
        return None
    delta = [float(position[i])-truth[i] for i in range(3)]
    err = math.sqrt(sum(v*v for v in delta))
    measured_range = math.sqrt(sum(v*v for v in position))
    true_range = math.sqrt(sum(v*v for v in truth))
    bearing = math.degrees(math.atan2(position[0],position[2])) if position[2] else 90.0
    true_bearing = math.degrees(math.atan2(truth[0],truth[2])) if truth[2] else 90.0
    diff_bearing = (bearing-true_bearing+180)%360-180
    result = {
        "position_error_m": err,
        "range_error_m": measured_range-true_range,
        "bearing_error_deg": diff_bearing,
        "true_range_m": true_range,
        "measured_range_m": measured_range,
    }
    if quaternion is not None:
        normal = expected_normal(config)
        estimated = rotate_quaternion(quaternion, (0, 0, 1))
        dot = sum(normal[i]*estimated[i] for i in range(3))
        dot = max(-1.0, min(1.0, dot))
        result["normal_axis_error_deg"] = math.degrees(math.acos(abs(dot)))
    return result


def sweep_values(start, end, step):
    for value in (start, end, step):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(float(value))):
            raise ValueError("Sweep values must be finite numbers")
    start, end, step = float(start), float(end), float(step)
    if step <= 0 or end <= start:
        raise ValueError("Sweep needs an increasing range and positive step")
    count = int(math.floor((end - start) / step + 1e-9)) + 1
    values = [round(start + index * step, 8) for index in range(count)]
    if end - values[-1] > step * 1e-8:
        values.append(round(end, 8))
    else:
        values[-1] = round(end, 8)
    return values


# Coordinate transforms for reconstructing the planar robot pose from a detected
# tag. Frame notation is R_A_B: coordinates in B expressed in A.
def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b)))
             for j in range(len(b[0]))] for i in range(len(a))]


def _transpose(a):
    return [list(row) for row in zip(*a)]


def _matvec(a, v):
    return [sum(a[i][j] * v[j] for j in range(len(v)))
            for i in range(len(a))]


def _optical_from_base():
    cp, sp = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    # Optical X=right, Y=down, Z=forward; base X=forward, Y=left, Z=up.
    return [[0.0, -1.0, 0.0],
            [-sp, 0.0, -cp],
            [cp, 0.0, -sp]]


def _rotation_z(yaw_rad):
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _world_from_tag(tag_id, config):
    a = tag_pose(tag_id, config)["yaw"]
    # AprilTag axes: +X along the printed plate, +Y up, +Z outward.
    return [[-math.sin(a), 0.0, math.cos(a)],
            [ math.cos(a), 0.0, math.sin(a)],
            [0.0, 1.0, 0.0]]


def quaternion_matrix(quaternion):
    """Return a normalized quaternion's 3x3 rotation matrix (x,y,z,w)."""
    if len(quaternion) != 4:
        raise ValueError("Quaternion must contain x, y, z and w")
    x, y, z, w = (float(v) for v in quaternion)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Quaternion must be finite and nonzero")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return [
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ]


def matrix_quaternion(matrix):
    """Convert a 3x3 rotation matrix to normalized x,y,z,w quaternion."""
    m = matrix
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2
        w = .25 * scale
        x = (m[2][1] - m[1][2]) / scale
        y = (m[0][2] - m[2][0]) / scale
        z = (m[1][0] - m[0][1]) / scale
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        scale = math.sqrt(max(0.0, 1.0 + m[0][0] - m[1][1] - m[2][2])) * 2
        x = .25 * scale
        y = (m[0][1] + m[1][0]) / scale
        z = (m[0][2] + m[2][0]) / scale
        w = (m[2][1] - m[1][2]) / scale
    elif m[1][1] > m[2][2]:
        scale = math.sqrt(max(0.0, 1.0 + m[1][1] - m[0][0] - m[2][2])) * 2
        x = (m[0][1] + m[1][0]) / scale
        y = .25 * scale
        z = (m[1][2] + m[2][1]) / scale
        w = (m[0][2] - m[2][0]) / scale
    else:
        scale = math.sqrt(max(0.0, 1.0 + m[2][2] - m[0][0] - m[1][1])) * 2
        x = (m[0][2] + m[2][0]) / scale
        y = (m[1][2] + m[2][1]) / scale
        z = .25 * scale
        w = (m[1][0] - m[0][1]) / scale
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Rotation matrix cannot be converted to a quaternion")
    return (x/norm, y/norm, z/norm, w/norm)


def estimate_robot_pose(config, translation, quaternion):
    """Reconstruct world-frame planar robot pose from camera-optical -> tag TF."""
    if len(translation) != 3 or not all(math.isfinite(float(v)) for v in translation):
        raise ValueError("Tag translation must contain three finite values")
    r_optical_tag = quaternion_matrix(quaternion)
    r_world_tag = _world_from_tag(config["tag_id"], config)
    r_world_optical = _matmul(r_world_tag, _transpose(r_optical_tag))
    r_world_base = _matmul(r_world_optical, _optical_from_base())
    yaw = math.atan2(r_world_base[1][0], r_world_base[0][0])
    tag = tag_pose(config["tag_id"], config)
    camera_offset_world = _matvec(r_world_optical, translation)
    camera_world = [tag["x"] - camera_offset_world[0],
                    tag["y"] - camera_offset_world[1],
                    tag["z"] - camera_offset_world[2]]
    base_offset_world = _matvec(r_world_base, CAMERA_OFFSET)
    return {
        "x": camera_world[0] - base_offset_world[0],
        "y": camera_world[1] - base_offset_world[1],
        "yaw": (math.degrees(yaw) + 180.0) % 360.0 - 180.0,
    }


def combine_robot_pose_estimates(
    estimates, weights=None, *, position_gate_m=0.35, heading_gate_deg=15.0
):
    """Robustly fuse pose candidates from every visible tag in one image.

    Candidate consensus is selected by inlier count, then summed detection
    quality. Candidates outside the position/heading gates do not pull the
    estimate away from the agreeing tags. The inlier estimates are combined
    with a quality-weighted position mean and circular heading mean.
    """
    poses = list(estimates)
    if not poses:
        raise ValueError("At least one robot-pose estimate is required")
    if (not math.isfinite(float(position_gate_m)) or position_gate_m <= 0
            or not math.isfinite(float(heading_gate_deg))
            or heading_gate_deg <= 0):
        raise ValueError("Fusion inlier gates must be finite and positive")

    values = []
    for pose in poses:
        x, y, yaw = (float(pose[key]) for key in ("x", "y", "yaw"))
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Robot-pose estimates must contain finite values")
        values.append((x, y, yaw))

    if weights is None:
        quality = [1.0] * len(values)
    else:
        quality = [float(value) for value in weights]
        if len(quality) != len(values):
            raise ValueError("Pose weights must match the number of estimates")
        if not all(math.isfinite(value) and value > 0 for value in quality):
            raise ValueError("Pose weights must be finite and positive")

    def yaw_error(a, b):
        return abs((a - b + 180.0) % 360.0 - 180.0)

    neighborhoods = []
    for index, reference in enumerate(values):
        inliers = []
        residual = 0.0
        for candidate_index, candidate in enumerate(values):
            position_error = math.hypot(
                candidate[0] - reference[0], candidate[1] - reference[1]
            )
            heading_error = yaw_error(candidate[2], reference[2])
            if (position_error <= float(position_gate_m)
                    and heading_error <= float(heading_gate_deg)):
                inliers.append(candidate_index)
                residual += (
                    position_error / float(position_gate_m)
                    + heading_error / float(heading_gate_deg)
                )
        neighborhoods.append((
            len(inliers),
            sum(quality[item] for item in inliers),
            -residual,
            inliers,
        ))

    # The medoid with the largest agreeing group wins. Detection quality breaks
    # ties, and normalized residual provides a deterministic final tie-break.
    selected = max(neighborhoods, key=lambda item: item[:3])[3]
    total_weight = sum(quality[index] for index in selected)
    mean_x = sum(values[i][0] * quality[i] for i in selected) / total_weight
    mean_y = sum(values[i][1] * quality[i] for i in selected) / total_weight
    sin_sum = sum(
        math.sin(math.radians(values[i][2])) * quality[i] for i in selected
    )
    cos_sum = sum(
        math.cos(math.radians(values[i][2])) * quality[i] for i in selected
    )
    if math.hypot(sin_sum, cos_sum) < 1e-12:
        raise ValueError("Robot-pose headings do not have a defined circular mean")
    mean_yaw = math.degrees(math.atan2(sin_sum, cos_sum))
    return {
        "x": mean_x,
        "y": mean_y,
        "yaw": (mean_yaw + 180.0) % 360.0 - 180.0,
    }


def recent_robot_pose_samples(samples, now, window_s=5.0):
    """Return pose samples whose monotonic timestamps lie in the last window."""
    current = float(now)
    window = float(window_s)
    if not math.isfinite(current) or not math.isfinite(window) or window <= 0:
        raise ValueError("Sample-window time and duration must be finite and positive")
    recent = []
    for sample in samples:
        try:
            observed = float(sample["_sample_monotonic"])
        except (KeyError, TypeError, ValueError):
            continue
        age = current - observed
        if math.isfinite(observed) and 0.0 <= age <= window:
            recent.append(sample)
    return recent


def expected_detection_pose(config):
    """Synthetic inverse of estimate_robot_pose, for transform unit tests."""
    yaw = math.radians(float(config["robot_yaw"]))
    r_world_base = _rotation_z(yaw)
    r_optical_base = _optical_from_base()
    r_world_optical = _matmul(r_world_base, _transpose(r_optical_base))
    r_world_tag = _world_from_tag(config["tag_id"], config)
    r_optical_tag = _matmul(_transpose(r_world_optical), r_world_tag)
    tag = tag_pose(config["tag_id"], config)
    base_offset_world = _matvec(r_world_base, CAMERA_OFFSET)
    camera_world = [config["robot_x"] + base_offset_world[0],
                    config["robot_y"] + base_offset_world[1],
                    base_offset_world[2]]
    delta = [tag["x"] - camera_world[0],
             tag["y"] - camera_world[1],
             tag["z"] - camera_world[2]]
    translation = _matvec(_transpose(r_world_optical), delta)
    return {"translation": tuple(translation),
            "quaternion": matrix_quaternion(r_optical_tag)}


def true_camera_tag_range(config, robot_pose):
    """True camera-to-tag range at a ground-truth robot pose."""
    pose_config = {
        **config,
        "robot_x": float(robot_pose["x"]),
        "robot_y": float(robot_pose["y"]),
        "robot_yaw": float(robot_pose["yaw"]),
    }
    translation = expected_translation(pose_config)
    return math.sqrt(sum(float(value) ** 2 for value in translation))


def robot_pose_error(estimate, truth):
    """Planar position and wrapped heading error between estimated and true pose."""
    dx = float(estimate["x"]) - float(truth["x"])
    dy = float(estimate["y"]) - float(truth["y"])
    yaw = (float(estimate["yaw"]) - float(truth["yaw"]) + 180.0) % 360.0 - 180.0
    return {
        "dx": dx, "dy": dy,
        "position_error_m": math.hypot(dx, dy),
        "heading_error_deg": yaw,
    }


def interpolate_robot_pose(events, target_time):
    """Interpolate the recorded ground-truth path at a monotonic wall timestamp."""
    if not events:
        return None
    ordered = sorted(events, key=lambda item: float(item["t"]))
    target = float(target_time)
    if target < float(ordered[0]["t"]):
        return None
    # Gazebo holds the last successfully applied pose until the next set_pose
    # command, so samples newer than the final event share the last pose.
    if target >= float(ordered[-1]["t"]):
        last = ordered[-1]
        return {"x": float(last["x"]), "y": float(last["y"]),
                "yaw": float(last["yaw"])}
    for left, right in zip(ordered, ordered[1:]):
        t0, t1 = float(left["t"]), float(right["t"])
        if t0 <= target <= t1:
            fraction = 0.0 if t1 <= t0 else (target - t0) / (t1 - t0)
            yaw0, yaw1 = float(left["yaw"]), float(right["yaw"])
            yaw_delta = (yaw1 - yaw0 + 180.0) % 360.0 - 180.0
            return {
                "x": float(left["x"]) + fraction * (float(right["x"]) - float(left["x"])),
                "y": float(left["y"]) + fraction * (float(right["y"]) - float(left["y"])),
                "yaw": (yaw0 + fraction * yaw_delta + 180.0) % 360.0 - 180.0,
            }
    last = ordered[-1]
    if abs(target - float(last["t"])) < 1e-9:
        return {"x": float(last["x"]), "y": float(last["y"]),
                "yaw": float(last["yaw"])}
    return None
