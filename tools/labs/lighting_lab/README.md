# SCROBOT Lighting Lab

Optional Gazebo Harmonic lighting and materials calibration dashboard.

## Start

Run from the repository root in a sourced ROS 2 Jazzy workspace:

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10 python3-pil
python3 tools/labs/lighting_lab/server.py
```

Open `http://127.0.0.1:8765`. Use `--no-browser` to suppress automatic
browser launch. The lab uses a temporary derivative court and does not start
the autonomy mission.

## Documentation

The detailed calibration procedure, world behavior, parameter definitions,
performance interpretation, save/publish workflow, and WARP/VPN notes are
maintained in the canonical
[Lighting Lab calibration guide](../../../docs/real_comparison/lighting_lab.md).

## Configuration boundary

The lab's working settings are stored in
`tools/labs/configs/labs/lighting_lab.yaml`. Saving changes that lab-only
record. Only the explicit, confirmed publish operation transfers validated
saved values into `src/scrobot_simulation/worlds/badminton_court.sdf`.
Review the production SDF diff and run the relevant Gazebo/navigation
acceptance tests before merging a published calibration.

For shared rules see [lab configuration ownership](../docs/CONFIGURATION.md)
and the [tool index](../../README.md).
