# Shared lab infrastructure

- `lab_configs.py` — canonical lab YAML registry, validation-aware
  atomic read/save and fallback for old saved paths. YAMLs are under
  `tools/labs/configs/labs/`.
- `log_text.py` — normalize CR progress output and strip terminal control bytes from browser log tails,
  leaving original log files unchanged.

These modules are imported by individual labs. Compatibility import files
`tools/lab_configs.py` and `tools/log_text.py` remain so older scripts
do not need an immediate rewrite.

- `sim_speed.py` — shared RTF caps; the Planner, Tracker and Integration aliases use one Nav2 setting.
- `lab_ui.py` — optional Gazebo GUI lifecycle and bounded, cleaned log tails.
- `lab_configs.py` now also registers `nav2_integration` for an atomic, validated saved YAML.
