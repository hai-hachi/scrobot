# Shared lab infrastructure

- `lab_configs.py` — canonical lab YAML registry, validation-aware
  atomic read/save and fallback for old saved paths. YAMLs are under
  `tools/labs/configs/labs/`.
- `log_text.py` — normalize CR progress output and strip terminal control bytes from browser log tails,
  leaving original log files unchanged.

Individual labs import these shared modules directly.

- `sim_speed.py` — shared RTF caps; the Planner, Tracker and Integration aliases use one Nav2 setting.
- `lab_ui.py` — optional Gazebo GUI lifecycle and bounded, cleaned log tails.
- `lab_configs.py` now also registers `nav2_integration` for an atomic, validated saved YAML.
