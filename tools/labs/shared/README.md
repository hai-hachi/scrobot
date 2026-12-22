# Shared lab infrastructure

- `lab_configs.py` — canonical lab YAML registry, validation-aware
  atomic read/save and fallback for old saved paths. YAMLs are under
  `tools/labs/configs/labs/`.
- `log_text.py` — normalize CR progress output and strip terminal control bytes from browser log tails,
  leaving original log files unchanged.
- `processes.py` — owned process-group status, interrupt and SIGINT/TERM/KILL shutdown escalation. Callers must launch owned groups with `start_new_session=True`; attached processes must never be passed to the stop helper.
- `process_metrics.py` and `gpu_metrics.py` — reusable scoped CPU/RAM and GPU samplers. Their reported scope and missing-data semantics must remain explicit.
- `experiment_results.py` — additive common run metadata and atomic JSON result writes; domain-specific metrics and result layouts remain owned by each lab.

Individual labs import these shared modules directly.

- `sim_speed.py` — shared RTF caps; the Planner, Tracker and Integration aliases use one Nav2 setting.
- `lab_ui.py` — optional Gazebo GUI lifecycle and bounded, cleaned log tails.
- `lab_configs.py` now also registers `nav2_integration` for an atomic, validated saved YAML.


## Frontend source of truth

The shared lab frontend is defined in
[`../docs/FRONTEND.md`](../docs/FRONTEND.md). Its canonical shell is one
`.sc-shell` containing an optional sidebar and exactly one
`main.sc-content`. Shared theme tokens live in `lab_theme.css`;
cross-lab component styling lives in `lab_components.css`; shared browser
behavior lives in `lab_components.js`; `lab_layout.js` is only a legacy
markup adapter pending full shell normalization.

Do not introduce a new generic `.content` or `.shell` wrapper, duplicate
shared component CSS in a lab stylesheet, or make the Hub an exception to the
single-main contract. Lab-owned CSS should describe domain-specific layout
and visualization geometry only.
