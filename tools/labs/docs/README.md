# Lab documentation

- [FRONTEND.md](FRONTEND.md): the single authoritative frontend standard, including the Level A component contract, canonical HTML shell, spacing, typography, FHD/QHD behavior and migration rules.
- [HTML_STRUCTURE_AUDIT.md](HTML_STRUCTURE_AUDIT.md): repository-wide HTML structure findings, recurring component contracts, safe cleanup rules and migration record.
- [ACTION_BAR.md](ACTION_BAR.md): the current action-bar control inventory, five-group taxonomy, compact labels and status-slot behavior.
- [MESSAGE_SYSTEM.md](MESSAGE_SYSTEM.md): the five-category messaging contract (Infrastructure, Experiment, Notification, Contextual and Diagnostics), canonical HTML/CSS hierarchy, ownership and routing rules, per-lab matrix, frozen PR #41 Lighting reference and migration checklist.
- [ARCHITECTURE.md](ARCHITECTURE.md): backend ownership, directory compatibility and the R8 single-shell frontend migration.
- [LAB_ARCHITECTURE_AUDIT.md](LAB_ARCHITECTURE_AUDIT.md): current branch inventory, ownership/dependency map, API/lifecycle gaps, validation levels and prioritized implementation backlog.
- [../shared/LAB_VISUAL_STYLE.md](../shared/LAB_VISUAL_STYLE.md): compatibility pointer to FRONTEND.md; do not maintain a separate visual specification.
- [CONTRACT_STATUS.md](CONTRACT_STATUS.md): reviewed per-page adoption, intentional exceptions, contract enforcement and frontend-only S6 backlog.
- [CONFIGURATION.md](CONFIGURATION.md): saved YAML and production publication boundaries.
- [CI workflow guide](../../../docs/ci/README.md): workflow responsibilities, path triggers, validation levels and what a green check does (and does not) prove.
- [smc_math.pdf](smc_math.pdf): controller mathematics.

To open every standalone lab dashboard in separate browser tabs, run `python3 tools/labs/open_all_standalone.py` from the workspace root after sourcing ROS 2 Jazzy and the workspace. It starts the dashboards in UI-review mode; labs that normally launch Gazebo at server startup use attach mode, so this does not start multiple simulations. Use `--dry-run` to preview the commands or `--no-browser` to print the local URLs.

During relocation, commands still use existing tools paths until the corresponding migration step is complete.
