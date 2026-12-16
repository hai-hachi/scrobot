# SCROBOT — Agent instructions

Apply throughout the repository unless a more specific AGENTS.md applies. Follow the user's current request over workflow defaults. Keep changes focused, reproducible and economical.

## Start here

- ROS 2 Jazzy, Gazebo Harmonic, Nav2, differential-drive badminton shuttle collection robot. Simulation development: Ubuntu 24.04. Physical Orin runs Jazzy in a container; STM32 controls hardware.
- Read only the relevant sections of README.md, tools/README.md, docs/package_architecture.md and docs/interface_specification.md. For lab configuration use tools/LAB_CONFIGS.md; for UI use tools/shared/LAB_VISUAL_STYLE.md.
- Production ROS packages live in src/scrobot_*/; development dashboards live in tools/<lab>/; shared lab code lives in tools/shared/. Nav2 Planner, Tracker and Integration share tools/nav2_lab/.
- Check the current branch and working tree before editing. Respect existing user changes and tuning. Do not switch branches, reset, or overwrite unrelated work without instruction.

## Efficient workflow

- Discussion, explanation and planning requests are not authorization to implement. When asked to implement, proceed without unnecessary confirmation for routine changes.
- Start with the owning module and targeted symbol/path searches. Expand scope only for actual dependencies or explicit cross-repository work. Do not repeatedly scan the entire repository.
- Avoid reading generated assets, build/install/log trees, datasets, weights and historical results unless directly relevant. Read bounded log tails and relevant errors.
- Reuse existing components and helpers; avoid speculative refactors, duplicated implementations and unrelated formatting.
- For small UI or YAML changes, use targeted edits and lightweight checks. Reserve full builds, simulation and broad reviews for changes that warrant them.
- Investigate a failure before retrying. If repeated attempts expose the same blocker, report evidence and the next useful action rather than looping blindly.
- Keep summaries concise: changed files, behavior, validation, blockers and any assumptions. For a requested manual fix, give exact file, symbol or line and replacement.

## Lab UI conventions

- Use existing Nav2 lab design as the reference, not a new visual design. Canonical assets: tools/shared/lab_theme.css, lab_layout.js, lab_components.js and lab_components.css.
- Compact dark navy/blue-grey engineering dashboard; thin borders, restrained headings, readable dense labels, cyan primary actions, green success/action buttons with white text, amber warnings, red failures.
- SCROBOT / ROBOTICS LABORATORY masthead aligned left; consistent tabs, cards and full-width action bar. Avoid duplicate controls, decorative elements and unnecessary nesting.
- Place shared Gazebo RTF cap near the top. Keep diagnostic/log inspection and runtime logs consistent with existing components.
- Use Plotly for new Nav2 analysis plots and follow existing signal colors, legends and labels. Keep trajectory grids geometrically meaningful; allow independent-axis zoom where requested. Do not silently change plot metrics.
- Use concise names and consistent experiment identifiers (controller, path, initial pose where applicable). Reuse pose presets and batch-selection controls.
- Display tunable controller equations with LaTeX/MathML where useful. Configuration previews must reflect actual selected values.
- Edit canonical shared assets, not generated copies. When shared assets change, run python3 tools/shared/sync_lab_theme.py --write and --check. Use the existing browser layout check when relevant.

## Lab lifecycle and configuration

- Prefer python3 tools/<lab>/server.py from repository root; open a browser tab by default and support --no-browser. Gazebo/RViz viewers are optional controls, not launched automatically by labs.
- Lab YAML state belongs in tools/configs/labs/. Production configuration belongs in src/*/config/ and relevant production SDF files. Use tools/shared/lab_configs.py and the documented ownership rules.
- Save Lab YAML and Publish to Simulation are separate operations. Never silently publish experimental values or overwrite another lab's settings. Respect documented ownership exceptions.
- Consumers read validated saved source YAMLs and freeze inputs for reproducible runs. Keep run snapshots, provenance and preset persistence. Production publication must be explicit.
- Preserve tracked tuning and pose presets unless the user requests changes. Do not commit generated logs, caches, datasets, weights or machine-local paths.

## Robotics and experiment correctness

- Preserve TF conventions, units, simulated time and physical constraints. Check robot geometry and motor limits from authoritative current configuration rather than guessing.
- Distinguish simulation-Hz from wall-Hz; use simulation time for controller timing and experiment metrics. RTF caps must not change simulated sensor targets.
- Keep controller mathematics consistent with the relevant implementation and derivation. Verify signs, frames, reference/carrot selection, saturation, singularity guards and heading handoffs when modifying control laws.
- Do not silently change reverse-motion policy, safety limits, collision handling, controller tuning or experiment success criteria. Collision-disabled experiments must be explicit and still report collisions when measurable.
- Compare controllers under identical path, pose, configuration and metric definitions. Distinguish commanded and actual velocities, cross-track and body-frame errors, initial/terminal heading phases, failures and incomplete runs.
- Physical bringup must remain non-moving by default. Never weaken production safety to make a lab test pass.

## Validation and Git

- Source ROS Jazzy and the built workspace for ROS-dependent commands (e.g. source /opt/ros/jazzy/setup.bash; source install/setup.bash). Check environment before diagnosing missing ROS packages.
- Use the owning module's documented tests first; prefer headless unit tests, syntax checks and targeted browser checks. Use colcon build --symlink-install with relevant package selection when needed.
- Run broader integration or full mission regression when behavior warrants it. Actual Gazebo/ROS/model-dependent acceptance requires the appropriate workstation; do not claim it passed if unavailable.
- Inspect the final diff for scope, accidental artifacts and config changes. Never disable checks to obtain a green result.
- Follow the user's requested branch/commit/PR workflow. Keep commits focused; do not merge or force-push without authorization. Check CI status when relevant; inspect only failed jobs and relevant log excerpts before deciding whether to retry.
- For documentation-only changes, do not launch simulation or run unrelated builds.

## Communication

- Discuss engineering in English by default; use Vietnamese when requested for report text. Keep requested paraphrases concise and preserve their original structure.
- State uncertainty and distinguish measured results from hypotheses. Report what was actually tested and what still needs workstation validation.
