# SCROBOT documentation standards

Status: Current
Owner: Repository maintainers
Reviewed against: `main` at `13adc40cfe61c2fa6cecdf95c4fee74591cc5e72`
Review date: 2026-12-18

## Purpose

Keep documentation discoverable, accurate, and attached to the code or
workflow it explains. Prefer a small number of authoritative sources over
copying the same instructions into multiple READMEs.

## Documentation ownership

| Subject | Canonical location |
|---|---|
| Project overview and first steps | Root `README.md` |
| Cross-package architecture and ROS contracts | `docs/` |
| GitHub Actions behavior and merge policy | `docs/ci/` |
| Workstation setup, runner, deployment and operations | `docs/development/` and `docker/` |
| System validation procedures and evidence | `docs/real_comparison/`, `docs/full_mission_validation.md`, and `src/scrobot_debug/debug_md/` |
| ROS package ownership, launch behavior and public interfaces | `src/<package>/README.md` |
| Regression commands grouped by package | `src/scrobot_debug/debug_md/<package>/README.md` |
| Developer tool catalog | `tools/README.md` |
| Individual developer lab procedures | `tools/labs/<lab>/README.md` |
| Shared lab architecture, configuration and frontend standards | `tools/labs/docs/` |
| Lab-only saved configurations | `tools/labs/configs/` |
| Historical decisions and migrations | Dated records linked from `docs/README.md` |

A package or lab README owns the details closest to its implementation.
Cross-cutting documents should explain the relationship and link to the
owning README, not duplicate its complete procedure.

## Document status and evidence

For documents that describe operational behavior or validated results, put
a short status header near the top:

```text
Status: Current | Historical | Draft
Owner: <package, workflow, or team>
Verified against: <branch and commit>
Last reviewed: YYYY-MM-DD
```

Use only fields that can be verified. Do not add a review date just because
a document was edited; the reviewer must actually check the procedure or
behavior it describes.

Label validation claims precisely:

- **Static contract:** source, launch, XML, YAML or interface assertions.
- **Offline test:** tests that run without a live ROS/Gazebo graph.
- **ROS build:** dependency resolution, colcon compilation and install checks.
- **Live Gazebo smoke:** a world starts and specified runtime messages arrive.
- **Full mission:** the real mission runner completes and its manifest/evaluator
  outputs meet the stated criteria.
- **Physical hardware:** measurements or procedures executed on the actual
  Orin, STM32, D435i or court hardware.
- **Historical benchmark:** a dated result from a specific commit, profile,
  model and machine; not a claim that the current tree has just repeated it.

A green static test or ROS build must not be described as physical validation.
A live-topic smoke is not a full mission. Cite run IDs, commit SHAs, profiles,
and artifact locations when evidence is available.

## Current instructions versus history

- Current setup commands must use the canonical `main` branch.
- Do not tell users to switch to retired integration or experiment branches.
- Mark historical test plans, benchmark snapshots and migration notes as
  **Historical**, with their original date and context retained.
- Preserve useful historical results; do not silently rewrite a historical
  measurement as a current one.
- Keep current acceptance thresholds in sync with the actual runner or test
  implementation. State ideal targets separately from hard pass/fail limits.

## Commands, paths and configuration

- Give commands from a stated working directory and include required
  environment sourcing where relevant.
- Prefer portable placeholders or documented environment variables over
  machine-specific absolute paths. If a path is inherently workstation-local,
  label it as such and show how to override it.
- Distinguish lab working state in `tools/labs/configs/labs/` from production
  configuration under `src/*/config/` and production world files.
- Explain whether an operation saves a lab value, publishes a validated value
  to production, requires a rebuild, or requires a restart.
- Never put credentials, tokens, private keys or personal secrets in docs.

## Links and canonical sources

- Use relative, case-sensitive links for files within the repository.
- Link to the canonical source instead of copying long instructions.
- Preserve existing symlinks used as compatibility aliases until all callers
  and links have been audited. Do not edit a symlink as though it were a
  regular Markdown document; edit its target.
- Avoid links to transient branch names or undocumented local files.
- When moving or renaming a document, update inbound links and retain a
  compatibility link when existing paths are referenced externally.

## Keeping docs synchronized

Update documentation in the same pull request when changing:

- package ownership, public ROS topics/actions/frames, launch arguments or
  production-versus-debug boundaries;
- workflow triggers, job/check names, runner labels, dependencies or
  validation responsibilities;
- calibration ownership, defaults, publish behavior or hardware assumptions;
- test acceptance thresholds or evidence retention behavior;
- user-facing lab entrypoints, dashboard ports or setup requirements.

Before opening a documentation PR:

1. Check the owning source, launch file, workflow or test implementation.
2. Search for conflicting names, old branch instructions and duplicated
   thresholds.
3. Check every changed relative link and preserve symlink targets.
4. Confirm that code and configuration files are unchanged for a
   documentation-only change.
5. Run the repository's required PR Gate; run a rendered Markdown/link check
   when one is available.

Use concise procedures with prerequisites, steps, expected result,
troubleshooting, limitations and related links. Do not turn a short package
README into a copy of the entire architecture manual.
