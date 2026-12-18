# Required pull-request gate and Actions hardening

## Stable PR check

The stable GitHub Actions job is **PR Required Gate** in
`.github/workflows/pr_gate.yml`. It runs for every pull request targeting
`main`, without a path filter, and also runs on pushes to `main` and by
manual dispatch.

It validates:

- GitHub Actions workflow definitions with actionlint (the downloaded release
  archive is checked against its published SHA-256);
- Python syntax across `src/` and `tools/`;
- repository package-architecture and mission contracts;
- mission geometry and behavior tests;
- dry-run acceptance for both full-mission profiles; and
- full-mission acceptance contract tests.

This is the one stable check suitable for a required merge status. Path-filtered
subsystem workflows are useful supplemental feedback, but should not
individually be required: an unrelated PR may not create those checks at all.

## Recommended protection for `main`

Use GitHub **Settings → Branches** (or an equivalent ruleset) and verify that
the `main` rule:

1. Requires a pull request before merging.
2. Requires the exact status check **PR Required Gate**.
3. Blocks force pushes and branch deletion.
4. Requires conversation resolution.
5. Optionally requires the branch to be up to date before merging. This is
   stricter, but causes the required gate to rerun after base-branch updates.

Do not require the path-filtered lab workflows individually. A one-approval
rule is optional; enable it only when another collaborator is available to
review, otherwise it can prevent a solo maintainer from merging.

**Settings verification note (18 December 2026):** GitHub branch metadata
reports `main` as protected. The available integration did not expose the
complete protection configuration or confirm that `PR Required Gate` is
listed as a required status check. Verify the required-check list directly
in repository Settings before treating this policy as enforced.

## Workflow security and maintenance

The workflow definitions follow these conventions:

- Top-level permissions are limited to `contents: read`.
- Checkout actions use immutable commit SHAs and set
  `persist-credentials: false`.
- Setup and artifact actions are pinned to immutable commit SHAs.
- The persistent ROS runner is restricted to trusted `main` pushes and
  manual dispatch; do not expose it to fork pull requests or untrusted code.
- ROS/Gazebo jobs share one concurrency group so they cannot modify the
  persistent colcon workspace simultaneously.
- Dependabot checks GitHub Actions references weekly so pinned dependencies
  can be reviewed and updated deliberately.

The PR gate downloads the actionlint release archive and verifies its
SHA-256. It does not need a write-capable token.

## Repository settings housekeeping

Automatically deleting merged head branches is a separate setting under
**Settings → General → Pull Requests**. Enable it if you want GitHub to remove
merged feature branches automatically; this setting is not implied by branch
protection.
