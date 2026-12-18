# Required pull-request gate and Actions hardening

## Stable required check

The required GitHub Actions job is **PR Required Gate** in the SCROBOT PR
Gate workflow at .github/workflows/pr_gate.yml.

It runs for every pull request targeting **main**, without a path filter, and
also runs on pushes to main and by manual dispatch. Its job validates:

- all Actions workflow definitions with actionlint (the downloaded release
  archive is checked against its published SHA-256);
- Python syntax across src/ and tools/;
- repository package-architecture and mission contracts;
- mission geometry and behavior tests;
- dry-run acceptance for both full-mission profiles; and
- the full-mission acceptance contract tests.

This is the one stable check intended to be marked required. The existing
path-filtered subsystem workflows remain valuable additional feedback, but
should not be individually required while their workflow-level path filters
can cause a workflow not to be created for an unrelated change. A skipped
workflow is not the same thing as a passing workflow and can leave a required
status pending.

## Configure protection for main

In GitHub, open **Settings → Branches** and add a branch protection rule for
main (or create an equivalent repository ruleset):

1. Require a pull request before merging.
2. Require the status check **PR Required Gate**.
3. Require the branch to be up to date before merging, if you prefer the
   stricter merge policy and are comfortable rerunning the gate after base
   branch updates.
4. Block force pushes and branch deletion.
5. Require conversation resolution.

Do not mark each path-filtered lab workflow as required. The required gate
always exists for PRs to main; subsystem checks should remain supplementary
until they are moved under a single orchestrator that can report a stable
aggregate result.

A one-approval rule is optional: enable it only when another collaborator is
available to review, otherwise it can prevent a solo maintainer from merging.

## Workflow security and maintenance

The existing workflows now follow one consistent policy:

- Top-level permissions are limited to contents: read.
- Checkout actions use immutable commit SHAs and set
  persist-credentials: false.
- Setup Python, ROS setup, and artifact upload actions use immutable commit
  SHAs; comments retain the human-readable release line.
- Concurrency groups cancel superseded pull-request runs but do not cancel
  in-progress push or manual runs.
- Dependabot checks GitHub Actions references weekly so pinned dependencies
  can be reviewed and updated deliberately.

The gate itself downloads the actionlint release archive and verifies its
SHA-256 before running it. It does not need a write-capable token.

## Repository settings still to enable

Also open **Settings → General → Pull Requests** and enable **Automatically
delete head branches**. This is separate from branch protection and reduces
stale feature-branch clutter after a PR is merged.
