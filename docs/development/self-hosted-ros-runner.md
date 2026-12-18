# Persistent local ROS 2 CI runner

This repository uses a persistent, self-hosted GitHub Actions runner for ROS 2 Jazzy and Gazebo Harmonic integration tests. Lightweight PR checks remain on GitHub-hosted runners.

## Security model

- Run the runner service under a dedicated, non-root Linux account with the required ROS/Gazebo access. The username is installation-specific; do not assume it is `github-runner` or change the service account during routine maintenance.
- Do not expose this runner to fork pull requests or workflows from untrusted branches.
- The ROS workflows in this setup run only for `main` pushes or manual dispatches on `main`. The PR Required Gate remains GitHub-hosted.
- Keep the runner machine powered on and connected when you expect queued jobs to run.
- Do not put personal credentials, SSH keys, or unrelated private files in the runner account.

## 1. Prepare the workstation

The machine must be Ubuntu 24.04 x86_64 with ROS 2 Jazzy and Gazebo Harmonic installed. Install the packages used by the CI jobs:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base \
  ros-jazzy-rosidl-typesupport-fastrtps-c \
  ros-jazzy-rosidl-typesupport-fastrtps-cpp \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-image \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-nav2-controller \
  ros-jazzy-nav2-velocity-smoother \
  libgz-plugin2-dev \
  libgz-sim8-dev \
  libgz-msgs10-dev \
  libgz-transport13-dev \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  build-essential \
  git \
  curl
```

If Gazebo Harmonic packages are not already available, configure the OSRF repository using the official instructions: https://gazebosim.org/docs/harmonic/install_ubuntu/

Initialize rosdep once for the runner account:

```bash
sudo rosdep init 2>/dev/null || true
rosdep update --rosdistro jazzy
```

From a clean SCROBOT checkout, resolve any dependencies once. The CI skips the upstream Gazebo library keys that are not mapped by the runner's Ubuntu Noble rosdep database, and verifies their native development packages with `dpkg-query` before building:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y \
  --rosdistro jazzy --skip-keys "ament_python gz-plugin2 gz-sim8 gz-msgs10 gz-transport13"
```

## 2. Reuse or register the GitHub Actions runner

The repository already has a persistent ROS/Gazebo runner. Reuse that registration and its systemd service; do not register a second runner on the same workstation. It must advertise `self-hosted`, `linux`, `x64`, `ros2-jazzy`, and `gazebo-harmonic`. The full-mission workflow additionally requires `yolo-shuttle-model` on the machine that has the trained model. Only follow the registration steps below if the existing runner has been intentionally retired or replaced.

In GitHub, open **hai-hachi/scrobot → Settings → Actions → Runners → New self-hosted runner**. Select Linux and x64, then follow GitHub's displayed download, checksum, and configuration commands on the workstation.

Use these exact custom labels during configuration:

```text
ros2-jazzy,gazebo-harmonic
```

The default labels `self-hosted`, `linux`, and `x64` are assigned automatically. If the runner is already configured, add the two custom labels from the runner settings UI or reconfigure it using GitHub's current instructions.

Install the runner as a service using GitHub's current instructions, under the same non-root account that owns the runner installation. For the existing installation, manage the systemd service rather than launching `./run.sh` in an interactive terminal. Check the repository's runner settings for its exact service name before changing it.

## 3. Verify the runner

The runner should appear as **Idle** in repository Settings → Actions → Runners, with all five labels:

- `self-hosted`
- `linux`
- `x64`
- `ros2-jazzy`
- `gazebo-harmonic`

The existing full-mission acceptance workflow also requires `yolo-shuttle-model`. Add that label only to the machine where the trained YOLO model and required GPU runtime are actually installed. Do not add it just to make the job schedulable.

## 4. Trigger and monitor CI

After the runner is online, use **Actions → SCROBOT ROS 2 Jazzy Build and Gazebo Acceptance → Run workflow** against `main` for a diagnostic build. Matching pushes to `main` also start this workflow automatically.

The first run builds the persistent colcon workspace under `$HOME/.cache/scrobot/colcon` on the runner account. This path is outside the checked-out repository, so checkout cleanup does not erase it. Later runs reuse the build/install/log directories and only rebuild packages whose inputs changed. The workflow checks dependencies with `rosdep check`; it does not run `apt install` or `rosdep update` on every build.

The combined ROS workflow performs:
1. Environment and dependency verification.
2. Full workspace colcon build.
3. Installed package and launch-entrypoint assertions.
4. Python architecture and mission regression tests.
5. Headless Gazebo live-topic smoke test.

The separate Gazebo smoke workflow is retained as a manual diagnostic rerun. Nav2 clock overlay and full-mission acceptance also use the persistent runner and share a concurrency group to prevent simultaneous writes to the workspace.

## 5. Local development remains available

You can still build interactively without waiting for GitHub Actions:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --parallel-workers 2
source install/setup.bash
```

The GitHub runner uses its own stable cache directory so its build artifacts do not conflict with an interactive build in the repository's default `build/` and `install/` directories.

## Troubleshooting

- **Job queued / waiting for a runner:** check the runner is online and has the exact labels above; confirm the workflow was dispatched from `main`.
- **`rosdep check` fails:** source ROS Jazzy, run `rosdep update --rosdistro jazzy`, install the missing system dependencies, and verify Gazebo development packages with `dpkg-query -W libgz-plugin2-dev libgz-sim8-dev libgz-msgs10-dev libgz-transport13-dev`, then retry.
- **Gazebo cannot start headless:** verify `gz sim --versions`, `ros2 pkg prefix ros_gz_sim`, and that no stale Gazebo process is using the same ports.
- **Build cache looks stale:** stop any active SCROBOT workflow first, then remove only `$HOME/.cache/scrobot/colcon`; the next build will be a clean build. The workflow's cache is under the runner account's home directory, not necessarily `$RUNNER_WORKSPACE`.
