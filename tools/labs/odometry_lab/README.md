# SCROBOT Odometry Lab — wheel, D435i, magnetometer and EKF

The Odometry Lab is a stand-alone browser laboratory in the same
`~/scrobot_ws/tools` workspace directory as Lighting Lab and Mobility Lab.

Its purpose is to distinguish:
1. **Transport / publication correctness**: actual message Hz, jitter,
   freshness, frame IDs, timestamps, dropouts.
2. **Sensor interpretation / fusion correctness**: wheel encoder integration;
   D435i gyro, acceleration, frame conversion; optional simulated magnetic
   field -> Madgwick attitude; wheel x/y plus IMU heading -> EKF.
3. **Localization accuracy**: wheel odometry, IMU heading, and EKF position/yaw
   compared to the *independent* Gazebo body ground-truth stream.

The experiment never launches Nav2, velocity smoother, SMC, AprilTags or the
mission manager, avoiding implicit global corrections and competing command
producers. It runs the real drivetrain differential-drive controller and the
floor-loaded Gazebo robot. A simple, isolated test generator writes directly to
`/diff_drive_controller/cmd_vel` at 100 Hz.

## Launch

Prerequisites: sourced ROS 2 Jazzy, Gazebo Harmonic, `robot_localization`,
`imu_filter_madgwick`, `imu_transformer`, `gz_ros2_control`, `ros_gz_bridge`,
and built SCROBOT packages.

```bash
cd ~/scrobot_ws/src
git switch main
git pull --ff-only origin main
cd ~/scrobot_ws
colcon build --symlink-install --packages-up-to scrobot_simulation scrobot_bringup
source /opt/ros/jazzy/setup.bash
source ~/scrobot_ws/install/setup.bash
python3 ~/scrobot_ws/tools/labs/odometry_lab/server.py
```

Open **http://127.0.0.1:8767**. Gazebo is started automatically.
The lab defaults to isolated `ROS_DOMAIN_ID=78` plus a unique
`GZ_PARTITION`, unlike Mobility Lab (77) or default hardware domain 0.
Do not launch normal production driving in the lab's ROS domain.

## 100 Hz sensor and fusion configuration

The physical STM32 PID is **100 Hz** and the ROS 2 controller manager is
**100 Hz**. The default lab/published-simulation configuration now targets:

| Component | Topic / source | Before | Sim/lab default |
|---|---|---:|---:|
| Controller manager | wheel joint state update | 100 Hz | 100 Hz, unchanged |
| Differential-drive odom | `/diff_drive_controller/odom` | 50 Hz | **100 Hz** |
| Simulated D435i IMU | `/camera/camera/imu` | 100 Hz | **100 Hz** |
| Transformed raw IMU | `/imu/data_raw` | input-driven | follows source IMU |
| Simulated 5883L magnetometer | `/imu/mag` | 50 Hz | **100 Hz** |
| Madgwick orientation | `/imu/data` | input-driven | follows arriving IMU/mag messages |
| EKF fused odometry | `/odometry/filtered` | 50 Hz | **100 Hz** |
| Gazebo independent truth | `/evaluation/ground_truth_odom` | 50 Hz | **100 Hz** |

Every managed batch restart keeps the ROS recorder alive while Gazebo is
restarted. A clock-epoch handshake distinguishes that expected /clock rewind
from an unexpected reset during an experiment. The batch will not start the
next configuration until the replacement simulation clock and fresh wheel,
ground-truth and EKF streams are ready.

The ROS driver does not publish velocity commands while waiting for the new
clock epoch or while `diff_drive_controller` is inactive. It polls
`/controller_manager/list_controllers` asynchronously and requires the
controller state to be `active` before declaring the wheel controller ready
or starting an experiment. If the controller becomes inactive mid-run, the
driver aborts rather than sending rejected Twist messages. TF buffers may log
a time-jump warning when Gazebo resets /clock; they clear and refill from the
new epoch, which is expected during a managed restart.

When Mobility's published motor model is `first_order`, the ODOMETRY command
path is `OdometryDriver -> /cmd_vel_motor_target -> sim_motor_response ->
/diff_drive_controller/cmd_vel`. The motor-response node is the actual
controller publisher in this mode, so ODOMETRY enables its
`gate_controller_active` parameter as well. It stays silent until the
controller manager reports the diff-drive controller active and clears its
filtered wheel state whenever that controller is inactive. The parameter
defaults to false elsewhere so other lab behavior is unchanged.

The GUI can set the wheel odometry publish rate **10–100 Hz**, while IMU,
magnetometer, EKF and Gazebo truth can be requested at **10–200 Hz**. A
controller output above its physical 100 Hz update cadence would duplicate
information rather than give independent measurements, so the lab deliberately
does not permit >100 Hz wheel odom or change the controller update rate.
At 200 Hz EKF, the filter predicts more often but does not create additional
sensor measurements. The GUI table reports the **measured** Hz and timestamp
jitter, which can be lower because of Gazebo scheduling, RTF, QoS or CPU load.

The lab changes only **simulation sensor acquisition frequencies** and
generates simulation-only controller/EKF overrides. Additionally, the shared
ROS controller YAML now requests **100 Hz wheel odometry publishing**, and
the shared EKF YAML now requests **100 Hz fused-odom output**, including on
the real robot. Those two changes do NOT increase the STM32's existing
100 Hz PID loop rate, nor do they increase a physical IMU's native sampling
rate. Actual delivered rate must be verified using topic-header timing.

The rate distribution is:
```text
src/scrobot_simulation/config/odometry_calibration.yaml
  -> normal simulation.launch.py
      -> generated simulator controller YAML (wheel odom rate, NOT PID Hz)
      -> Gazebo sensor Xacro (IMU / mag / ground-truth Hz)
  -> normal sim.launch.py
      -> generated simulator EKF YAML (output frequency)

Odometry Lab saved odometry_lab.yaml (legacy JSON fallback)
  -> isolated odometry_lab.launch.py, generated test-only controller/EKF YAML
```

## What is actually fused?

```text
left/right wheel encoder positions
  -> diff_drive_controller
  -> /diff_drive_controller/odom
        x and y pose, non-holonomic vy=0 constraint
            -> robot_localization EKF
D435i raw 6-axis IMU -> imu_transformer -> /imu/data_raw
      \                                  /
       \-> Madgwick orientation <--------- /imu/mag (optional)
                   -> /imu/data  (yaw and yaw rate)
                   -> EKF        (relative IMU yaw, angular velocity z)
                                    |
                                    v
                       /odometry/filtered (odom -> base_footprint)

independent Gazebo /evaluation/ground_truth_odom
             -> EVALUATION ONLY, never fused
```

Current `ekf.yaml` *intentionally does not fuse wheel yaw / angular
velocity*, despite those being available in wheel odom. Thus the lab compares
wheel-only odometry (the unfiltered controller output), the Madgwick IMU yaw,
and the EKF fused pose; it does not pretend that simply switching off the IMU
produces an equivalent, correctly tuned wheel-only EKF. Optional magnetometer
can be enabled/disabled at launch, but changing it requires restarting the lab.

The **magnetometer does not connect directly to the EKF**: it influences
Madgwick orientation first, and EKF uses this orientation. The physical robot
currently lacks an active restored 5883L ROS driver; magnetometer testing in
this milestone is **Gazebo-only**. Magnetic field strength in the GUI is raw
microtesla magnitude, not calibrated geographic heading.

## Shared wheel-speed and acceleration envelope

ODOMETRY uses the same drivetrain limiter as the NAV2 Tracking Lab. Its
limits are derived from the wheel radius and wheel separation in the robot
URDF, rather than being duplicated as chassis-specific constants:

| Physical quantity | Shared limit |
|---|---:|
| Wheel radius | 0.050 m |
| Wheel separation | 0.420 m |
| Wheel maximum | 100 RPM = 0.52360 m/s at the rim |
| Wheel acceleration | 400 RPM/s = 2.09440 m/s² |
| Chassis straight-line maximum | 0.52360 m/s |
| Chassis angular maximum (in place) | 2.49333 rad/s |
| Derived linear acceleration | 2.09440 m/s² |
| Derived angular acceleration | 9.97331 rad/s² |

The live command path uses the shared wheel limiter. It scales linear and
angular velocity together in wheel space to preserve requested curvature,
then ramps the left and right wheel speeds independently by at most the
shared wheel acceleration per simulated second. It runs at 100 simulated Hz,
including the ramp down after completion or cancellation.

The ideal reference is independent of that limiter. It is generated from
mathematical path geometry and a separate time parameterization. The limiter
can change the realized Gazebo path, but it can never reshape the reference.

The Experiment view exposes only a **motion-profile dropdown**. Nominal
targets are fixed at **0.40 m/s linear** and **2.00 rad/s angular**; these
are upper targets, not promises that every curve can sustain both values:
- **Straight / reverse:** 1.6 m of straight travel with an acceleration,
  cruise and deceleration schedule.
- **Spin:** 90°, 180° or 360° of in-place rotation with angular acceleration
  and deceleration.
- **Square:** four exact 0.5 m sides. The command schedule stops translation
  at each corner, spins in place through exactly 90°, stops rotation, then
  starts the next side. No rounded corner is added to the ideal path.
- **Figure-eight:** one closed Gerono lemniscate, starting at the crossing
  facing forward. The robot remains in forward motion through both lobes;
  angular velocity is derived from path curvature, and linear speed is
  reduced where curvature, angular rate, wheel speed or wheel acceleration
  require it. There are no in-place turns.
- **Stationary:** zero velocity for 30 s.

The ideal reference rows include time, pose and feedforward velocity. The
square is represented by four straight lines and four zero-translation
heading changes; the figure-eight is sampled directly from its analytic
curve. Legacy YAML/JSON motion fields are normalized to the fixed nominal
targets when loaded by the active backend.

### Why the Run button can appear greyed out

The profile itself is never blocked for exceeding a hand-entered speed.
Run is unavailable when the simulator is stopped, the wheel controller is
not publishing fresh states, an experiment/batch is already running, or no
saved estimator configurations are selected. Sensor-frequency changes still
require a Gazebo restart.

## Experiments

Select:
- Stationary 30 s: verify zero motion, IMU stability, gyro and magnetometer
  health, and yaw / EKF drift (longer holds can be added later).
- Straight / reverse 4 s: wheel linear scale, odometry consistency.
- Spin 90°, 180°, or 360°: yaw tracking and gyro/IMU fusion.
- Square (four 0.5 m legs): positional consistency and turn slip.
- Figure-eight: smooth forward arcs with curvature-dependent angular velocity and no in-place spin.

The open-loop test generator is intentionally *not* a precise path controller:
commanded distances and degrees are targets, while true realized motion is
determined from Gazebo body odometry. This prevents the robot from using its
own estimated pose to define the reference trajectory.

Each run uses a short stationary prefix then logs all available streams using
their **simulation header timestamps**. For every topic, the GUI reports actual
header-stamp rate, jitter, age since last received message and frame ID.
After completion it displays:

- wheel pose RMSE vs independent truth in the shared Gazebo initial-pose frame
- EKF pose RMSE vs independent truth in the same frame, including any incorrect initial x/y/yaw estimate
- wheel yaw, Madgwick IMU yaw, EKF yaw RMSE vs independent truth
- final position and yaw errors

Additional recorded estimates include wheel forward speed and yaw-rate RMSE,
transformed-IMU gyro-z angular-rate RMSE, mean gyro-z and standard deviation,
and the relative rotation of the magnetic field vector versus true heading.
The magnetic metric is **relative only** and must not be presented as an
absolute compass heading. IMU gyro mean is a bias estimate only in the
stationary test; during motion it includes genuine rotation.

The ODOMETRY launch spawns the robot at x=0, y=0, yaw=0 and writes
that same pose into robot_localization's 15-element initial_state. Ground
truth and filtered odometry are compared in the shared Gazebo start-pose frame;
the EKF is never independently re-zeroed, so a bad initial x/y/yaw remains
visible. If EKF publishes late, the comparison begins at the first common
timestamp, and the reference is cropped to that same time.
AprilTag corrections are disabled. Error plots and
metrics should be interpreted in the **local frame**, not as a guaranteed
absolute north/map heading estimate. Magnetometer heading requires field
convention, magnetic declination and hardware calibration.

## Save, restart, and Publish to Simulation

Click **Save Odometry Lab YAML** to persist the authoritative GUI values at:
`~/scrobot_ws/tools/labs/configs/labs/odometry_lab.yaml`.
The older `evaluation_results/odometry_lab/settings.json` remains
an internal working draft / migration fallback, never the production
publication source.

Click **Restart Gazebo with rates** to regenerate isolated test controller/EKF
configs, respawn sensors, and apply requested IMU/mag/truth rates. Running
test profiles does not edit source ROS configuration.

Click **Publish to Simulation** after reviewing actual rate and error plots.
This action reads the *saved Odometry Lab YAML* only, not an unsaved
slider setting or the working JSON.
This explicitly updates only:

```text
~/scrobot_ws/src/src/scrobot_simulation/config/odometry_calibration.yaml
```

(the repository lives in `~/scrobot_ws/src`; the `scrobot_simulation` ROS
package is in that repository's nested `src` directory). A byte-exact
timestamped backup is saved to:
`~/scrobot_ws/evaluation_results/odometry_lab/published_backups/`.

After publishing, rebuild if needed and restart normal Gazebo:
```bash
cd ~/scrobot_ws
colcon build --symlink-install --packages-up-to scrobot_bringup
source install/setup.bash
ros2 launch scrobot_bringup sim.launch.py
```

The physical `robot.launch.py` is not modified. It still uses its native
hardware controller and sensor drivers, although the shared
`controllers.yaml` wheel-odometry publish rate and `ekf.yaml` output rate
have both been raised to 100 Hz. No real motor PID, STM32 transport, or
physical IMU acquisition rate is changed by this lab.

## Estimator pipeline configuration and batches

The saved Odometry Lab YAML at
`tools/labs/configs/labs/odometry_lab.yaml` contains three top-level
sections: the motion/rate settings, the current `pipeline`, and the
`pipeline_batch`. The **Save Odometry Lab YAML** button writes all
three sections. **Load YAML Lab Config** reloads them into the controls,
pipeline editor, and simulation batch manager.

The normal **Start Simulation** and **Restart Simulation** actions generate an
isolated controller and EKF parameter file from the current pipeline. The
configuration covers the wheel-odometry enable state, wheel feedback source,
selected 15-state EKF fields, Madgwick enable/bypass, optional magnetometer
input, and the grouped IMU feedthrough (yaw rate plus planar acceleration).
Choose **Encoder ticks** to use joint position feedback
(position_feedback: true), or **RPM** to use joint angular-velocity
feedback (position_feedback: false). Existing YAML snapshots that do not
contain wheel_source default to Encoder ticks. The Madgwick output or raw
IMU bypass is routed to the EKF as selected. A pipeline change after
simulation startup requires a restart before a normal test can run.

The **Simulation batch manager** stores named pipeline snapshots inside
`pipeline_batch.configs`. Saving or changing a configuration's
**Simulate** checkbox writes the batch to the YAML; it is not kept only in
browser storage. Use **Save current configuration** to snapshot the currently
selected nodes and EKF fields. Mark the configurations to test with
**Simulate**, then choose **Run selected configurations**. The batch runner
uses the same motion profile, sensor rates, and independent ground-truth
reference for every selected pipeline, restarting the isolated simulation
between configurations. Each completed recording and its metrics are saved,
and the summary rows are persisted in `pipeline_batch.results`.

The **Results** area is part of the **Experiment** workspace and keeps three
independent trajectories:

1. **Ideal reference:** the exact square or analytic figure-eight, with its
   own time-parameterized kinematic schedule. It is not derived from Gazebo
   ground truth, wheel commands after limiting, or estimator output.
2. **Gazebo ground truth:** the realized simulated pose, including actuator
   response, contact, friction and slip.
3. **Estimator:** the final filtered odometry from /odometry/filtered for
   each saved sensor-fusion configuration.

Two different errors are reported:

- **Physical tracking deviation:** Gazebo ground truth versus ideal
  reference. This shows how the simulated robot deviates from the intended
  motion because of the combined physical and actuation effects. It is not
  a pure tire-slip measurement by itself.
- **Estimation error:** each configuration's filtered odometry versus
  Gazebo ground truth. This measures how accurately that configuration
  reconstructs the motion the simulated robot actually performed.

Four metric plots show both groups. Each configuration run contributes its
own amber dashed **Gazebo vs ideal** trace for physical tracking deviation;
the named solid configuration traces show estimation error against that same
run's Gazebo ground truth. This keeps physical variation between sequential
Gazebo restarts visible instead of reusing one run's ground truth for every
estimator. The plots cover:

- **Position:** XY displacement error in metres; ISE is in m²·s.
- **Yaw:** wrapped heading-change error in degrees; ISE is in degree²·s.
- **Linear velocity:** forward-velocity error in m/s; ISE is in m²/s.
- **Angular velocity:** yaw-rate error in rad/s; ISE is in rad²/s.

Ground truth and estimator paths use the same interpolated Gazebo
initial-pose frame at the first shared timestamp at or after t=0. The estimator
is not independently re-zeroed, preserving any startup x/y/yaw error. The ideal
reference is cropped to the same comparison start, but its geometry remains
independent and exact.

The batch table ranks configurations by **estimator position RMSE versus
Gazebo**. Separate Gazebo-versus-ideal position and yaw RMSE columns expose
physical tracking deviation and are not included in that estimator ranking.
Each new batch result saves the `ideal-reference-v1` comparison-model
marker, compact ideal reference, ground-truth path, filtered path, estimator
error series and physical error series. Historical results created with the
old limiter-shaped reference remain in YAML but are hidden from the new plots
and ranking; rerun those configurations to compare them against the independent
ideal reference. The Results
workspace places the square trajectory at half width and stacks the four
metric plots in the other half; all four metric cards share the trajectory
card's total height. Configuration comparison occupies its own full-width
row below the plots. Results with missing estimator metrics are omitted from
the position-RMSE ranking.

Each saved row also has a **Publish** action. It copies that configuration's
supported pipeline and the saved lab rates into the simulation-only
`src/scrobot_simulation/config/odometry_calibration.yaml`, creating a
timestamped backup first. The normal simulation launch reads this published
pipeline and generates the EKF parameter file from it. Rebuild and restart
the normal simulation to load the published configuration. This does not
change the physical robot launch or hardware controller/PID settings.

**Direct Magnetic Heading** remains preview-only: the main simulation does
not currently provide its `PoseWithCovarianceStamped` publisher.
Such a configuration can be saved in the lab YAML, but the current backend
rejects it for batch execution or publication rather than silently ignoring
the selected node. The wheel measurement checkboxes, Madgwick bypass,
magnetometer source, and grouped IMU feedthrough are connected to the ROS
configuration path.

## Limitations / future real-world comparison

Gazebo's current D435i and simulated magnetometer have no explicit
noise/bias profiles in the authored sensor Xacro. Very low simulator error
**does not establish real-world sensor accuracy**. The simulator ground-truth
topic is a separate physics-based 2D pose publisher with zero configured
Gaussian measurement noise, and represents a reference **inside Gazebo only**.

To validate actual wheel encoder, IMU and magnetometer accuracy, collect
synchronized raw real-sensor logs *plus independent motion ground truth*
(e.g. surveyed displacement or visual tracking). Compare at matched sampling
rates and frame conventions. Real gyro bias, magnetic interference, slip,
extrinsic misalignment and timestamp transport cannot be calibrated from a
perfectly simulated sensor alone.

The current lab does not overwrite the production wheel geometry, EKF sensor
selection, Madgwick gain, magnetic declination, or robot reference frames.
These are subsequent calibration stages after a trusted baseline.

## Offline tests

```bash
python3 -m unittest discover -s ~/scrobot_ws/tools/labs/odometry_lab/tests -p 'test_*.py' -v
```

CI checks Python syntax, simulated sensor XML, web JavaScript, rate-profile
generation and odometry error calculations. Real Gazebo rendering/TF
conformance must still be checked on your workstation.
