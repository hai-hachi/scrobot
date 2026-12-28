"""Offline Odometry Lab mathematics and simulation rate wiring regressions."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

LAB=Path(__file__).resolve().parents[1]
REPO=LAB.parents[2]
sys.path.insert(0,str(LAB))
sys.path.insert(0,str(REPO/"src/scrobot_simulation/launch"))

from core import (
    DEFAULTS, StreamMeter, StreamTiming, analyse, duration, interpolate_pose,
    SimulationClockGuard, pose_alignment, reference_path, reference_trajectory,
    command_schedule, pose_metrics, quaternion_yaw, relative, segments,
    sequence_command,
    validate, wrap, profile_wheel_limit, velocity_error_metrics, magnetic_relative_heading_metrics,
    stationary_gyro_stats, pose_error_series, relative_xy_path, scalar_error_series,
)
from shared.drive_limits import (
    WHEEL_RADIUS_M,WHEEL_SEPARATION,MAX_WHEEL_MPS,MAX_WHEEL_ACCEL_MPS2,
    MAX_LINEAR_MPS,MAX_ANGULAR_RADPS,MAX_LINEAR_ACCEL_MPS2,
    MAX_ANGULAR_ACCEL_RADPS2,speed_envelope,wheel_speeds,WheelCommandLimiter,
)
from odometry_rate_config import (
    DEFAULT_PIPELINE, DEFAULT_RATES, load_pipeline, load_rates,
    ODOMETRY_INITIAL_POSE, ekf_initial_state, validate_initial_pose,
    prepare_configurations, validated_rates, validate_pipeline,
)


class CoreTests(unittest.TestCase):
    def test_valid_defaults_fixed_motion_and_rate_safety(self):
        s=validate(DEFAULTS)
        self.assertTrue(all(s[k]==100 for k in DEFAULT_RATES))
        self.assertEqual(s["linear_m_s"],0.40)
        self.assertEqual(s["angular_rad_s"],2.00)
        self.assertEqual(s["pre_s"],0.6)
        legacy=validate({
            "profile":"square","linear_m_s":0.5,"angular_rad_s":0.8,"pre_s":1.5,
        })
        self.assertEqual(
            (legacy["linear_m_s"],legacy["angular_rad_s"],legacy["pre_s"]),
            (0.40,2.00,0.6),
        )
        for pair in (
            {"wheel_odom_hz":200},
            {"imu_hz":0},
            {"ekf_hz":float("nan")},
            {"profile":"sideways"},
        ):
            with self.assertRaises(ValueError):
                validate(pair)
        self.assertEqual(duration({**DEFAULTS,"profile":"stationary"}),30.0)
        self.assertEqual(sequence_command(DEFAULTS,-1.0),(0.0,0.0,False))
        self.assertAlmostEqual(MAX_LINEAR_MPS,0.5235987756,places=8)
        self.assertAlmostEqual(MAX_ANGULAR_RADPS,2.4933275,places=6)
        self.assertAlmostEqual(MAX_LINEAR_ACCEL_MPS2,2.0943951,places=6)
        self.assertAlmostEqual(MAX_ANGULAR_ACCEL_RADPS2,9.97331,places=5)

    def test_all_profiles_use_the_same_fixed_nominal_requests(self):
        for name in ("stationary","straight","reverse","spin90","spin180",
                     "spin360","square","figure8"):
            cfg=validate({**DEFAULTS,"profile":name,"linear_m_s":0.9,
                          "angular_rad_s":0.1})
            self.assertEqual(cfg["linear_m_s"],0.40)
            self.assertEqual(cfg["angular_rad_s"],2.00)
            self.assertGreater(len(segments(cfg)),0)
            self.assertTrue(sequence_command(cfg,duration(cfg)+0.01)[2])
        self.assertAlmostEqual(profile_wheel_limit(validate(DEFAULTS)),0.40)
        self.assertLessEqual(
            profile_wheel_limit(validate({"profile":"figure8"})),
            MAX_WHEEL_MPS+1e-9,
        )

    def test_managed_gazebo_clock_rewind_is_not_treated_as_a_fault(self):
        guard=SimulationClockGuard()
        guard.expect_restart(12.5)
        self.assertFalse(guard.ready)
        # The old Gazebo clock may continue to be visible until its process
        # exits. It must not be treated as the replacement clock.
        self.assertEqual(guard.observe(12.6),"waiting")
        guard.mark_process_started()
        self.assertEqual(guard.observe(12.6),"waiting")
        self.assertEqual(guard.observe(0.01),"expected_reset")
        self.assertTrue(guard.ready)
        self.assertEqual(guard.observe(0.10),"normal")
        self.assertEqual(guard.observe(0.0),"unexpected_reset")

        # First launch has no prior non-zero /clock epoch. It becomes ready
        # only after the new simulator clock starts advancing from zero.
        first=SimulationClockGuard()
        first.expect_restart(0.0)
        first.mark_process_started()
        self.assertEqual(first.observe(0.01),"waiting")
        self.assertEqual(first.observe(0.03),"expected_reset")
        self.assertTrue(first.ready)

    def test_ekf_initial_state_matches_the_odometry_spawn_pose(self):
        pose=validate_initial_pose(ODOMETRY_INITIAL_POSE)
        self.assertEqual(pose,{"x":0.0,"y":0.0,"yaw":0.0})
        self.assertEqual(
            ekf_initial_state(pose),
            [0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0],
        )
        launch=(REPO/"src/scrobot_simulation/launch/odometry_lab.launch.py").read_text()
        self.assertIn("ODOMETRY_INITIAL_POSE",launch)
        self.assertIn('initial_pose=ODOMETRY_INITIAL_POSE',launch)

        controllers=REPO/"src/scrobot_control/config/controllers.yaml"
        ekf=REPO/"src/scrobot_localization/config/ekf.yaml"
        with tempfile.TemporaryDirectory() as td:
            produced=prepare_configurations(
                DEFAULT_RATES,controllers,ekf,td,
                pipeline=DEFAULT_PIPELINE,initial_pose=pose,
            )
            params=yaml.safe_load(
                Path(produced["ekf_params"]).read_text()
            )["ekf_filter_node"]["ros__parameters"]
        self.assertEqual(params["initial_state"],ekf_initial_state(pose))

        for bad in (
            {"x":0.0,"y":0.0},
            {"x":0.0,"y":0.0,"yaw":float("nan")},
            {"x":False,"y":0.0,"yaw":0.0},
        ):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    validate_initial_pose(bad)

    def test_nav2_shared_wheel_speed_envelope_preserves_curvature(self):
        self.assertAlmostEqual(WHEEL_RADIUS_M,0.05)
        self.assertAlmostEqual(WHEEL_SEPARATION,0.42)
        self.assertAlmostEqual(MAX_WHEEL_MPS,100*2*math.pi/60*WHEEL_RADIUS_M)
        for v,w in ((0.40,2.00),(0.40,0.0),(0.0,2.0),(-0.4,2.0),(0.2,-4.0)):
            limited_v,limited_w=speed_envelope(v,w)
            left,right=wheel_speeds(limited_v,limited_w)
            self.assertLessEqual(max(abs(left),abs(right)),MAX_WHEEL_MPS+1e-9)
            if v and w and (abs(v)+WHEEL_SEPARATION/2*abs(w)>MAX_WHEEL_MPS):
                self.assertAlmostEqual(limited_v/v,limited_w/w)

    def test_nav2_shared_wheel_acceleration_ramp_is_enforced(self):
        limiter=WheelCommandLimiter()
        self.assertEqual(limiter.step(0.0,0.0,0.0),(0.0,0.0))
        previous=(0.0,0.0)
        for tick in range(1,121):
            if tick<35:
                request=(0.40,2.00)
            elif tick<75:
                request=(-0.40,-2.00)
            elif tick<100:
                request=(0.0,8.0)
            else:
                request=(0.0,0.0)
            v,w=limiter.step(*request,tick*0.01)
            current=wheel_speeds(v,w)
            self.assertLessEqual(max(abs(current[0]),abs(current[1])),MAX_WHEEL_MPS+1e-9)
            self.assertLessEqual(
                max(abs(current[i]-previous[i]) for i in (0,1)),
                MAX_WHEEL_ACCEL_MPS2*0.01+1e-8,
            )
            previous=current

    def test_odometry_lab_gui_uses_a_profile_dropdown_and_fixed_nominal_targets(self):
        ui=(REPO/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        for profile in ("stationary","straight","reverse","spin90",
                        "spin180","spin360","square","figure8"):
            self.assertIn('value="'+profile+'"',ui)
        self.assertIn('id="odo-profile-host"',ui)
        self.assertIn("const NOMINAL_LINEAR_MPS=0.40",ui)
        self.assertIn("const NOMINAL_ANGULAR_RADPS=2.00",ui)
        self.assertNotIn('"Linear speed",0.05,0.50',ui)
        self.assertNotIn("updateMotionReadout()",ui)
        self.assertNotIn("profilePeakSpeed(",ui)
        self.assertIn('["pre","running"].includes(s.state)',ui)
        self.assertIn('Run unavailable:',ui)

    def test_ideal_reference_is_independent_of_the_physical_limiter(self):
        with patch("core.WheelCommandLimiter.step",side_effect=AssertionError(
            "ideal reference must not call the physical limiter"
        )):
            straight=reference_path({**DEFAULTS,"profile":"straight"})
            square=reference_trajectory({**DEFAULTS,"profile":"square"})
            figure8=reference_trajectory({**DEFAULTS,"profile":"figure8"})
        self.assertEqual(straight[0],[0.0,0.0])
        self.assertAlmostEqual(straight[-1][0],1.6,places=6)
        self.assertAlmostEqual(straight[-1][1],0.0,places=6)
        self.assertAlmostEqual(square[-1]["x"],0.0,places=8)
        self.assertAlmostEqual(square[-1]["y"],0.0,places=8)
        self.assertAlmostEqual(square[-1]["yaw"],2*math.pi,places=8)
        stationary=reference_path({**DEFAULTS,"profile":"stationary"})
        self.assertEqual(stationary,[[0.0,0.0]])
        with self.assertRaises(ValueError):
            reference_path(DEFAULTS,samples_per_segment=0)

    def test_square_reference_has_exact_sides_and_in_place_ninety_degree_turns(self):
        rows=reference_trajectory({**DEFAULTS,"profile":"square"})
        dt=0.01
        spin_groups=[]
        current=[]
        for row in rows[1:]:
            if abs(row["omega"])>1e-9:
                current.append(row)
            elif current:
                spin_groups.append(current)
                current=[]
        if current:
            spin_groups.append(current)
        self.assertEqual(len(spin_groups),4)
        for group in spin_groups:
            self.assertTrue(all(abs(row["vx"])<1e-12 for row in group))
            self.assertAlmostEqual(sum(row["omega"]*dt for row in group),math.pi/2,places=8)
            self.assertLess(max(row["x"] for row in group)-min(row["x"] for row in group),1e-10)
            self.assertLess(max(row["y"] for row in group)-min(row["y"] for row in group),1e-10)

        straight_distance=0.0
        side_lengths=[]
        for row in rows[1:]:
            if abs(row["vx"])>1e-9:
                straight_distance+=row["vx"]*dt
            elif straight_distance>0:
                side_lengths.append(straight_distance)
                straight_distance=0.0
        if straight_distance>0:
            side_lengths.append(straight_distance)
        self.assertEqual(len(side_lengths),4)
        for length in side_lengths:
            self.assertAlmostEqual(length,0.5,places=8)
        self.assertAlmostEqual(rows[-1]["x"],0.0,places=8)
        self.assertAlmostEqual(rows[-1]["y"],0.0,places=8)
        self.assertAlmostEqual(rows[-1]["yaw"],2*math.pi,places=8)

    def test_figure8_reference_is_smooth_forward_motion_with_curvature_limits(self):
        settings={**DEFAULTS,"profile":"figure8"}
        rows=reference_trajectory(settings)
        commands=command_schedule(settings)
        self.assertGreater(len(rows),500)
        self.assertAlmostEqual(rows[0]["x"],0.0,places=8)
        self.assertAlmostEqual(rows[0]["y"],0.0,places=8)
        self.assertAlmostEqual(rows[0]["yaw"],0.0,places=8)
        self.assertAlmostEqual(rows[-1]["x"],0.0,places=6)
        self.assertAlmostEqual(rows[-1]["y"],0.0,places=6)
        self.assertAlmostEqual(rows[-1]["yaw"],0.0,places=6)
        self.assertLess(min(row["x"] for row in rows),-0.1)
        self.assertGreater(max(row["x"] for row in rows),0.1)
        self.assertLess(min(row["y"] for row in rows),-0.1)
        self.assertGreater(max(row["y"] for row in rows),0.1)
        active=[row for row in rows if abs(row["omega"])>1e-8]
        self.assertTrue(active)
        self.assertTrue(all(row["vx"]>0 for row in active))
        self.assertLessEqual(max(abs(row["omega"]) for row in rows),2.0+1e-9)
        wheel_history=[wheel_speeds(v,w) for v,w in commands]
        for left,right in wheel_history:
            self.assertLessEqual(max(abs(left),abs(right)),MAX_WHEEL_MPS+1e-8)
        for previous,current in zip(wheel_history,wheel_history[1:]):
            self.assertLessEqual(
                max(abs(current[i]-previous[i]) for i in (0,1)),
                MAX_WHEEL_ACCEL_MPS2*0.01+1e-6,
            )

    def test_physical_deviation_and_estimator_error_are_separate_metrics(self):
        reference=[]
        truth=[]
        estimate=[]
        for index in range(8):
            t=index*0.01
            reference.append({
                "t":t,"x":0.1*t,"y":0.0,"yaw":0.0,
                "vx":0.1,"omega":0.0,
            })
            actual={
                "t":t,"x":0.1*t,"y":0.02*t,"yaw":0.05*t,
                "vx":0.1,"omega":0.05,
            }
            truth.append(dict(actual))
            estimate.append(dict(actual))
        metrics=analyse({
            "reference":reference,
            "ground_truth":truth,
            "ekf":estimate,
        })
        self.assertGreater(metrics["physical"]["position"]["rmse"],0.0)
        self.assertGreater(metrics["physical"]["yaw"]["rmse"],0.0)
        self.assertEqual(metrics["filtered"]["position"]["rmse"],0.0)
        self.assertEqual(metrics["filtered"]["yaw"]["rmse"],0.0)
        self.assertTrue(metrics["physical_series"]["position"])
        self.assertTrue(metrics["series"]["position"])

    def test_initial_pose_offset_remains_visible_in_shared_gazebo_frame(self):
        truth_origin={"x":10.0,"y":5.0,"yaw":1.0}
        estimate_origin={"x":10.2,"y":5.0,"yaw":1.1}
        truth=[{"t":-0.02,"x":10.0,"y":5.0,"yaw":1.0}]
        estimate=[{"t":-0.01,"x":10.2,"y":5.0,"yaw":1.1}]
        for i in range(6):
            t=i*0.01
            truth.append({
                "t":t,"x":truth_origin["x"]+t,
                "y":truth_origin["y"],"yaw":truth_origin["yaw"],
            })
            estimate.append({
                "t":t,"x":estimate_origin["x"]+t,
                "y":estimate_origin["y"],"yaw":estimate_origin["yaw"],
            })
        gt_frame=interpolate_pose(truth,0.0)
        alignment=pose_alignment(estimate,truth,0.0)
        gt_path=relative_xy_path(truth,origin=gt_frame,start_time=0.0)
        ekf_path=relative_xy_path(
            estimate,origin=alignment["truth_origin"],start_time=0.0
        )
        self.assertEqual(gt_path[0],[0.0,0.0])
        self.assertGreater(math.hypot(*ekf_path[0]),0.19)
        errors=pose_error_series(estimate,truth)
        self.assertEqual(errors["position"][0]["t"],0.0)
        self.assertAlmostEqual(errors["position"][0]["error"],0.2,places=6)
        self.assertAlmostEqual(
            errors["yaw"][0]["error"],math.degrees(0.1),places=5
        )
        self.assertTrue(all(row["t"]>=0 for row in errors["position"]))

        # A growing displacement after t=0 must remain visible as additional drift.
        drifting=[dict(row) for row in estimate]
        for row in drifting:
            if row["t"]>=0.0:
                row["x"]+=0.1*row["t"]
        drift=pose_error_series(drifting,truth)
        self.assertAlmostEqual(drift["position"][0]["error"],0.2,places=6)
        self.assertGreater(drift["position"][-1]["error"],0.204)

    def test_late_ekf_start_aligns_at_first_shared_timestamp_without_aborting(self):
        truth_origin={"x":10.0,"y":5.0,"yaw":1.0}
        estimate_origin={"x":10.0,"y":5.0,"yaw":1.0}
        truth=[]
        estimate=[]
        # Ground truth publishes at 50 Hz while the EKF starts later and has
        # a different phase. The shared alignment time is between truth samples.
        for index in range(7):
            t=index*0.02
            distance=t
            truth.append({
                "t":t,
                "x":truth_origin["x"]+math.cos(truth_origin["yaw"])*distance,
                "y":truth_origin["y"]+math.sin(truth_origin["yaw"])*distance,
                "yaw":truth_origin["yaw"],
            })
            if index<6:
                ekf_t=0.01+index*0.02
                ekf_distance=ekf_t
                estimate.append({
                    "t":ekf_t,
                    "x":estimate_origin["x"]+math.cos(estimate_origin["yaw"])*ekf_distance,
                    "y":estimate_origin["y"]+math.sin(estimate_origin["yaw"])*ekf_distance,
                    "yaw":estimate_origin["yaw"],
                })
        alignment=pose_alignment(estimate,truth)
        self.assertIsNotNone(alignment)
        self.assertAlmostEqual(alignment["time"],0.01,places=8)
        errors=pose_error_series(estimate,truth)
        self.assertGreaterEqual(len(errors["position"]),5)
        self.assertAlmostEqual(errors["position"][0]["t"],0.01,places=8)
        self.assertAlmostEqual(errors["position"][0]["error"],0.0,places=8)
        self.assertAlmostEqual(errors["yaw"][0]["error"],0.0,places=8)
        self.assertLess(max(row["error"] for row in errors["position"]),1e-7)

        gt_path=relative_xy_path(
            truth,origin=alignment["truth_origin"],start_time=alignment["time"]
        )
        ekf_path=relative_xy_path(
            estimate,origin=alignment["truth_origin"],start_time=alignment["time"]
        )
        # The interpolated common-start pose must be present even though the
        # ground-truth publisher did not emit a message at t=0.01.
        self.assertEqual(gt_path[0],[0.0,0.0])
        self.assertEqual(ekf_path[0],[0.0,0.0])

    def test_physical_and_estimator_error_groups_share_delayed_ekf_start(self):
        truth=[]
        estimate=[]
        reference=[]
        for index in range(13):
            t=index*0.01
            truth.append({
                "t":t,"x":0.2*t,"y":0.0,"yaw":0.0,
                "vx":0.2,"omega":0.0,
            })
            if t>=0.03:
                local_t=t-0.03
                reference.append({
                    "t":t,"x":0.2*local_t,"y":0.0,"yaw":0.0,
                    "vx":0.2,"omega":0.0,
                })
                estimate.append({
                    "t":t,"x":0.2*t,"y":0.0,"yaw":0.0,
                    "vx":0.2,"omega":0.0,
                })
        metrics=analyse({
            "reference":reference,
            "ground_truth":truth,
            "ekf":estimate,
        })
        self.assertEqual(metrics["physical_series"]["position"][0]["t"],0.03)
        self.assertEqual(metrics["series"]["position"][0]["t"],0.03)
        self.assertEqual(metrics["physical_series"]["linear_velocity"][0]["t"],0.03)
        self.assertEqual(metrics["series"]["linear_velocity"][0]["t"],0.03)
        self.assertGreater(metrics["physical"]["position"]["rmse"],0.0)
        self.assertAlmostEqual(metrics["filtered"]["position"]["rmse"],0.0,places=8)

    def test_reference_path_crops_and_rebases_to_late_alignment_time(self):
        full=reference_path(DEFAULTS)
        cropped=reference_path(DEFAULTS,start_time=0.10)
        self.assertEqual(full[0],[0.0,0.0])
        self.assertEqual(cropped[0],[0.0,0.0])
        self.assertGreater(cropped[-1][0],0.0)
        self.assertLess(cropped[-1][0],full[-1][0])
        self.assertAlmostEqual(cropped[-1][1],0.0,places=4)

    def test_scalar_velocity_errors_exclude_pre_run_samples(self):
        truth=[{"t":i*0.01,"vx":0.4} for i in range(7)]
        estimate=[
            {"t":-0.01,"vx":20.0},
            *[{"t":i*0.01,"vx":0.4} for i in range(7)],
        ]
        series=scalar_error_series(estimate,truth,"vx")
        self.assertEqual(len(series),7)
        self.assertEqual(series[0]["t"],0.0)
        self.assertTrue(all(abs(row["error"])<1e-12 for row in series))

    def test_odometry_pipeline_ui_source_batch_and_experiment_contract(self):
        ui=(REPO/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        self.assertIn('id="odo-wheel-source"',ui)
        self.assertIn('value="encoder_ticks"',ui)
        self.assertIn('value="rpm"',ui)
        self.assertIn("wheel_source:$('odo-wheel-source')",ui)
        self.assertIn("if(experiment&&results)experiment.append(results);",ui)
        self.assertIn("['configure','Configure',[configure]]",ui)
        self.assertIn("['experiment','Experiment',[experiment]]",ui)
        self.assertNotIn("['results','Results',[results]]",ui)
        self.assertIn("api('/api/pipeline/batch/add',{config})",ui)
        self.assertIn("api('/api/pipeline/batch/select',{",ui)
        self.assertIn("api('/api/pipeline/batch/remove',{config_id:config.id})",ui)
        self.assertNotIn("async function saveBatch",ui)
        self.assertIn("pendingSelections",ui)
        self.assertIn("latestStatusPoll",ui)
        runtime=(REPO/"tools/labs/odometry_lab/backend/runtime.py").read_text()
        self.assertIn('"reference":reference_path(settings,start_time=alignment_time)',runtime)
        self.assertIn('"motion_settings":{',runtime)
        self.assertIn('"reference_path":reference_path(',runtime)
        self.assertIn('start_time=reference_start',runtime)
        self.assertIn('reference_start=trajectory_status.get("alignment_time_s")',runtime)
        ros=(REPO/"tools/labs/odometry_lab/ros_adapter.py").read_text()
        self.assertIn('alignment=pose_alignment(',ros)
        self.assertIn('self.run_settings,start_time=alignment_time',ros)
        self.assertIn('"t":round(float(row["t"])+alignment_time,6)',ros)
        self.assertIn('dataset["reference"]=[',ros)
        self.assertIn("https://cdn.plot.ly/plotly-4.4.0.min.js",ui)
        self.assertIn("Plotly.react(",ui)
        self.assertIn('pathTrace("Ideal reference",reference,"#9db2c5"',ui)
        self.assertIn('name+" · Gazebo ground truth"',ui)
        self.assertIn('name+" · estimator"',ui)
        self.assertIn('item.physical_error_series?.[key]||[]',ui)
        self.assertIn('item.comparison_model==="ideal-reference-v1"',ui)
        self.assertIn("previous limiter-shaped reference model are hidden",ui)
        self.assertIn('result.comparison_model===\'ideal-reference-v1\'',ui)
        self.assertIn('dash:"dot"',ui)
        self.assertIn('"error_series":metrics.get("series") or {}',runtime)
        self.assertIn('function renderMetricPlot(id,configurations,unit,absolute=false)',ui)
        self.assertIn('(configurations||[]).forEach((configuration,index)=>{',ui)
        self.assertIn('item.error_series?.[key]||[]',ui)
        self.assertIn('renderConfigurationErrors("metric-position","position","m",true)',ui)
        self.assertIn("Math.ceil(traces.length/8)",ui)
        self.assertIn('layout.margin={l:48,r:8,t:34+legendRows*12,b:34}',ui)
        self.assertIn('layout.yaxis.scaleanchor="x"',ui)
        self.assertIn('$("run").onclick=()=>{',ui)
        self.assertIn('const batchRun=$("odo-batch-run")',ui)
        self.assertNotIn("<canvas",ui)
        self.assertNotIn('let r=await api("/api/run",{});',ui)
        self.assertIn("Three independent views: ideal mathematical reference, realized Gazebo ground truth, and each configuration's estimated path",ui)
        self.assertIn('config_name:"Gazebo vs ideal"',ui)
        self.assertIn('physical_error_series',ui)
        self.assertIn('"physical_error_series":metrics.get("physical_series") or {}',runtime)
        self.assertIn('"physical_position_rmse_m":physical_position.get("rmse")',runtime)
        self.assertNotIn("The reference path includes the same velocity and acceleration limits as the live command",ui)
        self.assertNotIn("All paths use the same Gazebo ground-truth pose at t=0",ui)
        self.assertIn("const NOMINAL_LINEAR_MPS=0.40",ui)
        self.assertIn("const NOMINAL_ANGULAR_RADPS=2.00",ui)
        self.assertIn("grid-template-columns:repeat(2,minmax(0,1fr))",ui)
        self.assertIn("odo-batch-results{grid-column:1/-1",ui)
        self.assertIn("grid-template-rows:repeat(4,minmax(0,1fr))",ui)
        self.assertIn('layout.yaxis.constrain="range"',ui)
        self.assertIn("window.Plotly.Plots.resize(element)",ui)
        self.assertIn("function syncOdometryResultsHeights()",ui)
        self.assertIn("if(!element.__scPlotInitialized)element.replaceChildren()",ui)
        self.assertIn("aspect-ratio:1/1",ui)
        self.assertIn("odo-filtered-metric-grid{display:grid;grid-template-columns:minmax(0,1fr)",ui)
        self.assertNotIn(".odo-run-grid",ui)
        self.assertNotIn("#odo-motion-host",ui)
        self.assertIn("const profileField=byId('profile')?.closest('.field')",ui)
        self.assertIn("byId('odo-profile-host').append(profileField)",ui)
        self.assertNotIn("byId('odo-motion-host').append(motion)",ui)
        self.assertIn("const metricGrid=byId('odo-filtered-metric-grid')",ui)
        self.assertIn("byId('odo-metrics-host').append(metricGrid)",ui)
        self.assertNotIn("Metric definitions",ui)
        self.assertNotIn("Heading comparison",ui)
        self.assertIn('id="metric-position"',ui)
        self.assertIn('id="metric-yaw"',ui)
        self.assertIn('id="metric-linear-velocity"',ui)
        self.assertIn('id="metric-angular-velocity"',ui)
        self.assertIn('id="metric-physical-position-rmse"',ui)
        self.assertIn('id="metric-physical-yaw-rmse"',ui)
        self.assertIn('id="metric-physical-linear-rmse"',ui)
        self.assertIn('id="metric-physical-angular-rmse"',ui)
        self.assertIn("if(item.profile!==settings?.profile)return false;",ui)
        self.assertIn('id="odo-trajectory-host"',ui)
        self.assertNotIn("Wheel odom</span>",ui)
        self.assertNotIn("Madgwick IMU yaw",ui)
        self.assertIn("CSV logs include raw gyro, accelerometer, magnetic vector",ui)
        self.assertNotIn("Magnetic field-vector angle is not an absolute heading",ui)
        self.assertNotIn('id="actualWheelSpeed"',ui)
        self.assertNotIn('id="nominalPreset"',ui)
        layout=(REPO/"tools/labs/shared/lab_layout.js").read_text()
        self.assertIn("['odo-load-yaml','Load YAML']",layout)
        self.assertIn("byId('odo-trajectory-host').append(panels[1])",layout)
        self.assertIn("note.classList.add('sc-description','odo-footnote')",layout)
        self.assertIn("panels[2].remove()",layout)
        self.assertIn("qa(':scope > .panel',n).length>=2",layout)
        self.assertNotIn("qa(':scope > .panel',n).length>=3",layout)

    def test_batch_mutations_use_small_targeted_requests(self):
        ui=(REPO/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        api=(REPO/"tools/labs/odometry_lab/backend/http_api.py").read_text()
        runtime=(REPO/"tools/labs/odometry_lab/backend/runtime.py").read_text()
        self.assertIn("api('/api/pipeline/batch/remove',{config_id:config.id})",ui)
        self.assertIn("api('/api/pipeline/batch/select',{",ui)
        self.assertIn("api('/api/pipeline/batch/add',{config})",ui)
        self.assertNotIn("async function saveBatch",ui)
        for route in (
            'path=="/api/pipeline/batch/add"',
            'path=="/api/pipeline/batch/remove"',
            'path=="/api/pipeline/batch/select"',
        ):
            self.assertIn(route,api)
        self.assertIn("def remove_pipeline_configuration(self, config_id):",runtime)
        self.assertIn("def select_pipeline_configuration(self, config_id, selected):",runtime)
        self.assertIn("MAX_JSON_BODY_BYTES=4*1024*1024",api)
        self.assertIn("except RequestTooLargeError as exc:",api)

    def test_description_toggle_covers_explanatory_copy_but_not_live_status(self):
        ui=(REPO/"tools/labs/odometry_lab/web/dashboard.html").read_text()
        descriptions=(
            '<p class="sc-description">Configure the measurement pipeline, tune estimators',
            '<p class="sc-description">Publish saved frequencies to',
            '<p class="sc-description">Measured rate is calculated from message-header timestamps',
            '<p class="sc-description">Cumulative ticks and wheel angular velocity',
            '<p class="sc-description">Gyroscope angular velocity and accelerometer linear acceleration',
            '<p class="sc-description">Optional input for Madgwick',
            '<p class="sc-description">Always consumes raw IMU',
            '<p class="sc-description">When enabled, automatically consumes the optional magnetometer',
            '<small class="odo-slot-note sc-description">Select the wheel measurements fused by the EKF',
            '<small class="sc-description">Include angular velocity and linear acceleration together',
            '<p class="sc-description">The active input slots and selected measurements',
            '<p class="sc-description">Fused pose, orientation, and velocity',
            '<p class="sc-description">Used for trajectory and error metrics',
            '<p class="odo-footnote sc-description">The diagram shows the configured frontend topology',
            '<p class="sc-description">CSV logs include raw gyro, accelerometer, magnetic vector',
            '<small class="sc-description">nav_msgs/Odometry · always on</small>',
            '<small class="sc-description">sensor_msgs/Imu · always on</small>',
            '<small class="sc-description">sensor_msgs/MagneticField · optional</small>',
            '<small class="sc-description">nav_msgs/Odometry · evaluation only</small>',
            "detail.className='odo-batch-config-summary'",
            "titleLine.append(name,detail)",
            "empty.textContent='No batch results yet.'",
            "guidance.className='sc-description'",
            'guidance.textContent=(results||[]).some(item=>sameMotion(item,settings)&&item.comparison_model!=="ideal-reference-v1")?',
            "Saved results from the previous limiter-shaped reference model are hidden.",
            "Select saved configurations and run them on the same ideal reference.",
            '<p class="sc-description">Save pipeline configurations in the Odometry Lab YAML',
            '<p class="sc-description">Saved configurations are stored in',
            '<p id="odo-node-editor-subtitle" class="sc-description">Node details and configuration contract',
            '<p class="odo-editor-preview-note sc-description">This interactive diagram is a frontend configuration draft',
            '<span>Runtime telemetry is not supplied by this backend yet',
            '<span>Process CPU measurement is not supplied yet',
            '<span>Process memory measurement is not supplied yet',
            '<span>Elapsed Gazebo simulation time',
        )
        for fragment in descriptions:
            with self.subTest(description=fragment):
                self.assertIn(fragment,ui)
        for telemetry_caption in (
            "Runtime telemetry is not supplied by this backend yet.",
            "Process CPU measurement is not supplied yet.",
            "Process memory measurement is not supplied yet.",
            "Elapsed Gazebo simulation time",
        ):
            with self.subTest(telemetry_caption=telemetry_caption):
                self.assertIn("<span>"+telemetry_caption+"</span>",ui)
                self.assertNotIn('<span class="sc-description">'+telemetry_caption,ui)
        self.assertIn('class="odo-batch-heading-actions"',ui)
        self.assertIn('id="odo-batch-add">Save configuration</button>',ui)
        self.assertIn("addButton.disabled=false;",ui)
        self.assertIn("Loading saved configurations from the Odometry Lab YAML",ui)
        self.assertIn("className='odo-batch-config-summary'",ui)
        self.assertIn("titleLine.append(name,detail)",ui)
        self.assertNotIn("detail.className='sc-description'",ui)
        for fragment in (
            'id="runStatus" class="hint sc-contextual-message"',
            'id="publishStatus" class="hint sc-contextual-message"',
            'id="odo-batch-status" class="odo-batch-status"',
        ):
            self.assertIn(fragment,ui)
            self.assertNotIn(fragment.replace('class="','class="sc-description '),ui)

        components=(REPO/"tools/labs/shared/lab_components.js").read_text()
        self.assertIn("const work = document.body",components)
        self.assertIn("mark(work)",components)
        self.assertIn("new MutationObserver(() => mark(work)).observe(work",components)
        self.assertIn("!['p', 'span', 'small'].includes(tag)",components)

    def test_yaml_load_and_current_pipeline_backend_are_connected(self):
        ui=(REPO/"tools/labs/odometry_lab/index.html").read_text()
        backend=(REPO/"tools/labs/odometry_lab/backend/http_api.py").read_text()
        runtime=(REPO/"tools/labs/odometry_lab/backend/runtime.py").read_text()
        self.assertIn('id="odo-load-yaml"',ui)
        self.assertIn('apiGet("/api/config/load")',ui)
        self.assertIn('"/api/config/load"',backend)
        self.assertIn('"/api/pipeline/current"',backend)
        self.assertIn("def load_lab_config(self)",runtime)
        self.assertIn('"pipeline":deepcopy(self.current_pipeline)',runtime)
        self.assertIn("pipeline=self.active_pipeline",runtime)
        self.assertIn("self.current_pipeline",runtime)

    def test_pipeline_output_width_preserves_intrinsic_height_and_arrows_use_svg_edges(self):
        ui=(REPO/"tools/labs/odometry_lab/index.html").read_text()
        self.assertIn(
            "body.sc-odometry .odo-output-node{align-self:stretch;width:100%;flex:none;height:auto;min-height:0;",
            ui,
        )
        self.assertNotIn(
            "body.sc-odometry .odo-output-node{align-self:stretch;flex:1;display:flex;",
            ui,
        )
        self.assertIn("const layer=svg.getBoundingClientRect()",ui)
        self.assertIn('refX="7"',ui)
        self.assertNotIn('<span class="odo-pill odo-pill-current">Always on</span>',ui)
        self.assertNotIn('<span class="odo-pill odo-pill-current">Always enabled</span>',ui)

    def test_final_filtered_odometry_reports_four_rmse_and_ise_metrics(self):
        truth=[]
        filtered=[]
        for i in range(101):
            t=i*.01
            truth.append({
                "t":t,"x":t,"y":0.0,"yaw":0.0,
                "vx":0.1,"omega":0.2,
            })
            filtered.append({
                "t":t,"x":t+.05*t*t,"y":0.0,"yaw":.1*t,
                "vx":0.2,"omega":0.3,
            })
        metrics=analyse({"ekf":filtered,"ground_truth":truth})
        self.assertEqual(
            set(metrics["filtered"]),
            {"position","yaw","linear_velocity","angular_velocity"},
        )
        for name in ("position","yaw","linear_velocity","angular_velocity"):
            self.assertIsNotNone(metrics["filtered"][name])
            self.assertGreater(metrics["filtered"][name]["rmse"],0)
            self.assertGreater(metrics["filtered"][name]["ise"],0)
            self.assertGreaterEqual(metrics["filtered"][name]["samples"],5)
            self.assertGreaterEqual(len(metrics["series"][name]),2)
            self.assertEqual(set(metrics["series"][name][0]),{"t","error"})
        self.assertAlmostEqual(
            metrics["filtered"]["linear_velocity"]["ise"],0.01,delta=1e-6
        )
        self.assertAlmostEqual(
            metrics["filtered"]["angular_velocity"]["ise"],0.01,delta=1e-6
        )

    def test_yaw_math_and_normalized_pose_accuracy(self):
        self.assertAlmostEqual(wrap(math.radians(370)),math.radians(10))
        self.assertAlmostEqual(quaternion_yaw((0,0,0,1)),0)
        truth=[]
        wheel=[]
        for i in range(101):
            t=i*.01
            truth.append({"t":t,"x":3+t,"y":7.0,"yaw":1.1})
            wheel.append({"t":t,"x":10+t,"y":2.0,"yaw":1.1})
        m=pose_metrics(wheel,truth)
        self.assertIsNotNone(m)
        self.assertEqual(m["samples"],101)
        # The initial estimator offset must remain visible. The EKF is
        # explicitly seeded at the spawn pose, so independent re-zeroing is
        # no longer allowed to hide a bad initial x/y estimate.
        self.assertAlmostEqual(m["position_rmse_m"],math.sqrt(74),places=5)
        self.assertAlmostEqual(m["yaw_rmse_deg"],0,delta=1e-6)

        identical=pose_metrics(truth,truth)
        self.assertEqual(identical["position_rmse_m"],0)
        self.assertEqual(identical["yaw_rmse_deg"],0)

        fixed=[{"t":x["t"],"x":x["x"]+5,
                "y":x["y"]-2,"yaw":x["yaw"]} for x in truth]
        m=pose_metrics(fixed,truth)
        self.assertAlmostEqual(m["position_rmse_m"],math.sqrt(29),places=5)
        self.assertEqual(m["yaw_rmse_deg"],0)

        offset=[{**x,"x":x["x"]+(i*.002)} for i,x in enumerate(truth)]
        m=pose_metrics(offset,truth)
        self.assertGreater(m["position_rmse_m"],.05)

    def test_nonfinite_odometry_samples_are_excluded_from_metrics(self):
        truth=[{"t":i*0.01,"x":i*0.01,"y":0.0,"yaw":0.0,
                "vx":0.2,"omega":0.1} for i in range(101)]
        estimate=[dict(row) for row in truth]
        estimate.extend([
            {"t":1.01,"x":float("nan"),"y":0.0,"yaw":0.0,
             "vx":0.2,"omega":0.1},
            {"t":1.02,"x":1.02,"y":0.0,"yaw":float("inf"),
             "vx":0.2,"omega":0.1},
            {"t":float("nan"),"x":1.0,"y":0.0,"yaw":0.0,
             "vx":0.2,"omega":0.1},
        ])
        metrics=analyse({"ground_truth":truth,"ekf":estimate})
        self.assertAlmostEqual(metrics["filtered"]["position"]["rmse"],0.0)
        self.assertAlmostEqual(metrics["filtered"]["yaw"]["rmse"],0.0)
        self.assertEqual(len(metrics["series"]["position"]),101)
        self.assertEqual(len(metrics["series"]["yaw"]),101)

    def test_stream_timing_uses_constant_memory_and_preserves_full_run_stats(self):
        meter=StreamTiming()
        self.assertFalse(hasattr(meter,"rows"))
        for index in range(1000):
            stamp=index*0.01
            meter.add(stamp,stamp+0.02,stamp)
        summary=meter.summary()
        self.assertEqual(summary["count"],1000)
        self.assertAlmostEqual(summary["wall_hz"],100.0,places=5)
        self.assertAlmostEqual(summary["sim_hz"],100.0,places=5)
        self.assertAlmostEqual(summary["jitter_ms"],0.0,places=5)
        self.assertAlmostEqual(summary["mean_age_sim_s"],0.02,places=5)
        self.assertEqual(summary["stamp_nonmonotonic"],0)
        meter.add(9.99,10.01,9.99)
        self.assertEqual(meter.summary()["stamp_nonmonotonic"],1)
        self.assertEqual(meter.summary()["count"],1001)

    def test_interpolation_and_stream_metrics(self):
        rows=[{"t":0.0,"x":0,"y":0,"yaw":math.radians(175)},
              {"t":1.0,"x":1,"y":2,"yaw":math.radians(-175)}]
        interp=interpolate_pose(rows,.5)
        self.assertAlmostEqual(interp["x"],.5)
        self.assertAlmostEqual(abs(interp["yaw"]),math.pi)
        self.assertIsNone(interpolate_pose(rows,-.2))
        meter=StreamMeter()
        for i in range(100):
            meter.add(i*.01,"base_link")
        stats=meter.status()
        self.assertAlmostEqual(stats["hz"],100)
        self.assertAlmostEqual(stats["jitter_ms"],0)
        self.assertEqual(stats["frame_id"],"base_link")
        meter.add(.99,"base_link")
        self.assertEqual(meter.status()["stamp_nonmonotonic"],1)

    def test_independent_gyro_and_wheel_velocity_accuracy(self):
        gt=[{"t":i*.01,"vx":0.2,"omega":0.5,"yaw":i*.005,
             "x":0.0,"y":0.0} for i in range(101)]
        wheel=[{"t":x["t"],"vx":0.2,"omega":0.5} for x in gt]
        imu=[{"t":x["t"],"gyro_z":0.5} for x in gt]
        self.assertEqual(velocity_error_metrics(wheel,gt,"vx")["rmse"],0)
        self.assertEqual(velocity_error_metrics(wheel,gt,"omega")["rmse"],0)
        self.assertEqual(
            velocity_error_metrics(imu,gt,"gyro_z","omega")["rmse"],0)
        self.assertAlmostEqual(stationary_gyro_stats(imu)["gyro_mean_rad_s"],0.5)
        mag=[{"t":x["t"],"raw_field_xy_deg":-math.degrees(x["yaw"]),
              "field_x_t":30e-6,"field_y_t":0} for x in gt]
        metrics=magnetic_relative_heading_metrics(mag,gt)
        self.assertAlmostEqual(metrics["yaw_rmse_deg"],0,delta=.01)
        self.assertIsNone(magnetic_relative_heading_metrics([],gt))

    def test_generated_controller_and_ekf_rates_without_touching_source(self):
        controllers=REPO/"src/scrobot_control/config/controllers.yaml"
        ekf=REPO/"src/scrobot_localization/config/ekf.yaml"
        source_odom=controllers.read_text()
        source_ekf=ekf.read_text()
        published=REPO/"src/scrobot_simulation/config/odometry_calibration.yaml"
        self.assertEqual(load_rates(published),DEFAULT_RATES)
        with tempfile.TemporaryDirectory() as td:
            rates={**DEFAULT_RATES,"wheel_odom_hz":80,"ekf_hz":120}
            produced=prepare_configurations(rates,controllers,ekf,td)
            c=yaml.safe_load(Path(produced["controller_params"]).read_text())
            e=yaml.safe_load(Path(produced["ekf_params"]).read_text())
            base_e=yaml.safe_load(ekf.read_text())["ekf_filter_node"]["ros__parameters"]
            self.assertEqual(c["controller_manager"]["ros__parameters"]["update_rate"],100)
            self.assertEqual(c["diff_drive_controller"]["ros__parameters"]["publish_rate"],80)
            self.assertEqual(e["ekf_filter_node"]["ros__parameters"]["frequency"],120)
            # Without an explicitly published pipeline, preserve the legacy
            # EKF wheel and IMU masks rather than inventing a new topology.
            self.assertEqual(e["ekf_filter_node"]["ros__parameters"]["odom0_config"],base_e["odom0_config"])
            self.assertEqual(e["ekf_filter_node"]["ros__parameters"]["imu0_config"],base_e["imu0_config"])
        self.assertEqual(controllers.read_text(),source_odom)
        self.assertEqual(ekf.read_text(),source_ekf)
        with self.assertRaises(ValueError):
            validated_rates({**DEFAULT_RATES,"wheel_odom_hz":150})

    def test_estimator_pipeline_generates_expected_ekf_inputs(self):
        controllers=REPO/"src/scrobot_control/config/controllers.yaml"
        ekf=REPO/"src/scrobot_localization/config/ekf.yaml"
        with tempfile.TemporaryDirectory() as td:
            pipeline={
                "nodes":{"wheel":True,"madgwick":False,"heading":False,"magnetometer":False},
                "wheel_fields":["x","y","vyaw"],
                "imu_feedthrough":False,
            }
            produced=prepare_configurations(
                DEFAULT_RATES,controllers,ekf,td,pipeline=pipeline,
                initial_pose=ODOMETRY_INITIAL_POSE,
            )
            config=yaml.safe_load(Path(produced["ekf_params"]).read_text())["ekf_filter_node"]["ros__parameters"]
            self.assertEqual(config["initial_state"],ekf_initial_state(ODOMETRY_INITIAL_POSE))
            self.assertEqual(config["odom0_config"][0],True)
            self.assertEqual(config["odom0_config"][1],True)
            self.assertEqual(config["odom0_config"][7],False)
            self.assertEqual(config["odom0_config"][11],True)
            self.assertEqual(config["imu0"],"/imu/data_raw")
            self.assertEqual(config["imu0_config"][11],True)
            self.assertEqual(config["imu0_config"][12],True)
            self.assertEqual(config["imu0_config"][13],True)
            self.assertFalse(config["imu0_config"][5])
            controller=yaml.safe_load(Path(produced["controller_params"]).read_text())
            self.assertTrue(
                controller["diff_drive_controller"]["ros__parameters"]["position_feedback"]
            )

    def test_wheel_source_selects_encoder_or_rpm_feedback(self):
        controllers=REPO/"src/scrobot_control/config/controllers.yaml"
        ekf=REPO/"src/scrobot_localization/config/ekf.yaml"
        for source,expected_position_feedback in (
            ("encoder_ticks",True),
            ("rpm",False),
        ):
            pipeline={**DEFAULT_PIPELINE,"wheel_source":source}
            with tempfile.TemporaryDirectory() as td:
                produced=prepare_configurations(
                    DEFAULT_RATES,controllers,ekf,td,pipeline=pipeline
                )
                controller=yaml.safe_load(
                    Path(produced["controller_params"]).read_text()
                )
            self.assertIs(
                controller["diff_drive_controller"]["ros__parameters"]["position_feedback"],
                expected_position_feedback,
            )

    def test_madgwick_feedthrough_is_applied_as_one_group(self):
        controllers=REPO/"src/scrobot_control/config/controllers.yaml"
        ekf=REPO/"src/scrobot_localization/config/ekf.yaml"
        pipeline={
            "nodes":{"wheel":False,"madgwick":True,"heading":False,"magnetometer":True},
            "wheel_fields":[],
            "imu_feedthrough":True,
        }
        with tempfile.TemporaryDirectory() as td:
            produced=prepare_configurations(DEFAULT_RATES,controllers,ekf,td,pipeline=pipeline)
            config=yaml.safe_load(Path(produced["ekf_params"]).read_text())["ekf_filter_node"]["ros__parameters"]
            self.assertFalse(any(config["odom0_config"]))
            self.assertEqual(config["imu0"],"/imu/data")
            self.assertTrue(config["imu0_config"][5])
            self.assertTrue(config["imu0_config"][11])
            self.assertTrue(config["imu0_config"][12])
            self.assertTrue(config["imu0_config"][13])

    def test_published_pipeline_yaml_defaults_and_validation(self):
        published=REPO/"src/scrobot_simulation/config/odometry_calibration.yaml"
        self.assertEqual(load_pipeline(published),validate_pipeline(DEFAULT_PIPELINE))
        valid={
            "nodes":{"wheel":True,"madgwick":True,"heading":False,"magnetometer":True},
            "wheel_fields":["x","y","vy"],
            "imu_feedthrough":False,
        }
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/"calibration.yaml"
            path.write_text(yaml.safe_dump({"schema_version":1,"rates":DEFAULT_RATES,"pipeline":valid}))
            self.assertEqual(load_pipeline(path),validate_pipeline(valid))
        invalid={**valid,"wheel_fields":["x","not-a-field"]}
        self.assertEqual(validate_pipeline(valid)["wheel_source"],"encoder_ticks")
        invalid_source={**valid,"wheel_source":"wheel_speed_guess"}
        with self.assertRaisesRegex(ValueError,"wheel_source"):
            validate_pipeline(invalid_source)
        with self.assertRaises(ValueError):
            validate_pipeline(invalid)
        heading={**valid,"nodes":{**valid["nodes"],"heading":True}}
        with self.assertRaisesRegex(ValueError,"preview-only"):
            validate_pipeline(heading,publishable=True)

    def test_main_sim_consumes_published_estimator_topology(self):
        bringup=(REPO/"src/scrobot_bringup/launch/sim.launch.py").read_text()
        local=(REPO/"src/scrobot_localization/launch/localization.launch.py").read_text()
        lab=(REPO/"src/scrobot_simulation/launch/odometry_lab.launch.py").read_text()
        self.assertIn("load_pipeline(odometry_config)",bringup)
        self.assertIn("'use_madgwick': use_madgwick",bringup)
        self.assertIn("condition=IfCondition(use_madgwick)",local)
        self.assertIn('"use_madgwick": use_madgwick',lab)

    def test_main_sim_only_rate_wiring(self):
        sim=(REPO/"src/scrobot_simulation/launch/simulation.launch.py").read_text()
        bringup=(REPO/"src/scrobot_bringup/launch/sim.launch.py").read_text()
        real=(REPO/"src/scrobot_bringup/launch/robot.launch.py").read_text()
        local=(REPO/"src/scrobot_localization/launch/localization.launch.py").read_text()
        sensors=(REPO/"src/scrobot_simulation/urdf/sensors_gazebo.xacro").read_text()
        self.assertIn("odometry_calibration.yaml",sim)
        self.assertIn("prepare_configurations",sim)
        self.assertIn("generated_odometry['ekf_params']",bringup)
        self.assertIn("ekf_params",local)
        self.assertNotIn("odometry_calibration.yaml",real)
        self.assertNotIn("generated_odometry",real)
        self.assertIn("imu_rate_hz",sensors)
        self.assertIn("magnetometer_rate_hz",sensors)


if __name__=="__main__":
    unittest.main()
