"""Offline Tracker Lab and SMC integration regressions; no ROS installed."""
import copy
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE=Path(__file__).resolve().parents[1]
REPO=HERE.parents[3]
sys.path.insert(0,str(HERE.parent))
from tracking.core import (
  KINDS,CONTROLLERS,defaults,validate,reference,
  cumulative,initial_pose,projection,at_fraction,clamp_wheel_envelope,metrics,wrap,
  TrackingMetrics,integrate_squared_error,downsample_error_series,
  convergence_time)
from tracking.world import write_world
from tracking.configuration import generate,saved_physics
from tracking.service import (TrackingService, choose_tracking_domain, discover_domain_topics,
                              cleanup_owned_session, TRACKER_DOMAIN_CANDIDATES)
from tracking.health import controller_failure,ready_for_tracking
from tracking.physical_limits import (
    WHEEL_RADIUS_M,WHEEL_SEPARATION,WHEEL_MAX_RPM,
    MAX_WHEEL_MPS,MAX_LINEAR_MPS,MAX_ANGULAR_RADPS,
    RPM_WHEEL_MAX_MPS,capabilities,wheel_speeds,
    MAX_WHEEL_ACCEL_MPS2,MAX_LINEAR_ACCEL_MPS2,
    MAX_ANGULAR_ACCEL_RADPS2,WHEEL_FULL_SPEED_TIME_S,
    WheelCommandLimiter,WHEEL_MAX_RPM_PER_S)
from tracking.carrot import circle_carrot,reference as carrot_reference,errors as carrot_errors,surfaces,full_control


def test_four_path_geometries_are_deterministic():
    assert len(KINDS)==4
    lengths={}
    for name in KINDS:
        a=reference(name)
        assert a==reference(name)
        assert len(a)>30
        assert all(math.dist(x,y)>.00001 for x,y in zip(a,a[1:]))
        lengths[name]=cumulative(a)[-1]
    for kind in KINDS:
        pts=reference(kind)
        assert pts[0]==pytest.approx((0.,0.))
        assert max(math.dist(x,y) for x,y in zip(pts,pts[1:]))<=.05+1e-8
    assert reference("straight")[-1]==pytest.approx((8.,0.))
    assert lengths["straight"]==pytest.approx(8,rel=.001)
    # Open 300-degree arc, radius 3 m, measured from origin.
    assert reference("circle")[-1]==pytest.approx(
        (3*math.sin(5*math.pi/3),3*(1-math.cos(5*math.pi/3))),abs=.001)
    assert lengths["circle"]==pytest.approx(3*5*math.pi/3,rel=.001)
    # Python SMC's four exact 90-degree corners, not smoothed arcs.
    assert lengths["right_angles"]==pytest.approx(10.,rel=.001)
    assert reference("right_angles")[-1]==pytest.approx((6.,0.))
    assert reference("curve")[-1]==pytest.approx((8.,0.),abs=.001)


def test_segment_projection_not_nearest_waypoint():
    points=[(0.,0.),(4.,0.),(4.,4.)]
    p=projection(points,2,1)
    assert p["cross_track_m"]==pytest.approx(1.)
    assert p["distance"]==pytest.approx(1.)
    assert p["s"]==pytest.approx(2.)
    p=projection(points,3,2)
    assert p["cross_track_m"]==pytest.approx(1.)
    assert p["s"]==pytest.approx(6.)
    assert wrap(3.5)==pytest.approx(3.5-2*math.pi)


def test_seeded_random_starts_exactly_repeatable():
    cfg=defaults()
    cfg["spawn_mode"]="random"
    p=initial_pose(cfg)
    assert p==initial_pose(copy.deepcopy(cfg))
    cfg["seed"]+=1
    assert p!=initial_pose(cfg)
    cfg["spawn_mode"]="relative"
    cfg["path"]="straight";cfg["progress"]=0;cfg["lateral_m"]=.4
    cfg["heading_deg"]=12
    assert initial_pose(cfg)=={"x":0.,"y":.4,"yaw_deg":12.}


def test_manual_start_and_invalid_inputs():
    cfg=defaults()
    cfg["spawn_mode"]="manual"
    cfg["pose"]={"x":1.2,"y":-.5,"yaw_deg":98.}
    assert validate(cfg)
    assert initial_pose(cfg)==cfg["pose"]
    for field,value in (
        ("path","missing"),("controller","STANLEY"),
        ("spawn_mode","unknown"),("progress",1.1),
        ("seed",-1)):
        invalid=copy.deepcopy(cfg)
        invalid[field]=value
        with pytest.raises(ValueError):validate(invalid)
    for field,value in (("desired_speed_mps",.8),("max_sim_duration_s",0),
                        ("goal_yaw_tolerance_deg",0),("progress_radius_m",3)):
        invalid=copy.deepcopy(cfg)
        invalid["shared"][field]=value
        with pytest.raises(ValueError):validate(invalid)
    invalid=copy.deepcopy(cfg)
    invalid["rpp"]["min_lookahead_dist"]=.7
    with pytest.raises(ValueError,match="lookahead"):validate(invalid)
    invalid=copy.deepcopy(cfg)
    invalid["rpp"]["use_rotate_to_heading"]=1
    with pytest.raises(ValueError,match="checkbox"):validate(invalid)
    cfg["smc_ey_1st"]["phi1"]=0
    with pytest.raises(ValueError):validate(cfg)


def test_wheel_coupling_maintains_curvature():
    v,w=clamp_wheel_envelope(.5,2.)
    assert abs(v)+WHEEL_SEPARATION/2*abs(w)==pytest.approx(MAX_WHEEL_MPS)
    assert w/v==pytest.approx(4.)
    assert clamp_wheel_envelope(.2,.3)==pytest.approx((.2,.3))
    for bad in (float("nan"),float("inf")):
        with pytest.raises(ValueError):clamp_wheel_envelope(bad,1.)


def test_urdf_wheel_geometry_and_100_rpm_speed_envelope():
    values=capabilities()
    assert WHEEL_RADIUS_M==pytest.approx(.05)
    assert WHEEL_SEPARATION==pytest.approx(.42)
    assert WHEEL_MAX_RPM==100.
    assert RPM_WHEEL_MAX_MPS==pytest.approx(
        100*math.pi*.10/60)
    assert MAX_WHEEL_MPS==pytest.approx(100*math.pi*.10/60)
    assert MAX_LINEAR_MPS==pytest.approx(MAX_WHEEL_MPS)
    assert MAX_ANGULAR_RADPS==pytest.approx(
        2*MAX_WHEEL_MPS/WHEEL_SEPARATION)
    assert MAX_ANGULAR_RADPS==pytest.approx(2.4933275,abs=1e-5)
    assert values["wheel_diameter_m"]==pytest.approx(.10)
    assert values["wheel_separation_m"]==pytest.approx(.42)
    assert values["wheel_max_rpm"]==100.

    for v,w in ((.5,0.),(0.,5.),(.40,2.),(-.4,3.),
                (.25,-1.8),(-.1,-5.)):
        vc,wc=clamp_wheel_envelope(v,w)
        left,right=wheel_speeds(vc,wc)
        assert max(abs(left),abs(right))<=MAX_WHEEL_MPS+1e-9
        for wheel in (left,right):
            rpm=abs(wheel)/WHEEL_RADIUS_M*60/(2*math.pi)
            assert rpm<=100+1e-7
        # This limiter scales both requests equally, keeping curvature
        # even when the individual wheel RPM rating is exceeded.
        if abs(v)+WHEEL_SEPARATION/2*abs(w)>MAX_WHEEL_MPS:
            assert vc/v==pytest.approx(wc/w) if v and w else True
    vv,ww=clamp_wheel_envelope(0.,100.)
    assert vv==0.
    assert abs(ww)==pytest.approx(MAX_ANGULAR_RADPS)
    vv,ww=clamp_wheel_envelope(100.,0.)
    assert abs(vv)==pytest.approx(MAX_LINEAR_MPS)
    assert ww==0.


def test_full_speed_in_quarter_second_and_independent_wheel_ramps():
    assert WHEEL_FULL_SPEED_TIME_S==pytest.approx(.25)
    assert WHEEL_MAX_RPM_PER_S==pytest.approx(400.)
    assert MAX_WHEEL_ACCEL_MPS2==pytest.approx(
        MAX_WHEEL_MPS/WHEEL_FULL_SPEED_TIME_S)
    assert MAX_LINEAR_ACCEL_MPS2==pytest.approx(2.0943951,abs=1e-6)
    assert MAX_ANGULAR_ACCEL_RADPS2==pytest.approx(9.9733100,abs=1e-6)
    motor=WheelCommandLimiter()
    v,w=motor.step(MAX_LINEAR_MPS,0,0.)
    assert (v,w)==(0.,0.)
    last=wheel_speeds(v,w)
    for n in range(1,26):
        t=n*.01
        v,w=motor.step(MAX_LINEAR_MPS,0,t)
        wheels=wheel_speeds(v,w)
        assert all(abs(x)<=MAX_WHEEL_MPS+1e-9 for x in wheels)
        assert all(abs(x-y)<=MAX_WHEEL_ACCEL_MPS2*.01+1e-9
                   for x,y in zip(wheels,last))
        last=wheels
    assert v==pytest.approx(MAX_LINEAR_MPS,abs=1e-8)
    assert w==pytest.approx(0)


def test_coupled_wheel_acceleration_with_turn_and_reversal():
    limiter=WheelCommandLimiter()
    limiter.step(0.,0.,0.)
    last=(0.,0.)
    for tick in range(1,111):
        t=tick*.01
        if tick<25:
            requested=(.48,2.2)
        elif tick<50:
            requested=(-.50,-2.3)
        elif tick<75:
            requested=(0.,MAX_ANGULAR_RADPS*3)
        else:
            requested=(0.,0.)
        v,w=limiter.step(*requested,t)
        wheels=wheel_speeds(v,w)
        assert max(map(abs,wheels))<=MAX_WHEEL_MPS+1e-8
        assert all(abs(a-b)<=MAX_WHEEL_ACCEL_MPS2*.01+1e-8
                   for a,b in zip(wheels,last))
        assert abs(v)+WHEEL_SEPARATION/2*abs(w)<=MAX_WHEEL_MPS+1e-8
        last=wheels
    limiter.reset()
    assert limiter.step(.4,1.,0.)==(0.,0.)


def test_controller_acceleration_knobs_must_respect_motor_rating():
    config=defaults()
    invalid=copy.deepcopy(config)
    invalid["rpp"]["max_angular_accel"]=MAX_ANGULAR_ACCEL_RADPS2+.001
    with pytest.raises(ValueError,match="Invalid"):
        validate(invalid)
    # SMC limits are derived from physical wheel capabilities; old saved
    # overrides are migrated rather than accepted as independent controls.
    for name in ("smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"):
        old=copy.deepcopy(config)
        old[name].update({"max_angular_cmd":999.,
                          "max_linear_accel":999.,
                          "max_angular_accel":999.})
        normalized=validate(old)
        assert normalized[name]["max_angular_cmd"]==pytest.approx(MAX_ANGULAR_RADPS)
        assert normalized[name]["max_linear_accel"]==pytest.approx(MAX_LINEAR_ACCEL_MPS2)
        assert normalized[name]["max_angular_accel"]==pytest.approx(MAX_ANGULAR_ACCEL_RADPS2)
    config["rpp"]["max_angular_accel"]=MAX_ANGULAR_ACCEL_RADPS2
    config["smc_ey_1st"]["max_linear_accel"]=MAX_LINEAR_ACCEL_MPS2
    config["smc_ey_1st"]["max_angular_accel"]=MAX_ANGULAR_ACCEL_RADPS2
    assert validate(config)



def test_smc_boundary_speed_and_diagnostic_lifecycle_guard(tmp_path):
    cfg=defaults()
    cfg["shared"]["desired_speed_mps"]=MAX_LINEAR_MPS
    generated=generate(validate(cfg),tmp_path)
    params=yaml.safe_load(Path(generated["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]
    for mode in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert params[mode]["linear_speed"]==pytest.approx(MAX_LINEAR_MPS)
        assert params[mode]["max_angular_cmd"]==pytest.approx(MAX_ANGULAR_RADPS)
        assert params[mode]["max_linear_accel"]==pytest.approx(MAX_LINEAR_ACCEL_MPS2)
        assert params[mode]["max_angular_accel"]==pytest.approx(
            MAX_ANGULAR_ACCEL_RADPS2)
    source=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert "vr_nominal_>wheel_max_mps_+kEps" in source
    assert "vr_nominal_=std::min(vr_nominal_,wheel_max_mps_)" in source
    assert "Invalid full SMC tuning parameter " in source
    assert 'require_positive("linear_speed",vr_nominal_)' in source


def test_tracker_motor_response_is_clamped_after_first_order_filter():
    simulator=(REPO/"src/scrobot_simulation/scripts/sim_motor_response.py").read_text()
    router=(HERE/"command_router.py").read_text()
    launch=(HERE/"launch/tracking.launch.py").read_text()
    service=(HERE/"service.py").read_text()
    assert 'self.declare_parameter("max_wheel_rpm", MAX_RPM)' in simulator
    assert 'self.declare_parameter("max_wheel_accel_rpmps", 0.0)' in simulator
    assert 'bound_wheel_rpm(' in simulator
    assert 'self.max_wheel_rpm,self.max_wheel_accel_rpmps)' in simulator
    assert "SIM_COMMAND_PERIOD_S=0.01" in router
    assert "COMMAND_STALE_AFTER_SIM_S=0.25" in router
    assert "self.get_clock().now().nanoseconds" in router
    assert 'v,omega=self.limiter.step(v,omega,sim_t)' in router
    assert 'max_wheel_rpm' in launch and 'max_wheel_accel_rpmps' in launch
    assert '"motor_max_rpm:="+str(capabilities()["wheel_max_rpm"])' in service
    assert '"motor_accel_rpmps:="+str(capabilities()["wheel_max_rpm_per_s"])' in service


def test_filtered_motor_output_is_bounded_even_with_110_percent_gain():
    # Import the pure response helper without requiring a ROS runtime.
    import runpy
    ns=runpy.run_path(str(
        REPO/"src/scrobot_simulation/scripts/sim_motor_response.py"))
    bound=ns["bound_wheel_rpm"]
    previous=0.
    for n in range(25):
        # A fast first-order filter and gain>1 can otherwise jump instantly
        # to an RPM above the motor's rating.
        command=110.0
        next_value=bound(previous,command,.01,100.,400.)
        assert abs(next_value-previous)<=4.+1e-9
        assert abs(next_value)<=100.+1e-9
        previous=next_value
    assert previous==pytest.approx(100.)
    assert bound(100.,-110.,.01,100.,400.)==pytest.approx(96.)
    assert bound(96.,-110.,.01,100.,400.)==pytest.approx(92.)
    assert bound(0.,110.,.01,95.,0.)==pytest.approx(95.)
    with pytest.raises(ValueError):
        bound(0.,float("nan"),.01,100.,400.)


def test_tracker_velocity_tuning_never_exceeds_mechanical_rating():
    cfg=defaults()
    for path,value in (
        (("shared","desired_speed_mps"),MAX_LINEAR_MPS+.001),
        (("rpp","rotate_to_heading_angular_vel"),MAX_ANGULAR_RADPS+.001),
    ):
        bad=copy.deepcopy(cfg)
        bad[path[0]][path[1]]=value
        with pytest.raises(ValueError):
            validate(bad)
    cfg["rpp"]["rotate_to_heading_angular_vel"]=MAX_ANGULAR_RADPS
    cfg["smc_ey_1st"]["max_angular_cmd"]=MAX_ANGULAR_RADPS
    cfg["smc_ex_1st"]["max_angular_cmd"]=MAX_ANGULAR_RADPS
    cfg["shared"]["desired_speed_mps"]=MAX_LINEAR_MPS
    assert validate(cfg)


def test_generated_diff_drive_limits_agree_with_tracker_physical_envelope(tmp_path):
    baseline=REPO/"src/scrobot_control/config/controllers.yaml"
    original=baseline.read_text()
    produced=generate(defaults(),tmp_path)
    doc=yaml.safe_load(Path(produced["controller_params"]).read_text())
    diff=doc["diff_drive_controller"]["ros__parameters"]
    assert diff["linear.x.max_velocity"]==pytest.approx(MAX_LINEAR_MPS)
    assert diff["linear.x.min_velocity"]==pytest.approx(-MAX_LINEAR_MPS)
    assert diff["angular.z.max_velocity"]==pytest.approx(MAX_ANGULAR_RADPS)
    assert diff["angular.z.min_velocity"]==pytest.approx(-MAX_ANGULAR_RADPS)
    # The real robot/production YAML remains unchanged.
    assert baseline.read_text()==original
    prod=yaml.safe_load(original)["diff_drive_controller"]["ros__parameters"]
    assert prod["linear.x.max_velocity"]==.50
    assert prod["angular.z.max_velocity"]==2.30
    assert "tracking_physical_controllers.yaml" in produced["controller_params"]


def test_ground_truth_time_weighted_rmse():
    path=[(0.,0.),(4.,0.)]
    good=[{"t":i*.1,"x":i*.1,"y":.2,"yaw":0.,
           "v":.2,"w":0.} for i in range(30)]
    data=metrics(good,path)
    assert data["valid"]
    assert data["cross_track_rmse_m"]==pytest.approx(.2)
    assert data["heading_rmse_deg"]==pytest.approx(0)
    assert data["max_abs_cross_track_m"]==pytest.approx(.2)
    assert data["wheel_envelope_violations"]==0
    assert data["duration_sim_s"]==pytest.approx(2.9)
    assert len(data["series"])==30


def test_rmse_is_trapezoid_on_exact_same_signed_samples_as_plot():
    points=[(0.,0.),(5.,0.)]
    samples=[
        {"t":0.,"x":1.,"y":0.,"yaw":0.,"v":0.,"w":0.},
        {"t":.05,"x":1.,"y":.4,"yaw":0.,"v":0.,"w":0.},
        {"t":.2,"x":1.,"y":.2,"yaw":0.,"v":0.,"w":0.},
    ]
    # e^2 trapezoids: .05*(0+.16)/2 + .15*(.16+.04)/2 = .019
    expected=math.sqrt(.019/.2)
    m=metrics(samples,points)
    assert m["duration_sim_s"]==pytest.approx(.2)
    assert m["cross_track_rmse_m"]==pytest.approx(expected,abs=.000006)
    assert m["rmse_method"]=="sim_time_trapezoid_e_squared_v2"
    assert [p["error_m"] for p in m["series"]]==pytest.approx([0.,.4,.2])
    integral=integrate_squared_error(m["series"])
    assert integral["rmse_m"]==pytest.approx(expected)
    incremental=TrackingMetrics(points)
    for sample in samples:
        incremental.add(sample)
    assert incremental.report()==m
    assert incremental.report(include_series=False)["cross_track_rmse_m"]==(
        m["cross_track_rmse_m"])


def test_live_cumulative_rmse_and_extrema_preserving_plot_decimation():
    points=[(0.,0.),(8.,0.)]
    analyzer=TrackingMetrics(points)
    for n in range(2401):
        # Deliberate one-frame spike that stride[::5] used to lose.
        error=1.3 if n==1702 else .09
        analyzer.add({"t":n*.01,"x":1.,"y":error,
                      "yaw":0.,"v":0.,"w":0.})
    full=analyzer.report(include_series=False)
    assert full["samples"]==2401
    assert full["duration_sim_s"]==pytest.approx(24.)
    assert len(analyzer.series)==2401
    visual=downsample_error_series(analyzer.series,600)
    assert len(visual)<=600
    assert visual[0]==analyzer.series[0]
    assert visual[-1]==analyzer.series[-1]
    assert max(p["error_m"] for p in visual)==pytest.approx(1.3)
    assert full["max_abs_cross_track_m"]==pytest.approx(1.3)
    # |e| display must also retain narrow dips to zero even when a
    # min/max-signed decimator would otherwise lose them.
    zigzag=[{"sim_s":n*.01,"error_m":(-1.,0.,1.)[n%3]}
            for n in range(2401)]
    down=downsample_error_series(zigzag,600)
    assert len(down)<=600
    assert any(p["error_m"]==0. for p in down)
    assert min(p["error_m"] for p in down)==-1.
    assert max(p["error_m"] for p in down)==1.
    assert full["cross_track_rmse_m"]==pytest.approx(
        integrate_squared_error(analyzer.series)["rmse_m"],abs=.00001)


def test_missing_ground_truth_gaps_are_declared_and_not_integrated():
    points=[(0.,0.),(4.,0.)]
    samples=[
        {"t":0.,"x":0.,"y":.3,"yaw":0.},
        {"t":.1,"x":0.,"y":.3,"yaw":0.},
        {"t":2.,"x":0.,"y":2.,"yaw":0.},
        {"t":2.1,"x":0.,"y":2.,"yaw":0.},
    ]
    m=metrics(samples,points)
    assert m["excluded_gt_gaps"]==1
    assert m["duration_sim_s"]==pytest.approx(.2)
    assert m["elapsed_sim_s"]==pytest.approx(2.1)
    assert m["cross_track_rmse_m"]==pytest.approx(
        math.sqrt((.3**2+2.**2)/2),abs=.00001)
    assert integrate_squared_error(m["series"])["duration_sim_s"]==pytest.approx(.2)


def test_saved_full_run_rmse_ise_and_settling_compare_independent_durations(tmp_path):
    service=TrackingService(run_root=tmp_path)
    base=[(0.,0.),(8.,0.)]
    runs=[
        ("20261120_120000_tracking_abcde","RPP",12.,lambda t:1. if t<=1 else 0.),
        ("20261120_120001_tracking_abcde","SMC_1S",2.,lambda t:.4),
    ]
    for name,controller,duration,e_func in runs:
        folder=tmp_path/name
        folder.mkdir()
        samples=[]
        for i in range(int(duration*10)+1):
            t=i*.1
            samples.append({"t":t,"x":1.,"y":e_func(t),
                            "yaw":0.,"v":0.,"w":0.})
        m=metrics(samples,base)
        full=m.pop("series")
        original=m["cross_track_rmse_m"]
        checked=integrate_squared_error(full)
        assert original==pytest.approx(checked["rmse_m"],abs=.00001)
        m.update({"plot_full_resolution":True,"plot_rmse_verified":True})
        (folder/"series.json").write_text(json.dumps(full))
        (folder/"summary.json").write_text(json.dumps({
            "path":"straight","controller":controller,"status":"success",
            "start_pose":{"x":1.,"y":0.,"yaw_deg":0.},
            "requested_speed_mps":.4,"results":m
        }))
    names=[v[0] for v in runs]
    comparison=service.history_comparison(names)
    assert comparison["same_path"]
    assert comparison["same_start_pose"]
    assert comparison["same_reference_speed"]
    assert comparison["all_full_resolution"]
    assert comparison["method"]=="full_run_sim_time_trapezoidal_ise"
    values={r["name"]:r for r in comparison["runs"]}
    rpp=values[names[0]]
    smc=values[names[1]]
    # Full RPP error is diluted by long straight/near-zero settling time.
    assert rpp["summary_rmse_m"]<smc["summary_rmse_m"]
    # Full-run RMSE preserves the original ordering; ISE reflects total cost.
    assert rpp["rmse_m"]<smc["rmse_m"]
    assert rpp["ise_m2_s"]>smc["ise_m2_s"]
    assert rpp["observed_duration_sim_s"]==pytest.approx(12.)
    assert smc["observed_duration_sim_s"]==pytest.approx(2.)
    trace=service.history_trace(names[0])
    assert trace["source_samples"]==121
    assert trace["full_resolution"] is True
    assert trace["rmse_plot_verified"] is True
    assert trace["points"][0]["e"]==1.
    assert trace["points"][-1]["t"]==pytest.approx(12.)
    single=service.history_comparison([names[0]],tolerance_m=.05)
    assert single["runs"][0]["observed_duration_sim_s"]==pytest.approx(12.)
    assert len(single["runs"])==1
    with pytest.raises(ValueError,match="Select between"):
        service.history_comparison([])
    with pytest.raises(ValueError,match="duplicate"):
        service.history_comparison([names[0],names[0]])
    with pytest.raises(ValueError,match="Invalid experiment ID"):
        service.history_comparison([names[0],"../etc/passwd"])


def test_convergence_slider_interpolates_entry_and_requires_settling():
    def dense(keyframes):
        """100 ms simulated ground-truth observations across keyframes."""
        result=[]
        for tick in range(int(keyframes[-1][0]*10)+1):
            t=round(tick*.1,6)
            for (start,e0),(end,e1) in zip(keyframes,keyframes[1:]):
                if start<=t<=end:
                    result.append({
                        "sim_s":t,
                        "error_m":e0+(e1-e0)*(t-start)/(end-start),
                    })
                    break
        return result
    samples=dense([(0.,.5),(1.,.2),(2.,.02),(3.,.01),(4.,0.)])
    assert convergence_time(samples,.05)==pytest.approx(1.83333,abs=.00002)
    assert convergence_time(samples,.10)==pytest.approx(1.55556,abs=.00002)
    assert convergence_time(samples,.01)==pytest.approx(3.,abs=.00002)
    assert convergence_time(samples,.05,cutoff=2.2) is None
    assert convergence_time(samples,.05,cutoff=3.)==pytest.approx(
        1.83333,abs=.00002)
    # Crossing the line at the last sample cannot count as settling.
    assert convergence_time(samples[:3],.05) is None
    # If it exits the tolerance again, the *last sustained entry* counts.
    with_excursion=dense([
        (0.,.5),(1.,.2),(2.,.02),(3.,.3),(3.5,0.),
        (4.,0.)
    ])
    assert convergence_time(with_excursion,.05) is None
    with_excursion=dense([
        (0.,.5),(1.,.2),(2.,.02),(3.,.3),(3.5,0.),
        (4.,0.),(4.6,0.)
    ])
    assert convergence_time(with_excursion,.05)==pytest.approx(
        3.41667,abs=.00002)
    assert convergence_time([
        {"sim_s":0.,"error_m":0.},
        {"sim_s":.5,"error_m":0.},
        {"sim_s":1.5,"error_m":0.},
        {"sim_s":2.5,"error_m":0.},
        {"sim_s":3.,"error_m":0.},
    ],.05) is None  # sample gaps >= 0.6 reset settling
    for threshold in (0.,-.1,.5001,float("nan")):
        with pytest.raises(ValueError,match="tolerance"):
            convergence_time(samples,threshold)


def test_three_metrics_same_run_and_tolerance_changes_only_convergence(tmp_path):
    service=TrackingService(run_root=tmp_path)
    first="20261120_123400_tracking_ab123"
    second="20261120_123401_tracking_cd456"
    for name,offset,duration in [(first,.3,5.),(second,.15,4.)]:
        folder=tmp_path/name
        folder.mkdir()
        signed=[{"sim_s":i*.1,
                 "error_m":offset if i*.1<1 else .02}
                for i in range(int(duration*10)+1)]
        (folder/"series.json").write_text(json.dumps(signed))
        (folder/"summary.json").write_text(json.dumps({
            "controller":"RPP" if name==first else "SMC_2S",
            "path":"straight","start_pose":{"x":0,"y":0,"yaw_deg":0},
            "requested_speed_mps":.4,"results":{
                "cross_track_rmse_m":.23 if name==first else .11,
                "plot_full_resolution":True,
            }
        }))
    strict=service.history_comparison([first,second],.01)
    loose=service.history_comparison([first,second],.05)
    assert strict["convergence_tolerance_m"]==.01
    assert strict["minimum_settle_sim_s"]==1.
    assert [r["observed_duration_sim_s"] for r in strict["runs"]]==pytest.approx([5.,4.])
    assert all(r["convergence_sim_s"] is None for r in strict["runs"])
    assert all(r["convergence_sim_s"] is not None for r in loose["runs"])
    for strict_run,loose_run in zip(strict["runs"],loose["runs"]):
        assert strict_run["summary_rmse_m"]==loose_run["summary_rmse_m"]
        assert strict_run["rmse_m"]==loose_run["rmse_m"]
        assert loose_run["convergence_sim_s"]==pytest.approx(.99,abs=.02)
    solo=service.history_comparison([first],.05)
    assert solo["runs"][0]["observed_duration_sim_s"]==pytest.approx(5.)
    with pytest.raises(ValueError,match="tolerance"):
        service.history_comparison([first,second],.6)


def test_shared_xy_goal_tolerance_controls_comparison_settling():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert 'id="convergence-tolerance"' not in html
    assert 'id="convergence-value"' not in html
    assert 'id="goal-xy"' in html
    assert "num('goal-xy')" in app
    assert "$('goal-xy').addEventListener('change'" in app
    assert "column('Cross-track',3,1)" in app
    assert "column('Heading',3,1)" in app
    assert "column('Total (s)',1,2)" in app
    assert "ISE (m²·s)" in app
    assert "'Settle (s)'" in app
    assert 'settling_sim_s' in app
    assert "tolerance_m=" in app
    assert "if(!skipComparison)refreshCommonComparison();" in app
    # The current comparison requests a tolerance-specific backend summary,
    # and the chart overlay uses the shared XY tolerance directly.
    assert "const tolerance=num('goal-xy');" in app
    assert "'&tolerance_m='+encodeURIComponent(tolerance.toFixed(2))" in app
    assert "const band=sharedErrorTolerance(key)" in app
    assert "convergence_time" in (HERE/"core.py").read_text()
    assert "float(tolerance[0])" in server
    assert ".comparison-summary" in css
    assert ".comparison-table" in css


def test_rmse_plots_and_results_use_one_accumulator_not_rolling_window():
    runner=(HERE/"runner.py").read_text()
    app=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert "self.tracking_metrics=TrackingMetrics(self.points)" in runner
    assert "data=self.tracking_metrics.report(include_series=False)" in runner
    assert "series=self.tracking_metrics.series" in runner
    assert "downsample_error_series(self.tracking_metrics.series,600)" in runner
    assert "metrics(self.samples[-250:]" not in runner
    assert 'self.output["status"]="dispatching"' in runner
    assert 'self.output["status"]="running"' in runner
    assert runner.index('if handle is None:')<runner.index(
        'self.output["follow_path_start_sim_s"]=self.clock()')
    assert 'if stamp<self.output.get("start_sim_s",stamp):return' in runner
    assert "plot_series_rmse_m" in runner
    assert 'id="plot-ex"' in html
    assert 'id="plot-ey"' in html
    assert 'id="plot-etheta"' in html
    assert 'id="plot-absolute"' not in html
    assert 'id="common-rmse"' in html
    assert "renderErrorOverlays();" in app
    assert "'/history/comparison?'+query" in app
    assert '"/api/tracker/history/comparison"' in server



def test_batch_group_metadata_survives_saved_history_reload(tmp_path):
    service=TrackingService(run_root=tmp_path)
    examples=[
        ("20261207_093100_tracking_a1b2c","SMC_1S","A","straight"),
        ("20261207_093101_tracking_a1b2d","SMC_EX_1ST","A","straight"),
        ("20261207_093102_tracking_a1b2e","RPP","B","curve"),
    ]
    for name,controller,pose,path in examples:
        folder=tmp_path/name
        folder.mkdir()
        (folder/"summary.json").write_text(json.dumps({
            "controller":controller,"path":path,"status":"success",
            "start_pose":{"x":0.,"y":0.,"yaw_deg":0.},
        }))
        (folder/"batch_group.json").write_text(json.dumps({
            "id":"batch_abc123","pose":pose,"path":path,
        }))
    history=service.history()
    assert len(history)==3
    assert all(row["batch"]["id"]=="batch_abc123" for row in history)
    a=[r for r in history if r["batch"]["pose"]=="A"]
    assert len(a)==2
    assert {r["summary"]["controller"] for r in a}=={"SMC_1S","SMC_EX_1ST"}
    # No result data or legacy telemetry is invented by the history listing.
    assert all(r["has_trace"] is False for r in history)

def test_concise_controller_path_pose_run_ids_keep_legacy_compatibility(tmp_path):
    from tracking.service import RUN_PATTERN
    service=TrackingService(run_root=tmp_path)
    cases=[
        ("RPP","straight","M","rpp-str-M-"),
        ("SMC_EY_1ST","circle","A","ey1-arc-A-"),
        ("SMC_EY_2ND","circle","A","ey2-arc-A-"),
        ("SMC_EX_1ST","right_angles","B","sx1-rect-B-"),
        ("SMC_EX_2ND","curve","Current","sx2-sine-M-"),
    ]
    for controller,path,pose,prefix in cases:
        config={"controller":controller,"path":path}
        name=service._run_id(config,{"pose":pose})
        assert name.startswith(prefix)
        assert RUN_PATTERN.fullmatch(name)
        folder=tmp_path/name
        folder.mkdir()
        (folder/"summary.json").write_text(json.dumps({
            "controller":controller,"path":path,
            "start_pose":{"x":0.,"y":0.,"yaw_deg":0.},
        }))
        assert service._safe_folder(name)==folder
    old="20261118_113400_tracking_ab123"
    assert RUN_PATTERN.fullmatch(old)
    for malicious in ("../../etc/passwd","rpp-str-A-200000000000-../../",
                      "rpp-str-A-1234-abcde"):
        assert not RUN_PATTERN.fullmatch(malicious)
    assert len(service.history())==len(cases)


def test_batch_matrix_multirun_analysis_and_production_publish_sources():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    service=(HERE/"service.py").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert html.count('class="tracker-view"')==4
    assert 'data-view="experiments"' in html
    assert 'data-view="run"' not in html
    assert 'data-view="inspect"' not in html
    assert 'data-view="compare"' not in html
    assert 'Ground-truth tracking metrics' not in html
    for key in ("batch-matrix-body","batch-progress",
                "trajectory-run-list","trajectory-run-count",
                "plot-cross-track","plot-ex","plot-ey","plot-etheta",
                "analysis-ex","analysis-ey","analysis-etheta",
                "analysis-surfaces","analysis-singularity",
                "analysis-rates","analysis-linear-velocity",
                "analysis-angular-velocity","analysis-velocity-label",
                "publish-controller","publish-main"):
        assert 'id="'+key+'"' in html
    assert html.count('class="controller-run-check"')==5
    assert "Controllers to include in batch" not in html
    assert 'id="batch-group-browser"' in html
    assert 'id="convergence-tolerance"' not in html
    assert 'id="phase-ey"' not in html
    assert "renderBatchGroups(rows)" in app
    assert 'cfg.__batch={id:batchId,pose:item.pose,path:item.path};' in app
    assert '"batch_group.json"' in service
    assert '.setup-grid{\n  display:grid;grid-template-columns:minmax(0,65fr) minmax(0,35fr);' in css
    for key in ("perf-rtf","perf-cpu","perf-ram","perf-clock"):
        assert 'id="'+key+'"' in html
    assert '<details class="panel run-diagnostics"><summary>Diagnostics</summary>' in html
    assert "class=\"tracker-view\" data-view=\"analysis\"" in html
    assert "grid-template-columns:repeat(5,minmax(0,1fr))" in css
    assert ".experiment-error-grid svg text" not in css
    assert "const planned=entries.flatMap" in app
    assert "async function runBatch()" in app
    assert "function renderTrajectoryRunList()" in app
    assert "async function inspectBatchGroup(key)" in app
    assert "const selectedData=selected.map(id=>timelineOverlays.get(id));" in app
    assert "marker:{color,size:[isFocus?10:8,0]}" in app
    assert 'id="timeline-run-checks"' not in html
    assert 'id="timeline-run"' not in html
    assert 'id="run"' in html
    assert 'id="batch-start"' not in html
    assert 'id="batch-stop"' not in html
    assert "$('run').onclick=launchBatch;" in app
    assert "if(batchRunning)batchCancel=true;" in app
    assert 'minmax(0,1fr) minmax(0,3fr)' in css
    assert '#timeline-map .tick-label{font-size:4.166667px' in css
    assert "function renderErrorOverlays()" in app
    assert "function renderSingleRunSeries()" in app
    assert "def publish_controller(self,body):" in service
    assert "backup.write_text(original)" in service
    assert '"/api/tracker/publish"' in server
    assert 'name_+".smc_variant"' in cpp
    config_source=(HERE/"configuration.py").read_text()
    assert "base_follow.get(\"plugin\")==rpp_plugin" in config_source
    assert 'else {"plugin":rpp_plugin}' in config_source
    assert 'self.config["controller"]!="RPP"' in (HERE/"runner.py").read_text()
    assert 'common_end_sim_s' not in service


def test_heading_metrics_progress_checker_and_saved_batch_deletion(tmp_path):
    cfg=defaults()
    cfg["controller"]="SMC_EX_2ND"
    cfg["heading_smc"]["initial_enabled"]=True
    cfg["heading_smc"]["terminal_enabled"]=True
    generated=generate(validate(cfg),tmp_path/"profile")
    params=yaml.safe_load(Path(generated["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]
    assert params["progress_checker"]["plugin"]=="nav2_controller::PoseProgressChecker"
    assert params["progress_checker"]["required_movement_angle"]==pytest.approx(.12)
    assert params["progress_checker"]["movement_time_allowance"]==pytest.approx(
        cfg["shared"]["progress_timeout_sim_s"])
    cfg["controller"]="RPP"
    rpp=generate(validate(cfg),tmp_path/"rpp")
    rpp_params=yaml.safe_load(Path(rpp["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]
    assert rpp_params["progress_checker"]["plugin"]=="nav2_controller::SimpleProgressChecker"

    service=TrackingService(run_root=tmp_path/"results")
    service.root.mkdir(parents=True,exist_ok=True)
    batch_id="batch_heading_test"
    for idx,group in enumerate((batch_id,batch_id,"batch_other")):
        folder=service.root/(
            f"sy1-str-A-26120709300{idx}-abcd")
        folder.mkdir()
        (folder/"summary.json").write_text(json.dumps({
            "controller":"SMC_1S","path":"straight","status":"success",
            "start_pose":{"x":0.,"y":0.,"yaw_deg":20.},
            "total_duration_sim_s":4.0,
            "phases":{"initial_heading":{"duration_sim_s":.5},
                      "terminal_heading":{"duration_sim_s":.5}},
            "follow_path_duration_sim_s":3.,
        }))
        (folder/"batch_group.json").write_text(json.dumps({
            "id":group,"pose":"A","path":"straight",
        }))
        (folder/"config_snapshot.json").write_text(json.dumps({
            "shared":{"goal_yaw_tolerance_deg":5.},
        }))
        (folder/"series.json").write_text(json.dumps([
            {"sim_s":round(t*.1,6),
             "error_m":max(0.,.2-.01*t),
             "heading_error_deg":max(0.,20.-t)}
            for t in range(31)
        ]))
    names=[item["name"] for item in service.history()]
    comp=service.history_comparison(names,tolerance_m=.12)
    run=comp["runs"][0]
    assert run["rmse_m"] is not None
    saved=service._full_error_series(
        service._safe_folder(names[0]))
    expected=integrate_squared_error([
        (p["sim_s"],math.radians(p["heading_error_deg"]))
        for p in saved])
    assert run["heading_rmse_deg"]==pytest.approx(
        math.degrees(expected["rmse_m"]),abs=.0001)
    assert run["heading_ise_rad2_s"]==pytest.approx(
        expected["ise_m2_s"],abs=.000001)
    assert run["heading_settling_sim_s"]==pytest.approx(1.5)
    assert run["duration_sim_s"]==pytest.approx(4.)
    assert run["initial_heading_sim_s"]==pytest.approx(.5)
    assert run["terminal_heading_sim_s"]==pytest.approx(.5)
    assert run["follow_path_sim_s"]==pytest.approx(3.)
    assert run["initial_pose_label"]=="A"
    with pytest.raises(ValueError,match="Confirm"):
        service.delete_batch({"batch_id":batch_id})
    deleted=service.delete_batch({"batch_id":batch_id,"confirm":True})
    assert deleted["deleted"]==2
    assert deleted["batch_id"]==batch_id
    assert len(service.history())==1
    with pytest.raises(FileNotFoundError,match="Batch"):
        service.delete_batch({"batch_id":batch_id,"confirm":True})
    assert service.history()[0]["batch"]["id"]=="batch_other"


def test_saved_runs_manager_is_the_only_saved_run_action_surface():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert 'id="saved-batch-list"' in html
    assert 'id="saved-runs-manager"' in html
    assert 'id="history-body"' not in html
    for value in ('id="plot-legend"','id="clear-plot"',
                  'class="plot-checkbox"','>Inspect</button>'):
        assert value not in html
    assert "renderSavedRunsManager(rows)" in app
    analysis_section=html.split('<section class="tracker-view" data-view="analysis" hidden>',1)[1].split('</section>',1)[0]
    assert 'id="saved-runs-manager" open' in analysis_section
    assert html.count('id="saved-runs-manager"')==1
    assert 'id="analysis-run"' not in html
    assert "analysis-run" not in app
    assert "select.onclick=()=>loadAnalysis(row.name)" in app
    assert "select.disabled=!row.has_timeline" in app
    assert "if(generation!==analysisSeq)return;" in app
    assert "expanded.has(batch.id)" in app
    assert "line:{color,width:1.2}" in app
    assert "line:{color,width:isFocus?1.55:1.15}" in app
    assert "evictSavedRun(name)" in app
    assert "'/history/delete_batch'" in app
    assert '"/api/tracker/history/delete_batch"' in server

def test_lightweight_world_copies_contact_geometry(tmp_path):
    world=write_world(tmp_path/"world.sdf",.25)
    root=ET.parse(world).getroot()
    dom=root.find("world")
    assert dom.get("name")=="tracking_world"
    assert dom.findtext("physics/max_step_size")=="0.001"
    assert dom.findtext("physics/real_time_factor")=="0.250"
    assert dom.find("model[@name='court_floor']") is None
    assert dom.find("plugin[@name='gz::sim::systems::Sensors']") is None
    floor=dom.find("model[@name='tracking_floor']/link/collision")
    assert floor.findtext("geometry/box/size")=="30 30 0.0200"
    assert floor.findtext("surface/friction/ode/mu")=="1.0"
    assert "shuttle" not in world.read_text().lower()


def test_tracker_params_preserve_real_controller_and_physics(tmp_path):
    settings=defaults()
    data=generate(settings,tmp_path)
    params=yaml.safe_load(Path(data["nav2_params"]).read_text())
    cs=params["controller_server"]["ros__parameters"]
    active=("RPP","SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND")
    assert cs["controller_plugins"]==list(active)
    assert "SMC_2S" not in cs
    assert cs["controller_frequency"]==25.0
    assert cs["RPP"]["plugin"]=="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    for mode in active[1:]:
        assert cs[mode]["plugin"]=="scrobot_tracker_controller::SMCController"
        assert cs[mode]["linear_speed"]==.4
        assert cs[mode]["lookahead_radius_m"]==.6
        assert cs[mode]["wheel_radius_m"]==WHEEL_RADIUS_M
        assert cs[mode]["wheel_separation_m"]==WHEEL_SEPARATION
        assert cs[mode]["wheel_max_rpm"]==100.0
        assert cs[mode]["rated_wheel_max_mps"]==pytest.approx(MAX_WHEEL_MPS)
    assert cs["SMC_EY_2ND"]["c_y"]==1.0
    assert cs["SMC_EY_2ND"]["k_d"]==1.8
    assert cs["SMC_EX_1ST"]["lam"]==2.0
    assert cs["SMC_EX_2ND"]["c_x"]==1.0
    assert cs["SMC_EX_2ND"]["k_d"]==1.8
    local=params["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["plugins"]==["obstacle_layer","inflation_layer"]
    assert local["obstacle_layer"]["observation_sources"]==""
    assert "depth_scan" not in local["obstacle_layer"]
    assert local["global_frame"]=="odom"
    assert Path(data["controller_params"]).exists()
    motor=data["inputs"]["mobility"]["motor"]
    assert motor["model"] in ("baseline","first_order")
    assert 0.005<=motor["tau_left"]<=.5
    assert 0.005<=motor["tau_right"]<=.5
    physics=data["inputs"]["mobility"]["physics"]
    assert "drive_contact_mu" in physics
    assert "caster_contact_mu" in physics
    assert "wheel_collision_width" in physics


def test_integer_form_inputs_serialize_as_ros_double_params(tmp_path):
    """Regression: JS Number('1.0') -> JSON 1 must not crash Nav2 RPP."""
    cfg=defaults()
    cfg["controller"]="SMC"
    cfg["rpp"].update({
        "max_angular_accel":1,
        "lookahead_time":1,
        "regulated_linear_scaling_min_radius":1,
        "rotate_to_heading_angular_vel":2,
    })
    # Also exercise integer-valued SMC/Shared fields.
    cfg["smc_ey_1st"]["lam"]=1
    cfg["shared"]["progress_timeout_sim_s"]=25
    generated=generate(cfg,tmp_path)
    raw=Path(generated["nav2_params"]).read_text()
    nav=yaml.safe_load(raw)["controller_server"]["ros__parameters"]
    rpp=nav["RPP"]
    assert "max_angular_accel: 1.0" in raw
    for name,value in cfg["rpp"].items():
        if value is None:
            assert name not in rpp
        elif type(value) is bool:
            assert type(rpp[name]) is bool
        else:
            assert type(rpp[name]) is float, name
    for mode in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        for key,value in nav[mode].items():
            if type(value) in (int,float):
                assert type(value) is float, (mode,key)
            if key=="use_saturation":
                assert type(value) is bool
    assert type(nav["progress_checker"]["movement_time_allowance"]) is float
    assert type(nav["goal_checker"]["yaw_goal_tolerance"]) is float



def test_heading_smc_config_and_tracker_ui_integration():
    cfg=defaults()
    assert cfg["heading_smc"]["initial_enabled"] is False
    assert cfg["heading_smc"]["terminal_enabled"] is False
    cfg["heading_smc"].update({
        "initial_enabled":True,"terminal_enabled":True,
        "initial_gain":3.0,"terminal_gain":2.5})
    assert validate(cfg)["heading_smc"]==cfg["heading_smc"]
    old=copy.deepcopy(cfg)
    del old["heading_smc"]
    assert validate(old)["heading_smc"]==defaults()["heading_smc"]
    bad=copy.deepcopy(cfg)
    bad["heading_smc"]["initial_boundary_rad"]=0.
    with pytest.raises(ValueError,match="heading SMC"):
        validate(bad)

    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    mathjs=(HERE/"web/math_formulas.js").read_text()
    runner=(HERE/"runner.py").read_text()
    assert "Predefined discrete path" not in html
    assert 'id="smc-1s-title"' not in html
    assert '<h2 id="smc_ey_1st-title">SMC-y1</h2>' in html
    assert '<h2 id="smc_ey_2nd-title">SMC-y2</h2>' in html
    assert '<h2 id="rpp-title">RPP</h2>' in html
    assert '<h2 id="smc_ex_1st-title">SMC-x1</h2>' in html
    assert '<h2 id="smc_ex_2nd-title">SMC-x2</h2>' in html
    assert 'id="rpp-description" type="checkbox" checked' not in html
    assert "'rpp-description').checked=false" in js
    for phase in ("initial","terminal"):
        assert 'id="heading-'+phase+'-enabled"' in html
        for key in ("gain","boundary","switch"):
            assert 'id="heading-'+phase+'-'+key+'"' in html
        assert 'data-formula="heading-smc-'+phase+'"' in html
        assert "'heading-smc-"+phase+"':{" in mathjs
        assert 'heading_'+phase+'_enabled' in (REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert 'def sync_smc_phase(self,d):' in runner
    assert 'def heading_phase(' not in runner
    assert 'self.active=True' in runner
    assert '"phase":self.current_phase' in runner
    assert 'self.output["total_duration_sim_s"]' in runner
    assert "/tracker/cmd_vel_raw" in runner
    assert ".tracker-tuning-grid>.heading-smc-panel" in css
    assert ".sc-shell main.sc-content>.lab-logs{" in css
    assert "width:100%;max-width:100%;min-width:0;" in css


def test_five_groups_save_migrate_and_keep_full_law_tuning():
    baseline=defaults()
    assert set(baseline)=={
        "path","controller","spawn_mode","progress","lateral_m",
        "heading_deg","seed","random_lateral_m","random_heading_deg",
        "pose","pose_presets","shared","heading_smc","rpp","smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"}
    legacy=copy.deepcopy(baseline)
    legacy["controller"]="SMC"
    legacy["desired_speed_mps"]=.27
    legacy["max_sim_duration_s"]=90
    del legacy["shared"]
    del legacy["rpp"]
    legacy["smc_1s"]={"lambda_y":2.5,"lambda_x":.6}
    del legacy["smc_ey_2nd"]
    del legacy["smc_ex_1st"]
    del legacy["smc_ex_2nd"]
    legacy["smc"]={"cross_gain":3.2,"heading_gain":2.0}
    legacy["smc_2s"]={"lambda_y":2.5}
    migrated=validate(legacy)
    assert migrated["controller"]=="RPP"
    assert migrated["shared"]["desired_speed_mps"]==.27
    assert migrated["shared"]["max_sim_duration_s"]==90
    assert "smc_1s" not in migrated
    assert migrated["smc_ey_2nd"]["c_y"]==1.0
    assert migrated["smc_ex_1st"]["lam"]==2.0
    assert migrated["smc_ex_2nd"]["c_x"]==1.0
    assert "smc" not in migrated and "smc_2s" not in migrated
    assert migrated["rpp"]==baseline["rpp"]
    assert validate(migrated)==migrated
    removed=copy.deepcopy(baseline)
    removed["controller"]="SMC_2S"
    assert validate(removed)["controller"]=="SMC_EX_1ST"


def test_five_tuning_groups_generate_real_full_smc_parameters(tmp_path):
    cfg=defaults()
    cfg["shared"].update({
        "desired_speed_mps":.18,"lookahead_radius_m":.8,
        "goal_xy_tolerance_m":.07,"goal_yaw_tolerance_deg":12.,
        "progress_radius_m":.25,"progress_timeout_sim_s":17.,
    })
    cfg["rpp"].update({"lookahead_dist":.5,"min_lookahead_dist":.3,
                       "max_lookahead_dist":.9,"lookahead_time":1.4,
                       "max_angular_accel":2.2})
    cfg["smc_ey_1st"].update({"lam":3.0,"k_y":.9,
                           "eta1":.7,"use_saturation":False})
    cfg["smc_ey_2nd"].update({"c_y":1.3,"k_d":2.4,"k_a":2.1})
    cfg["smc_ex_1st"].update({"lam":1.7,"k_s":2.2,"phi1":.4})
    cfg["smc_ex_2nd"].update({"c_x":1.3,"k_d":2.4,"k_a":1.9})
    result=generate(cfg,tmp_path)
    node=yaml.safe_load(Path(result["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]
    assert node["goal_checker"]["xy_goal_tolerance"]==.07
    assert node["goal_checker"]["yaw_goal_tolerance"]==pytest.approx(math.radians(12.))
    assert node["progress_checker"]["required_movement_radius"]==.25
    assert node["progress_checker"]["movement_time_allowance"]==17.
    assert node["RPP"]["desired_linear_vel"]==.18
    assert node["RPP"]["lookahead_time"]==1.4
    for name in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert node[name]["linear_speed"]==.18
        assert node[name]["lookahead_radius_m"]==.8
        for key,expected in cfg[name.lower()].items():
            assert node[name][key]==expected, (name,key)
    assert node["SMC_EY_1ST"]["k_y"]==.9
    assert node["SMC_EY_2ND"]["c_y"]==1.3
    assert node["SMC_EY_2ND"]["k_d"]==2.4
    assert node["SMC_EY_2ND"]["k_a"]==2.1
    assert "lambda_x" not in node["SMC_EX_1ST"]
    assert node["SMC_EX_2ND"]["c_x"]==1.3



def test_rpp_editor_groups_equations_descriptions_and_native_keys():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    math_source=(HERE/"web/math_formulas.js").read_text()
    assert 'id="rpp-description"' in html
    assert 'id="reset-rpp"' in html
    assert 'id="rpp-groups"' in html
    assert 'id="rpp-tuning-sections"' in html
    assert 'id="rpp-group-equation"' in html
    for tab in ("look","curve","cost","heading","goal","safety"):
        assert "id:'"+tab+"'" in js
        assert "'rpp-"+tab+"':{" in math_source
    for key in ("desired_linear_vel",*defaults()["rpp"]):
        assert "['"+key+"','" in js, key
    assert "const RPP_DEFAULTS=" in js
    assert "rpp:readRppForm()" in js
    assert "setRppForm(rpp);" in js
    assert "updateRppEditor()" in js
    assert "rpp-hide-descriptions" in css
    assert "rpp-is-default" in css and "rpp-is-edited" in css
    assert "input.disabled=shared||!enabled" in js
    assert "name==='rpp'?structuredClone(RPP_DEFAULTS)" in js
    assert "rpp-p-desired_linear_vel" not in html  # dynamically created
    assert "rotate_to_heading_min_angle_deg" not in js



def test_shared_lookahead_overrides_rpp_fixed_carrot_and_layout(tmp_path):
    cfg=defaults()
    assert cfg["rpp"]["lookahead_dist"]==pytest.approx(
        cfg["shared"]["lookahead_radius_m"])
    cfg["shared"]["lookahead_radius_m"]=.85
    cfg["rpp"]["lookahead_dist"]=.23
    migrated=validate(cfg)
    assert migrated["rpp"]["lookahead_dist"]==pytest.approx(.85)
    generated=generate(migrated,tmp_path)
    nav=yaml.safe_load(Path(generated["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]
    assert nav["RPP"]["lookahead_dist"]==pytest.approx(.85)
    for name in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert nav[name]["lookahead_radius_m"]==pytest.approx(.85)

    html=(HERE/"web/index.html").read_text()
    css=(HERE/"web/style.css").read_text()
    js=(HERE/"web/app.js").read_text()
    for control in ("desired-speed","carrot-radius","goal-xy",
                    "goal-yaw","controller-freq","max-duration",
                    "physical-wheel-diameter","physical-max-rpm",
                    "physical-wheelbase","physical-coupled-envelope",
                    "physical-coupled-accel"):
        assert 'id="'+control+'"' in html
    for section in ("shared-inputs","shared-robot","shared-velocity",
                    "shared-acceleration","rpp-equation-top"):
        assert 'class="shared-quarter '+section+'"' in html if section.startswith(
            "shared-") else 'class="'+section+'"' in html
    assert "grid-template-columns:repeat(4,minmax(0,1fr))" in css
    assert "#card-rpp .rpp-groups{display:grid;grid-template-columns:repeat(3" in css
    assert "#card-rpp.rpp-hide-descriptions .rpp-desc{display:none!important}" in css
    assert "result.lookahead_dist=num('carrot-radius')" in js
    assert "rppInput('lookahead_dist').value=$('carrot-radius').value" in js
    shared_css=(REPO/"tools/labs/shared/lab_components.css").read_text()
    assert ".tracker-lab>.actionbar{" not in css
    assert "body > footer.sc-actionbar {" in shared_css
    assert "height:64px!important" in shared_css

def test_complete_rpp_jazzy_tuning_and_migration(tmp_path):
    cfg=defaults()
    ros_keys={
        "lookahead_dist","min_lookahead_dist","max_lookahead_dist",
        "lookahead_time","use_velocity_scaled_lookahead_dist",
        "use_fixed_curvature_lookahead","curvature_lookahead_dist",
        "max_robot_pose_search_dist","transform_tolerance",
        "use_regulated_linear_velocity_scaling",
        "regulated_linear_scaling_min_radius",
        "regulated_linear_scaling_min_speed",
        "use_cost_regulated_linear_velocity_scaling","cost_scaling_dist",
        "cost_scaling_gain","inflation_cost_scaling_factor",
        "use_rotate_to_heading","rotate_to_heading_angular_vel",
        "rotate_to_heading_min_angle","max_angular_accel",
        "allow_reversing","stateful","min_approach_linear_velocity",
        "approach_velocity_scaling_dist","use_cancel_deceleration",
        "cancel_deceleration","use_collision_detection",
        "max_allowed_time_to_collision_up_to_carrot",
        "interpolate_curvature_after_goal",
    }
    assert set(cfg["rpp"])==ros_keys
    assert len(ros_keys)==29  # plus shared desired_linear_vel = 30
    assert cfg["rpp"]["max_robot_pose_search_dist"] is None
    nav=yaml.safe_load(Path(generate(cfg,tmp_path)["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]["RPP"]
    assert "max_robot_pose_search_dist" not in nav
    assert nav["desired_linear_vel"]==pytest.approx(.4)
    assert nav["use_collision_detection"] is False
    assert nav["rotate_to_heading_min_angle"]==pytest.approx(math.radians(20.))
    cfg["rpp"].update({"allow_reversing":True,"use_rotate_to_heading":False,
                       "use_collision_detection":True,
                       "max_robot_pose_search_dist":-1.,
                       "stateful":False,"cancel_deceleration":2.})
    assert validate(cfg)
    nav=yaml.safe_load(Path(generate(cfg,tmp_path)["nav2_params"]).read_text())[
        "controller_server"]["ros__parameters"]["RPP"]
    assert nav["allow_reversing"] is True
    assert nav["use_collision_detection"] is True
    assert nav["stateful"] is False
    assert nav["max_robot_pose_search_dist"]==-1.
    assert type(nav["cancel_deceleration"]) is float
    broken=copy.deepcopy(cfg)
    broken["rpp"]["use_rotate_to_heading"]=True
    with pytest.raises(ValueError,match="reversing"):
        validate(broken)
    broken=copy.deepcopy(cfg)
    broken["rpp"]["interpolate_curvature_after_goal"]=True
    with pytest.raises(ValueError,match="curvature"):
        validate(broken)
    old=copy.deepcopy(defaults())
    old["rpp"].pop("rotate_to_heading_min_angle")
    old["rpp"]["rotate_to_heading_min_angle_deg"]=30.
    old["rpp"].pop("use_cost_regulated_linear_velocity_scaling")
    migrated=validate(old)
    assert migrated["rpp"]["rotate_to_heading_min_angle"]==pytest.approx(
        math.radians(30.))
    assert migrated["rpp"]["use_cost_regulated_linear_velocity_scaling"] is False

def test_tuning_ui_has_five_cards_and_source_math():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    for name in ("rpp","smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"):
        assert 'id="card-'+name+'"' in html
        assert 'id="reset-'+name+'"' in html
    assert 'id="reset-shared"' in html
    assert 'tracker-tuning-grid' in html
    assert "current[name]=name==='rpp'?structuredClone(RPP_DEFAULTS):" in js
    assert "const x=await api('/config');setForm(x,{mergeBrowserPresets:true});" in js
    assert "defaultSettings=await api('/defaults')" in js
    assert '"/api/tracker/defaults"' in server
    assert "smc_ey_2nd:readExSMC('smc_ey_2nd')" in js
    assert "smc_ex_1st:readExSMC('smc_ex_1st')" in js
    assert "smc_ex_2nd:readExSMC('smc_ex_2nd')" in js
    assert 'data-formula="ey1-omega"' in html
    assert 'data-formula="ey2-wdot"' in html
    assert 'data-formula="ey2-v"' in html
    assert 'data-formula="ex-omega"' in html
    assert 'data-formula="ex2-v"' in html
    assert 'class="controller-run-check" value="SMC_EY_2ND"' in html
    assert 'class="controller-run-check" value="SMC_EX_1ST"' in html
    assert 'class="controller-run-check" value="SMC_EX_2ND"' in html
    assert 'id="rpp-groups"' in html
    assert 'id="rpp-description"' in html
    assert 'id="rpp-tuning-sections"' in html
    assert "const RPP_GROUPS=" in js
    assert "const RPP_DEFAULTS=" in js
    assert "rpp:readRppForm()" in js
    assert "setRppForm(rpp);" in js
    assert 'data-controller="SMC_2S"' not in html
    assert 'controller-choice-grid' not in html
    assert 'class="panel controller-picker"' not in html
    assert 'data-formula="sat-definition"' in html
    for control in ("goal-xy","goal-yaw","progress-radius",
                    "carrot-radius","curvature-window",
                    "smc_ey_1st-lam","smc_ey_2nd-c_y","smc_ex_1st-lam","smc_ex_2nd-c_x",
                    "smc_ey_1st-use_saturation","smc_ex_2nd-use_saturation"):
        assert 'id="'+control+'"' in html



def test_five_visible_controllers_multiselect_logs_and_math_formulas():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    equations=(HERE/"web/math_formulas.js").read_text()
    for mode in ("RPP","SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert 'class="controller-run-check" value="'+mode+'"' in html
    for card in ("rpp","smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"):
        assert 'id="card-'+card+'"' in html
    assert "card.hidden=false;" in js
    assert "check.addEventListener('change'" in js
    assert 'class="lab-logs"' in html
    for field in ("stack-log","run-log","gazebo-log","rviz-log"):
        assert 'id="'+field+'"' in html
    assert html.index('class="lab-logs"')>html.index(
        'data-view="analysis"')
    assert "<summary>Math</summary>" in html
    assert 'aria-label="Mathematical basis group 1"' in html
    assert "grid-template-columns:repeat(3,minmax(0,1fr))" in css
    for key in ("shared-vel-envelope","shared-vel-scale",
                "shared-vel-remap","shared-acc-envelope",
                "shared-acc-wheel-left","shared-acc-wheel-right",
                "shared-acc-remap","ey1-guard"):
        assert 'data-formula="'+key+'"' in html, key
        assert "'"+key+"':{" in equations, key
    assert "R_1(e_x)" in equations and "R_2(s)" in equations
    assert "grid-template-columns:repeat(4,minmax(0,1fr))" in css




def test_smc_physical_limits_are_shared_not_editable():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    for input_id in ("smc1-max-angular-cmd","smc1-max-linear-accel",
                     "smc1-max-angular-accel",
                     "smc_ey_2nd-max_angular_cmd",
        "smc_ex_1st-max_angular_cmd",
                     "smc_ex_1st-max_linear_accel",
                     "smc_ex_1st-max_angular_accel",
                     "smc_ex_2nd-max_angular_cmd",
                     "smc_ex_2nd-max_linear_accel",
                     "smc_ex_2nd-max_angular_accel"):
        assert 'id="'+input_id+'"' not in html
        assert "'"+input_id+"'" not in js
    assert "const physicalSMCLimits=" in js
    assert "max_angular_cmd:physicalLimits?.max_angular_radps" in js
    assert "max_linear_accel:physicalLimits?.max_linear_accel_mps2" in js
    assert "max_angular_accel:physicalLimits?.max_angular_accel_radps2" in js
    assert "Controller to run</strong>" not in html
    assert 'class="tracker-controller-toggles"' in html
    assert ".sc-shell main.sc-content>.lab-logs{" in css
    assert ".controller-card .tuning-head h2{font-size:18px" in css


def test_planner_tracker_panel_width_and_rpp_smc_visual_consistency():
    tracker_html=(HERE/"web/index.html").read_text()
    tracker_css=(HERE/"web/style.css").read_text()
    tracker_js=(HERE/"web/app.js").read_text()
    planner_css=(HERE.parent/"planning/web/style.css").read_text()

    assert "main.sc-content{max-width:1800px}" in planner_css
    assert "width:100%;max-width:1800px;min-width:0;" in tracker_css
    assert "class=\"controller-collection\"" in tracker_html
    assert "class=\"controller-card-grid\"" in tracker_html
    assert tracker_html.count('class="panel tuning-card controller-card"')==5
    assert tracker_html.index('class="controller-collection-header"') < (
        tracker_html.index('class="tracker-run-selector"'))
    assert tracker_html.index('class="tracker-run-selector"') < (
        tracker_html.index('id="card-rpp"'))
    assert "grid-template-columns:repeat(5,minmax(0,1fr))" in tracker_css
    for selector in (".smc-equation-guide",".smc-parameter-pane",
                     "#card-rpp .rpp-guide","#card-rpp .rpp-parameter-pane"):
        assert selector in tracker_css
    assert "guide.className='smc-equation-guide'" in tracker_js
    assert "pane.className='smc-parameter-pane'" in tracker_js
    assert "pane.append(satBlock)" in tracker_js
    assert "section.append(pane)" in tracker_js
    assert "class=\"lab-logs\"" in tracker_html
    assert "width:100%;max-width:none;margin:16px 0 25px;" in tracker_css
    # The logs must be inside main.sc-content so width and spacing rules apply.
    logs_at=tracker_html.index('<details class="lab-logs">')
    footer_at=tracker_html.index('<footer class="actionbar sc-actionbar">')
    assert '</section>\n</div>\n<footer' not in tracker_html
    assert logs_at<footer_at
    assert tracker_html[logs_at:footer_at].endswith("</details>\n</div></details>\n</div>\n\n</main></div>\n")



def test_smc_single_coupled_tabs_symbols_and_saturation_controls():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    math_source=(HERE/"web/math_formulas.js").read_text()
    assert "All 30 ROS 2 Jazzy plugin parameters" not in html
    assert "const SMC_TABS=" in js
    assert "function buildSmcTabs()" in js
    assert "function updateSmcSaturation()" in js
    assert "buildSmcTabs();" in js
    assert "Single" in js and "Coupled" in js
    assert "smc-param-symbol" in js
    assert "spec.saturation[tab].includes(key)" in js
    assert "el.disabled=!on||Boolean(lastStatus?.trial_running)" in js
    assert "proxy.checked=on" in js
    assert "current[name]=name==='rpp'?structuredClone(RPP_DEFAULTS)" in js
    assert "map(el=>el.id).filter(Boolean)" in js
    for controller in ("smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"):
        assert controller+":" in js
    for key in ("ey1-single","ey1-coupled","ey2-single","ey2-coupled",
                "ey2-dey","ey2-fy","ey2-wdot","ey2-v","ey2-guard","ex1-single",
                "ex1-coupled","ex2-single","ex2-coupled"):
        assert "'"+key+"':{" in math_source
        assert "'"+key+"'" in js
    assert ".smc-param-tabs" in css
    assert ".smc-sat-fields .field.smc-sat-off" in css
    assert ".tracker-run-selector" in css
    assert html.index('class="tracker-run-selector"') > html.index(
        'id="card-shared"')
    assert html.index('class="tracker-run-selector"') < html.index(
        'id="card-rpp"')


def test_robot_centered_pp_circle_carrot_and_kinematic_surfaces():
    straight=[(0.,0.),(4.,0.),(8.,0.)]
    s,reason=circle_carrot(straight,1.,0.,.6)
    assert s==pytest.approx(1.6)
    assert reason=="intersection"
    ref=carrot_reference(straight,1.,0.,.4,.6,.14)
    assert ref["x"]==pytest.approx(1.6)
    assert ref["v_ref"]==pytest.approx(.4)
    assert ref["w_ref"]==pytest.approx(0.)
    assert ref["yaw"]==pytest.approx(0.)
    e=carrot_errors(1.,.5,0.,ref)
    assert e["ex"]==pytest.approx(.6)
    assert e["ey"]==pytest.approx(-.5)
    assert e["etheta"]==pytest.approx(0.)
    cfg=defaults()
    cfg["smc_1s"]={"lambda_y":2.5,"lambda_x":.6,"k_s":1.2,"k_x":.8,"eta":.4,"phi":.3,"eta_x":.25,"phi_x":.3,"use_saturation":True,"singular_guard":.06}
    legacy=surfaces(e,cfg,"SMC_1S")
    first=surfaces(e,cfg,"SMC_EX_1ST")
    assert legacy["s1"]==pytest.approx(
        e["etheta"]+2.5*e["ey"]+.6*e["ex"])
    assert first["s1"]==pytest.approx(e["ex"])
    assert first["s2"]==pytest.approx(e["etheta"]+2.0*e["ey"])
    assert legacy["D"]==pytest.approx(1+2.5*e["ex"])
    assert first["D"]==pytest.approx(1+2.0*e["ex"])
    assert surfaces(e,cfg,"SMC_EX_2ND")=={}
    assert circle_carrot(straight,7.95,0.,.6)[1]=="end_fallback"


def test_native_smc_plugin_has_complete_jazzy_interface():
    code=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    for method in ("configure(", "activate()", "deactivate()","cleanup()",
                   "setPlan(", "computeVelocityCommands(", "setSpeedLimit("):
        assert method in code
    assert "nav2_core::Controller" in code
    assert "wheel_demand>wheel_max_mps_" in code
    assert "SMC_1S" in code
    assert "SMC_EX_1ST" in code and "SMC_EX_2ND" in code
    assert "v_integrator_+=vdot*dt" in code
    assert "first forward path/circle intersection" in code
    plugins=(REPO/"src/scrobot_tracker_controller/smc_plugins.xml").read_text()
    assert "scrobot_tracker_controller::SMCController" in plugins
    build=(REPO/"src/scrobot_tracker_controller/CMakeLists.txt").read_text()
    assert "pluginlib_export_plugin_description_file(nav2_core smc_plugins.xml)" in build


def test_native_smc_allows_reverse_velocity_with_motor_limits():
    code=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert "v=std::max(0.,v)" not in code
    assert "v=std::clamp(v,-wheel_max_mps_*speed_ratio_,wheel_max_mps_*speed_ratio_);" in code
    assert "v_integrator_=std::clamp(velocity.linear.x,-wheel_max_mps_,wheel_max_mps_);" in code
    assert "wheel_demand=std::abs(v)+wheel_half_base_*std::abs(omega)" in code
    assert "v=std::clamp(v,last_v_-accel_linear_*dt,last_v_+accel_linear_*dt)" in code


def test_full_smc_numeric_equations_reference_feedforward_and_saturation():
    cfg=defaults()
    e={"ex":.25,"ey":-.18,"etheta":.12}
    ref={"v_ref":.40,"w_ref":.37}
    cfg["smc_1s"]={"lambda_y":2.5,"lambda_x":.6,"k_s":1.2,"k_x":.8,"eta":.4,"phi":.3,"eta_x":.25,"phi_x":.3,"use_saturation":True,"singular_guard":.06}
    p=cfg["smc_1s"]
    D=1+p["lambda_y"]*e["ex"]
    gx=p["k_x"]*e["ex"]+p["eta_x"]*max(-1.,min(1.,e["ex"]/p["phi_x"]))
    angular_s=e["etheta"]+p["lambda_y"]*e["ey"]+p["lambda_x"]*e["ex"]
    q=p["k_s"]*angular_s+p["eta"]*max(-1.,min(1.,angular_s/p["phi"]))
    omega1=(ref["w_ref"]+p["lambda_y"]*ref["v_ref"]*
            math.sin(e["etheta"])-p["lambda_x"]*gx+q)/D
    value1=full_control(e,ref,cfg,"SMC_1S")
    assert value1["desired_w"]==pytest.approx(omega1)
    assert value1["desired_v"]==pytest.approx(
        ref["v_ref"]*math.cos(e["etheta"])+e["ey"]*omega1+gx)
    p2=cfg["smc_ex_1st"]
    s2=e["etheta"]+p2["lam"]*e["ey"]
    q2=p2["k_s"]*s2
    omega2=(ref["w_ref"]+p2["lam"]*ref["v_ref"]*
            math.sin(e["etheta"])+q2)/(1+p2["lam"]*e["ex"])
    value2=full_control(e,ref,cfg,"SMC_EX_1ST")
    assert value2["desired_w"]==pytest.approx(omega2)
    assert value2["desired_v"]==pytest.approx(
        ref["v_ref"]*math.cos(e["etheta"])+e["ey"]*omega2+p2["k_x"]*e["ex"])
    cfg["smc_1s"]["use_saturation"]=False
    value_no_sat=full_control(e,ref,cfg,"SMC_1S")
    assert value_no_sat["gx"]==pytest.approx(cfg["smc_1s"]["k_x"]*e["ex"])
    with pytest.raises(ArithmeticError,match="singular"):
        full_control({"ex":-.4,"ey":0.,"etheta":0.},ref,cfg,"SMC_1S")
    with pytest.raises(ArithmeticError,match="singular"):
        full_control(e,ref,cfg,"SMC_1S",previous_D=-1.)


def test_full_smc_one_vs_two_surface_equations_are_not_truncated():
    source=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert "ref.wr+lambda_y_*ref.vr*std::sin(etheta)" in source
    assert "lambda_x_" in source and "one_surface_" in source
    assert "v_integrator_+=vdot*dt" in source
    assert "std::abs(s2/phi_)<1." in source
    assert "const double dex=ref.vr*std::cos(etheta)" in source


def test_timeline_safety_and_legacy_runs_remain_available(tmp_path):
    service=TrackingService(run_root=tmp_path)
    run_name="20261120_092010_tracking_abc12"
    folder=tmp_path/run_name
    folder.mkdir()
    (folder/"summary.json").write_text(json.dumps({
        "controller":"SMC_1S","path":"straight","status":"success"
    }))
    assert service.history()[0]["has_timeline"] is False
    with pytest.raises(FileNotFoundError,match="older run"):
        service.history_timeline(run_name)
    source=folder/"timeline.json"
    payload=[]
    for i in range(4):
        payload.append({
            "t":i*.1,"x":1.,"y":.1,"yaw":0.,"v":.2,"w":0.,
            "ref":{"x":1.6,"y":0.,"yaw":0.,"radius":.6,
                   "v_ref":.4,"w_ref":0.,"source":"smc_plugin"},
            "errors":{"ex":.6,"ey":-.1,"etheta":0.},
            "surfaces":{"s1":.3,"s2":0.,"D":2.5}
        })
    source.write_text(json.dumps(payload))
    (folder/"reference.json").write_text(json.dumps({
        "points":[[0,0],[8,0]]
    }))
    result=service.history_timeline(run_name)
    assert result["controller"]=="SMC_1S"
    assert len(result["frames"])==4
    assert result["frames"][2]["ref"]["radius"]==.6
    assert result["reference"]["points"][1]==[8,0]
    assert service.history()[0]["has_timeline"] is True
    with pytest.raises(ValueError,match="Invalid experiment"):
        service.history_timeline("../etc/passwd")
    source.unlink()
    source.symlink_to(folder/"summary.json")
    with pytest.raises(FileNotFoundError):
        service.history_timeline(run_name)


def test_trajectory_group_inspector_five_twelfths_axis_label_sizes():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    for item in ("trajectory-run-list","timeline-slider","timeline-map",
                 "analysis-ex","analysis-ey","analysis-etheta",
                 "analysis-surfaces","analysis-singularity","analysis-rates",
                 "timeline-fields"):
        assert 'id="'+item+'"' in html
    for item in ("phase-ey","phase-exey","phase-s","phase-ex","sat-plot"):
        assert 'id="'+item+'"' not in html
    assert '"/api/tracker/history/timeline"' in server
    assert "history_timeline" in server
    assert "renderSingleRunSeries()" in js
    assert "button.onclick=()=>inspectBatchGroup(group.key);" in js
    assert "async function inspectBatchGroup(key)" in js
    assert "button.onclick=()=>loadTimeline(name);" in js
    assert "renderTrajectoryRunList();" in js
    assert "plot-status" in js
    assert "#timeline-map .tick-label{font-size:4.166667px" in css
    assert "#timeline-map .axis-label{font-size:5px" in css


def test_physical_speed_limits_shown_read_only_and_via_backend():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    plugin=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert '"/api/tracker/physical-limits"' in server
    assert "self.tracking.physical_limits()" in server
    assert "showPhysicalLimits(await api('/physical-limits'))" in app
    for key in ("physical-wheel-diameter","physical-wheelbase",
                "physical-max-rpm","physical-max-linear",
                "physical-max-angular","physical-coupled-envelope",
                "physical-turning-allowance"):
        assert 'id="'+key+'"' in html
    assert 'max_linear_mps' in app
    assert 'max_angular_radps' in app
    assert "wheel_half_separation_m" in app
    assert "wheel_demand>wheel_max_mps_" in plugin
    assert "wheel_max_mps_/wheel_half_base_" in plugin
    assert 'data-formula="wheel-kinematics"' in html
    assert 'data-formula="wheel-rpm"' in html
    assert 'data-formula="limit-spin"' in html


def test_history_timeline_has_equal_xy_metres_and_real_circle():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    helper=(HERE/"web/timeline_geometry.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert 'id="timeline-map" class="tracker-plot tracker-xy-plot"' in html
    assert 'src="/tracker/timeline_geometry.js"' in html
    assert '"/tracker/timeline_geometry.js"' in server
    timeline=app.split("function drawTimeline(){",1)[1].split(
        "async function loadTimeline(name)",1)[0]
    assert "TrackerTimelineGeometry.geometry(allPoints,allFrames)" in timeline
    assert "world.visible.minX" in timeline and "world.visible.maxY" in timeline
    assert "'X (m)'" in timeline
    assert "'Y (m)'" in timeline
    assert "circleX.push(current.x+ref.radius*Math.cos(a))" in timeline
    assert "circleY.push(current.y+ref.radius*Math.sin(a))" in timeline
    assert "shape('ellipse'" not in timeline
    assert "const px=x=>450+x*52" not in timeline
    assert "const py=y=>225-y*35" not in timeline
    assert "aspect-ratio:2/1" in css
    assert "Math.min(plotW/(spanX*1.16),plotH/(spanY*1.16))" in helper
    assert "metres*scale" in helper


def test_complete_math_rendering_and_tunable_parameter_binding():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    math=(HERE/"web/math_formulas.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert 'src="/tracker/math_formulas.js"' in html
    assert '"/tracker/math_formulas.js"' in server
    for formula in (
        "body-x","body-y","body-heading","carrot-radius",
        "carrot-window","carrot-curvature","reference-speed",
        "reference-omega","denominator","switch-enable",
        "sat-definition","ey1-guard","limit-angular","limit-accel",
        "limit-wheel","ey1-single","ey1-omega","ey1-v","ey1-coupled",
        "ex1-s","ex2-s","ex-omega","ex1-v","ex2-v","ex-reaching",
    ):
        assert 'data-formula="'+formula+'"' in html, formula
        assert "'"+formula+"':{" in math, formula
    assert 'id="smc1-math-values"' not in html
    assert "Legacy reaching shorthand:" not in html
    assert 'class="math-basis-groups"' in html
    assert html.count('class="math-basis-group"')==5
    assert 'grid-template-columns:repeat(3,minmax(0,1fr))' in (HERE/"web/style.css").read_text()
    assert "window.TrackerMath?.refresh();" in js
    assert "MathML" in math and "katex" in math
    assert "document.createElement('script')" in math
    assert "el.dataset.latex=formula.tex" in math


def test_tracker_backend_is_isolated_and_safe(tmp_path,monkeypatch):
    # A committed or user-saved Tracking YAML must not change the default
    # backend test. Exercise saved-config loading separately and explicitly.
    monkeypatch.setattr("tracking.service.read_lab",lambda lab:None)
    service=TrackingService(run_root=tmp_path)
    assert service.config()["path"]=="straight"
    saved=defaults()
    saved["path"]="curve"
    monkeypatch.setattr("tracking.service.read_lab",lambda lab:saved)
    assert service.config()["path"]=="curve"
    assert service.defaults()["path"]=="straight"
    cfg=defaults()
    preview=service.preview(cfg)
    assert preview["pose"]["y"]==.4
    assert len(preview["points"])>10
    assert service.history()==[]
    with pytest.raises(ValueError):service.delete({"name":"../escape","confirm":True})
    with pytest.raises(ValueError):service.clear_history({"confirm":False})


def test_saved_run_traces_are_safe_and_plottable(tmp_path):
    service=TrackingService(run_root=tmp_path)
    run_name="20261118_113400_tracking_ab123"
    folder=tmp_path/run_name
    folder.mkdir()
    (folder/"summary.json").write_text(json.dumps({
        "controller":"SMC","path":"straight","seed":2026,
        "status":"success","results":{"cross_track_rmse_m":.12}
    }))
    # Historical runs without a finalized trace are listed but not selectable.
    assert service.history()[0]["has_trace"] is False
    samples=[
        {"sim_s":0.0,"error_m":.4},
        {"sim_s":.1,"error_m":.2},
        {"sim_s":.2,"error_m":-.1},
        {"sim_s":.2,"error_m":-.4},  # duplicate timestamp skipped
        {"sim_s":.4,"error_m":.0},
    ]
    (folder/"series.json").write_text(json.dumps(samples))
    assert service.history()[0]["has_trace"] is True
    result=service.history_trace(run_name)
    assert result["name"]==run_name
    assert result["controller"]=="SMC"
    assert result["path"]=="straight"
    assert result["seed"]==2026
    assert result["cross_track_rmse_m"]==.12
    assert result["points"]==[
        {"t":0.,"e":.4},{"t":.1,"e":.2},
        {"t":.2,"e":-.1},{"t":.4,"e":0.},
    ]
    with pytest.raises(ValueError,match="Invalid experiment ID"):
        service.history_trace("../../etc/passwd")
    with pytest.raises(FileNotFoundError):
        service.history_trace("20261118_113401_tracking_fffff")


def test_saved_run_trace_rejects_symlinks_and_bad_payloads(tmp_path):
    service=TrackingService(run_root=tmp_path)
    folder=tmp_path/"20261118_113400_tracking_ab123"
    folder.mkdir()
    (folder/"summary.json").write_text('{"controller":"RPP"}')
    external=tmp_path/"unrelated_trace.json"
    external.write_text('[{"sim_s":0,"error_m":0.1}]')
    (folder/"series.json").symlink_to(external)
    assert service.history()[0]["has_trace"] is False
    with pytest.raises(FileNotFoundError):
        service.history_trace(folder.name)
    (folder/"series.json").unlink()
    (folder/"series.json").write_text('{"bad":"shape"}')
    with pytest.raises(ValueError,match="JSON list"):
        service.history_trace(folder.name)


def test_plot_comparison_route_controls_and_saved_chart_bindings():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    for name in ("plot-cross-track","plot-ex","plot-ey","plot-etheta",
                 "plot-status","saved-batch-list","saved-runs-manager",
                 "saved-manager-count","clear-history"):
        assert 'id="'+name+'"' in html
    assert 'src="/tracker/chart_scales.js"' not in html
    assert "/api/tracker/history/trace" in server
    assert "parse_qs(urlparse(self.path).query)" in server
    assert '"/tracker/chart_scales.js"' in server
    assert "async function inspectBatchGroup(key)" in app
    assert "renderSavedRunsManager(rows)" in app
    assert "plotRuns.set(row.name,{" in app
    assert 'id="timeline-slider"' in html
    assert "'Settle (s)'" in app
    assert "settling_sim_s" in app
    assert "renderChart()" in app
    assert "renderMultiLineChart($('plot-'+key)" in app
    assert "plotRuns.delete(name)" in app


def test_tracker_ui_routes_and_controls():
    script=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    launch=(HERE/"launch/tracking.launch.py").read_text()
    planner=(HERE.parent/"planning/web/index.html").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    assert 'href="/tracker"' in planner
    assert 'href="/"' in html
    assert '"/api/tracker/status"' in server
    assert '"/api/tracker/run"' in server
    assert 'id="tracker-map"' in html
    assert 'id="plot-ex"' in html
    assert 'id="plot-ey"' in html
    assert 'id="plot-etheta"' in html
    assert 'id="save-settings"' in html
    assert 'id="gz-toggle"' in html and 'id="rviz-toggle"' in html
    assert 'id="seed"' in html
    assert 'pointerdown' in script and 'pointermove' in script
    assert '"tracking_world"' in launch
    assert 'Nav2 FollowPath' not in launch or 'controller_server' in launch
    assert 'use_sim_time' in launch


def test_simulated_time_and_ground_truth_control():
    source=(HERE/"runner.py").read_text()
    router=(HERE/"command_router.py").read_text()
    tf=(HERE/"feedback_tf.py").read_text()
    monitor=(HERE/"monitor.py").read_text()
    assert 'FollowPath.Goal()' in source
    assert 'goal.controller_id=self.config["controller"]' in source
    assert 'time_basis' in source
    assert 'timeout_sim=self.config["shared"]["max_sim_duration_s"]' in source
    assert '"/evaluation/ground_truth_odom"' in tf
    assert '"odom"' in tf
    assert 'WheelCommandLimiter' in router
    assert 'self.create_timer(SIM_COMMAND_PERIOD_S,self.publish_safe)' in router
    assert '"/cmd_vel_motor_target"' in router
    assert 'sim_motor_response' in (HERE/"launch/tracking.launch.py").read_text()
    assert '"enable_motor_response"' in (HERE/"launch/tracking.launch.py").read_text()
    assert '"sim_hz"' in monitor


def test_tracker_detects_nav2_controller_startup_crash(tmp_path):
    log=tmp_path/"stack.log"
    log.write_text(
        "[gazebo-1] [INFO] [controller_manager]: Loaded controller\n"
        "[controller_server-12] terminate called after throwing\n"
        "[controller_server-12]   what(): parameter_value_from failed for "
        "parameter 'plugins': No parameter value set\n"
        "[ERROR] [controller_server-12]: process has died [pid 6953, exit code -6]\n"
    )
    fatal=controller_failure(log)
    assert "Nav2 controller_server crashed" in fatal
    assert "parameter 'plugins'" in fatal
    assert "Stop and restart" in fatal
    log.write_text("[gazebo-1] normal startup\n")
    assert controller_failure(log) is None
    assert controller_failure(tmp_path/"missing.log") is None


def test_tracker_detects_lifecycle_configure_abort_without_process_exit(tmp_path):
    """Pasted 08:20 run: live controller_server remains unconfigured forever."""
    logfile=tmp_path/"stack.log"
    logfile.write_text(
        "[controller_server-12] [ERROR] [1794878419.374918090] "
        "[controller_server]: Caught exception in callback for transition 10\n"
        "[controller_server-12] [ERROR] [1794878419.374938923] "
        "[controller_server]: Original error: parameter 'RPP.max_angular_accel' "
        "has invalid type: Wrong parameter type, parameter {RPP.max_angular_accel} "
        "is of type {double}, setting it to {integer} is not allowed.\n"
        "[controller_server-12] [FATAL] [1794878419.374952861] "
        "[controller_server]: Lifecycle node controller_server does not have "
        "error state implemented\n"
        "[lifecycle_manager-13] [ERROR] [1794878419.375161010] "
        "[tracker_lifecycle]: Failed to change state for node: controller_server\n"
        "[lifecycle_manager-13] [ERROR] [1794878419.375203599] "
        "[tracker_lifecycle]: Failed to bring up all requested nodes. "
        "Aborting bringup.\n"
    )
    failure=controller_failure(logfile)
    assert "failed lifecycle configuration" in failure
    assert "RPP.max_angular_accel" in failure
    assert "integer" in failure
    assert "Stop and restart" in failure


def test_tracker_waits_fail_fast_and_reports_error_to_ui():
    runner=(HERE/"runner.py").read_text()
    service=(HERE/"service.py").read_text()
    frontend=(HERE/"web/app.js").read_text()
    assert 'fatal=controller_failure(self.stack_log)' in runner
    assert '"--stack-log",str(self.stack_log)' in service
    assert '"controller_error":controller_failure(self.stack_log)' in service
    # The shared Infrastructure message surfaces the backend controller error
    # as an assertive error state in the tracker UI.
    assert "setInfrastructureMessage('nav2-tracker-controller',s.controller_error,'error')" in frontend
    assert "lastStatus?.controller_error" in frontend



def test_tracker_starts_in_default_domain_when_free():
    requested=[]
    def probe(env,domain):
        requested.append((env["ROS_DOMAIN_ID"],domain))
        return set()
    domain,occupied=choose_tracking_domain({"ROS_DOMAIN_ID":"20"},probe)
    assert domain==78
    assert occupied=={}
    # Probing does not modify the caller's ROS environment.
    assert requested==[("20",78)]


def test_tracker_skips_orphaned_domains_but_never_kills_them():
    checks=[]
    def probe(env,domain):
        checks.append(domain)
        return {"/clock","/evaluation/ground_truth_odom"} if domain==78 else set()
    env={"ROS_DOMAIN_ID":"1"}
    domain,occupied=choose_tracking_domain(env,probe)
    assert domain==79
    assert occupied=={78:["/clock","/evaluation/ground_truth_odom"]}
    assert checks==[78,79]
    assert env=={"ROS_DOMAIN_ID":"1"}


def test_tracker_reports_all_occupied_domains():
    def probe(env,domain):
        return {f"/busy_${domain}".replace("$","")}
    with pytest.raises(RuntimeError,match="No free Tracker ROS domain 78-89"):
        choose_tracking_domain({},probe)


def test_tracker_fresh_discovery_ignores_ros_daemon(monkeypatch):
    from tracking import service
    calls=[]
    class Result:
        returncode=0
        stdout="/rosout\n/parameter_events\n/clock\n"
        stderr=""
    def fake_run(command,**kwargs):
        calls.append((command,kwargs["env"]))
        return Result()
    monkeypatch.setattr(service.subprocess,"run",fake_run)
    env={"ROS_DOMAIN_ID":"22","GZ_PARTITION":"do-not-touch"}
    topics=discover_domain_topics(env,81)
    assert topics=={"/clock"}
    assert calls[0][0]==["ros2","topic","list","--no-daemon"]
    assert calls[0][1]["ROS_DOMAIN_ID"]=="81"
    assert env["ROS_DOMAIN_ID"]=="22"


def test_tracker_session_is_isolated_and_exposes_domain_in_status():
    code=(HERE/"service.py").read_text()
    assert "self.domain_id,self.occupied_domains=choose_tracking_domain(self.env)" in code
    assert 'self.env["ROS_DOMAIN_ID"]=str(self.domain_id)' in code
    assert 'self.env["GZ_PARTITION"]=self.partition' in code
    assert '"ros_domain_id":self.domain_id' in code
    assert '"occupied_ros_domains":self.occupied_domains' in code



def test_orphan_cleanup_never_kills_processes_outside_own_session():
    class FakeProcess:
        def __init__(self,pid,domain,partition):
            self.pid=pid
            self.environment={"ROS_DOMAIN_ID":domain,"GZ_PARTITION":partition}
            self.signals=[]
        def environ(self):
            return self.environment
        def is_running(self):
            return True
        def terminate(self):
            self.signals.append("TERM")
        def kill(self):
            self.signals.append("KILL")

    owned=FakeProcess(29100,"79","scrobot_tracker_lab_79_abcdef12")
    wrong_domain=FakeProcess(29101,"78","scrobot_tracker_lab_79_abcdef12")
    wrong_partition=FakeProcess(29102,"79","another_users_gazebo")
    class FakeAPI:
        @staticmethod
        def process_iter():
            return iter((owned,wrong_domain,wrong_partition))
        @staticmethod
        def wait_procs(procs,timeout):
            assert procs==[owned]
            assert timeout==3
            return [],procs

    count=cleanup_owned_session(
        "scrobot_tracker_lab_79_abcdef12",79,FakeAPI)
    assert count==1
    assert owned.signals==["TERM","KILL"]
    assert wrong_domain.signals==[]
    assert wrong_partition.signals==[]
    assert cleanup_owned_session("scrobot_tracker_lab_79_abcdef12",None,FakeAPI)==0
    assert cleanup_owned_session(None,79,FakeAPI)==0



def test_followpath_appears_before_lifecycle_active_regression():
    """Reproduce the pasted logs: action available, lifecycle not active."""
    ready=lambda clock,gt,odom,action,active:ready_for_tracking(
        clock,gt,odom,action,active)
    assert not ready(7.,350,276,True,False)
    assert not ready(7.,350,276,False,True)
    assert not ready(0.,350,276,True,True)
    assert not ready(7.,0,276,True,True)
    assert not ready(7.,350,0,True,True)
    assert ready(7.,350,276,True,True)


def test_followpath_trial_checks_lifecycle_and_tolerates_one_transient_reject():
    code=(HERE/"runner.py").read_text()
    assert 'GetState,"/controller_server/get_state"' in code
    assert 'self.controller_active=(current.id==State.PRIMARY_STATE_ACTIVE)' in code
    assert 'self.create_timer(.15,self.poll_controller_lifecycle)' in code
    assert 'ready_for_tracking(' in code
    assert 'for attempt in range(2):' in code
    assert 'self.controller_active=False' in code
    assert 'goal_rejections' in code
    assert 'self.output["controller_lifecycle_state"]' in code


def test_compact_tracker_layout_keeps_single_run_analysis_and_controls():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    for obsolete in ("preview-button","map-reset-view","perf-detail-rtf",
                     "gz-open","gz-close","rviz-open","rviz-close","analysis-run"):
        assert 'id="'+obsolete+'"' not in html
        assert "'"+obsolete+"'" not in app
    assert 'id="analysis-selected-label"' in html
    assert 'id="saved-runs-manager" open' in html
    assert "select.onclick=()=>loadAnalysis(row.name)" in app
    assert "open?'/gazebo/close':'/gazebo/open'" in app
    assert "open?'/rviz/close':'/rviz/open'" in app
    assert ".analysis-series-grid{grid-template-columns:minmax(0,1fr)" in css
    assert 'class="between plot-toolbar"' not in html


def test_plot_navigation_and_disclosure_markers():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    assert "function renderPlot(graph,data,layout,options={})" in app
    assert "scrollZoom:true" in app
    assert "dragmode:'zoom'" in (REPO/"tools/labs/shared/plotly_theme.js").read_text()
    assert "P.react(graph,next.data,next.layout" in app
    assert 'src="/tracker/plotly-basic-3.1.0.min.js"' in html
    assert "resetPlotViews('analysis-')" in app
    assert "resetPlotViews('timeline-map')" in app
    assert "details[open]>summary::before{transform:rotate(90deg)}" in css


def test_phase_portraits_use_saved_manifolds_and_zero_reference():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    for key in ("analysis-phase-angular","analysis-phase-longitudinal",
                "analysis-phase-angular-label","analysis-phase-longitudinal-label"):
        assert 'id="'+key+'"' in html
    assert "function renderPhasePortraits(data)" in app
    assert "e.etheta+cfg.lambda_x*e.ex" in app
    assert "angularGuides.push({slope:-lam})" in app
    assert "longitudinal.push({t:e,y:s1-c*e})" in app
    assert "longitudinalGuides.push({slope:-c})" in app
    assert "longitudinalGuides.push({vertical:0})" in app
    assert "f.phase==='follow_path'" in app
    assert "zeroline:true,zerolinecolor:" in (REPO/"tools/labs/shared/plotly_theme.js").read_text()
    assert "plots[6][3]=[-guard,guard]" in app
    assert "plots[7][2].push" in app
    assert "renderPhasePortraits(analysisData)" in app
    assert "tickfont:{size:9}" in (REPO/"tools/labs/shared/plotly_theme.js").read_text()


def test_goal_stop_respects_active_checker_and_heading_phases_are_visible():
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    runner=(HERE/"runner.py").read_text()
    service=(HERE/"service.py").read_text()
    app=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    assert "goal_checker->getTolerances" in cpp
    assert "goal_dist<.14" not in cpp
    assert "goal_dist<=stop_radius" in cpp
    assert 'self.current_phase=="follow_path"' in runner
    assert '"source":"heading_smc"' in runner
    assert '"heading":heading' in runner
    assert '"ds":-self.last_gt["w_measured"]' in runner
    assert '"phases":summary.get("phases") or {}' in service
    assert "function phaseProgress(stat)" in app
    assert "renderHeadingPhases(analysisData)" in app
    assert 'id="analysis-heading-phase-error"' in html
    assert 'id="analysis-heading-phase-portrait"' in html


def test_tracker_uses_local_plotly_for_every_plot():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    server=(HERE.parent/"planning/backend/runtime.py").read_text() + (HERE.parent/"planning/web_server.py").read_text() + (HERE.parent/"planning/http_api.py").read_text()
    bundle=HERE/"web/plotly-basic-3.1.0.min.js"
    assert bundle.stat().st_size>500000
    assert "v3.1.0" in bundle.read_text()[:200]
    assert '"/tracker/plotly-basic-3.1.0.min.js"' in server
    assert '<svg id="tracker-map"' not in html
    assert '<svg id="timeline-map"' not in html
    assert '<svg id="analysis-' not in html
    assert '<svg id="plot-' not in html
    assert "yaxis.scaleanchor='x'" not in app
    assert "fixedrange:false" in app
    assert "function mapDataPoint(event)" in app
    assert "xa.p2d(px),y=ya.p2d(py)" in app
    assert "function syncTimeRange(graph,group,event)" in app
    assert "function refreshManifolds(graph,state)" in app
    assert "displayModeBar:true,scrollZoom:true" in app
    assert "type:'scatter'" in app and "scattergl" not in app


def test_plotly_layout_full_width_free_zoom_and_square_phase_grid():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    assert html.count('class="tracker-plot tracker-phase-plot"')==3
    assert 'class="analysis-phase-grid"' in html
    assert ".analysis-phase-grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr))" in css
    assert "aspect-ratio:1/1" in css
    assert ".analysis-series-grid svg{" not in css
    assert ".analysis-series-grid svg text" not in css
    assert "scaleanchor" not in "\n".join(line for line in app[app.index("function plotLayout("):app.index("function visiblePlot(")].splitlines() if not line.strip().startswith("//"))
    assert "fixedrange:false" in app
    assert "constrain:'range'" in app
    assert "hoverlabel:{bgcolor:'#1f2d3c'" in (REPO/"tools/labs/shared/plotly_theme.js").read_text()
    assert "new ResizeObserver(" in app
    assert ".modebar-btn svg{display:block;width:18px;height:18px" in css


def test_smc_y1_visible_tabs_match_controller_equations():
    app=(HERE/"web/app.js").read_text()
    math=(HERE/"web/math_formulas.js").read_text()
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert "single:['ey1-single','ey1-s1-rate','ey1-omega']" in app
    assert "coupled:['ey1-coupled','ey1-s2-rate','ey1-guard','ey1-v']" in app
    assert "'smc1-ex-reaching':{" in math and "'smc1-s-reaching':{" in math
    assert "q-(one_surface_?lambda_x_*gx:0.0)" in cpp
    assert "v=ref.vr*std::cos(etheta)+ey*omega+gx" in cpp


def test_ii3_lateral_first_order_matches_reaching_identities():
    cfg=defaults()
    cfg=validate(cfg)
    p=cfg["smc_ey_1st"]
    e={"ex":.4,"ey":.2,"etheta":.3}
    ref={"v_ref":.3,"w_ref":.1}
    for enabled in (False,True):
        p["use_saturation"]=enabled
        out=full_control(e,ref,cfg,"SMC_EY_1ST")
        assert out["s1"]==pytest.approx(e["ey"])
        assert out["s2"]==pytest.approx(e["etheta"]+p["lam"]*e["ex"])
        assert out["D"]==pytest.approx(e["ex"])
        v,w=out["desired_v"],out["desired_w"]
        dx=ref["v_ref"]*math.cos(e["etheta"])-v+w*e["ey"]
        dy=ref["v_ref"]*math.sin(e["etheta"])-w*e["ex"]
        dth=ref["w_ref"]-w
        assert dy==pytest.approx(-out["gx"])
        assert dth+p["lam"]*dx==pytest.approx(-out["q"])
    singular={**e,"ex":0.}
    # The guard is mandatory, including on the zero-denominator surface.
    assert p["ignore_singularity"] is True
    out=full_control(singular,ref,cfg,"SMC_EY_1ST")
    assert out["regularized"] and out["D"]==0.
    assert math.isfinite(out["desired_w"])
    assert validate(cfg)["smc_ey_1st"]["ignore_singularity"] is True

def test_ii3_has_independent_identity_and_visible_math():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert "SMC_EY_1ST" in CONTROLLERS and "SMC_1S" not in CONTROLLERS
    assert "SMC_1S:'SMC-1s (Legacy)',SMC_EY_1ST:'SMC-y1'" in app
    assert "sy1:'SMC-1s (Legacy)',ey1:'SMC-y1'" in app
    assert "(ey_first_||ey_second_)?ex:1.0+lambda_y_*ex" in cpp
    assert "omega=(ref.vr*std::sin(etheta)+gx)/denominator" in cpp
    assert "(ey-1.0/lambda_y_)*omega+q/lambda_y_" in cpp
    assert "lateral?e.ex:e.ey" in app
    assert "lateral?'eᵧ (m)':'eₓ (m)'" in app
    assert 'id="smc_ey_1st-ignore_singularity"' not in html
    assert "coupled:['lam','k_s','singular_guard','eta2','phi2']" in app
    assert 'smc_ey_1st-ignore_singularity' not in app
    assert 'if(name===\'smc_ey_1st\')out.ignore_singularity=true' in app


def test_smc_tuning_accepts_large_gains_and_tiny_positive_coefficients():
    cfg=defaults()
    for group in ("smc_ey_1st","smc_ey_2nd","smc_ex_1st","smc_ex_2nd"):
        for key in cfg[group]:
            if key.startswith("eta"):
                cfg[group][key]=1234.5
            elif key.startswith("phi") or key=="singular_guard":
                cfg[group][key]=1e-10
            elif key.startswith("k_") or key in ("lambda_x","lambda_y","lam","c_x","c_y"):
                cfg[group][key]=1000.25
    for phase in ("initial","terminal"):
        cfg["heading_smc"][phase+"_gain"]=1000.25
        cfg["heading_smc"][phase+"_boundary_rad"]=1e-10
        cfg["heading_smc"][phase+"_switch_radps"]=1000.
    assert validate(cfg)==cfg
    for group,key in (("smc_ey_1st","eta1"),
                      ("heading_smc","terminal_switch_radps")):
        cfg[group][key]=0.
    assert validate(cfg)==cfg
    for group,key,invalid in (
        ("smc_ey_2nd","c_y",0.),("smc_ey_2nd","k_d",float("nan")),
        ("smc_ey_1st","lam",0.),
        ("smc_ex_1st","phi1",0.),("smc_ex_2nd","c_x",0.),
        ("smc_ex_2nd","k_d",float("inf")),("smc_ey_1st","eta1",-1.),
        ("heading_smc","initial_gain",0.),("heading_smc","terminal_boundary_rad",float("nan")),
    ):
        bad=copy.deepcopy(cfg)
        bad[group][key]=invalid
        with pytest.raises(ValueError,match="Invalid"):
            validate(bad)

def test_smc_number_inputs_have_no_arbitrary_upper_bounds():
    import re
    html=(HERE/"web/index.html").read_text()
    inputs=re.findall(r"<input\b[^>]*>",html)
    smc_inputs=[tag for tag in inputs if 'type="number"' in tag and
                re.search(r'id="(?:smc1-|smc_(?:ey_1st|ey_2nd|ex_1st|ex_2nd)-|heading-(?:initial|terminal)-)',tag)]
    # The handoff angle is a geometric threshold (0..180 degrees),
    # not an unbounded SMC gain.
    smc_inputs=[tag for tag in smc_inputs if 'id="heading-initial-tolerance"' not in tag]
    assert len(smc_inputs)==40
    for tag in smc_inputs:
        assert 'max="' not in tag
        assert 'min="0"' in tag and 'step="any"' in tag


def test_retired_legacy_is_not_a_runnable_tracker_controller(tmp_path):
    cfg=defaults()
    assert "smc_1s" not in cfg
    assert "SMC_1S" not in CONTROLLERS
    old=copy.deepcopy(cfg)
    old["controller"]="SMC_1S"
    old["smc_1s"]={"lambda_y":2.5}
    migrated=validate(old)
    assert migrated["controller"]=="RPP" and "smc_1s" not in migrated
    params=yaml.safe_load(Path(generate(cfg,tmp_path)["nav2_params"]).read_text())["controller_server"]["ros__parameters"]
    assert params["controller_plugins"]==["RPP","SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"]
    assert "SMC_1S" not in params
    html=(HERE/"web/index.html").read_text()
    assert 'value="SMC_1S"' not in html and 'id="card-smc_1s"' not in html


def test_partial_timeline_is_inspectable_without_completed_trace(tmp_path):
    service=TrackingService(run_root=tmp_path)
    name="ey1-str-A-261207120001-abcd"
    folder=tmp_path/name
    folder.mkdir()
    (folder/"summary.json").write_text(json.dumps({
        "controller":"SMC_EY_1ST","status":"error","error":"Test early abort"
    }))
    frame={"t":0.1,"x":0.,"y":0.,"yaw":0.,
           "ref":{"x":.6,"y":0.},"errors":{"ex":.6,"ey":0.,"etheta":0.}}
    (folder/"timeline.json").write_text(json.dumps([frame]))
    assert service.history_timeline(name)["frames"]==[frame]
    assert service.history()[0]["has_trace"] is False
    (folder/"timeline.json").write_text("[]")
    with pytest.raises(ValueError,match="Test early abort"):
        service.history_timeline(name)
    app=(HERE/"web/app.js").read_text()
    assert "trace?.errors?.length?trace.errors:(trajectory?.frames||[])" in app
    assert "run.points?.length>=2" in app
    assert "No recorded trajectory samples in this group" in app


def test_comparison_cross_track_uses_saved_ground_truth_error_not_carrot_error():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    assert 'id="plot-cross-track"' in html
    assert "['cross-track','Cross-track error (m)']" in app
    assert "(run.points||[]).map(p=>({t:p.t,y:p.e}))" in app
    assert "(run.errors||[]).map(p=>({t:p.t,y:p[key]}))" in app
    assert "const band=sharedErrorTolerance(key)" in app


def test_error_tolerance_bands_follow_shared_position_and_yaw():
    app=(HERE/"web/app.js").read_text()
    assert "function sharedErrorTolerance(key)" in app
    assert "key==='etheta'?num('goal-yaw')*Math.PI/180:num('goal-xy')" in app
    for key in ("ex","ey","etheta"):
        assert "sharedErrorTolerance('"+key+"')" in app
    assert "toleranceBand:band" in app
    assert "isError?{toleranceBand:guards}:{}" in app
    assert "type:'rect',xref:'paper',x0:0,x1:1,yref:'y'" in app
    assert "$('goal-yaw').addEventListener('input'" in app


def test_integrated_heading_smc_configuration_and_handoff(tmp_path):
    cfg=defaults()
    cfg["controller"]="SMC_EY_1ST"
    cfg["heading_smc"].update({"initial_enabled":True,"terminal_enabled":True,
                               "initial_tolerance_deg":15.})
    cfg["shared"]["goal_yaw_tolerance_deg"]=12.
    checked=validate(cfg)
    result=generate(checked,tmp_path)
    params=yaml.safe_load(Path(result["nav2_params"]).read_text())["controller_server"]["ros__parameters"]
    assert params["goal_checker"]["stateful"] is False
    for name in ("SMC_EY_1ST","SMC_EY_2ND","SMC_EX_1ST","SMC_EX_2ND"):
        assert params[name]["heading_initial_enabled"] is True
        assert params[name]["heading_terminal_enabled"] is True
        assert params[name]["heading_initial_tolerance_rad"]==pytest.approx(math.pi/12)
        assert params[name]["heading_terminal_tolerance_rad"]==pytest.approx(math.radians(12))
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    runner=(HERE/"runner.py").read_text()
    assert "const double bearing_error=wrap(bearing-theta)" in cpp
    assert "initialHeadingHandoffReady(bearing_error,initial_tol_)" in cpp
    assert "phase=terminal_enabled_?2:3" in cpp
    assert "if(phase==0 && ex_second_)" in cpp
    assert "const bool near=std::abs(D)<singular_guard_" in cpp
    assert "denominator=std::copysign(singular_guard_" in cpp
    assert "static_cast<double>(phase),heading_tolerance,now.seconds()" in cpp
    assert "def heading_phase(" not in runner
    assert "self.sync_smc_phase(self.latest_smc_diag)" in runner
    assert "self.close_control_phase(self.output["+'"follow_path_end_sim_s"'+ "],success=True)" in runner


def test_integrated_heading_phase_telemetry_state_transitions():
    # Exercise the real runner methods without importing ROS.
    import ast
    from types import SimpleNamespace
    tree=ast.parse((HERE/"runner.py").read_text())
    names={"close_control_phase","sync_smc_phase"}
    methods=[node for node in ast.walk(tree) if isinstance(node,ast.FunctionDef)
             and node.name in names]
    ns={"atomic_json":lambda *args:None}
    exec(compile(ast.Module(body=methods,type_ignores=[]),"<heading phases>","exec"),ns)
    fake=SimpleNamespace(
        current_phase="follow_path",phase_started=0.,phase_elapsed_base=0.,
        tracking_elapsed=0.,dir=Path("."),
        config={"heading_smc":{"initial_enabled":True,"terminal_enabled":True}},
        output={"start_sim_s":0.,"status":"running",
                "phases":{p+"_heading":{"status":"pending","duration_sim_s":0.}
                          for p in ("initial","terminal")}})
    fake.close_control_phase=lambda *args,**kw:ns["close_control_phase"](fake,*args,**kw)
    fake.clock=lambda:100.
    def emit(phase,stamp):
        d=[0.]*23
        d[20:23]=[phase,.2,stamp]
        ns["sync_smc_phase"](fake,d)
    emit(1,0.)
    emit(0,1.)
    emit(2,4.)
    emit(0,4.5)  # Drift outside XY: resume tracking.
    emit(2,5.)
    fake.close_control_phase(6.,success=True)
    assert fake.output["phases"]["initial_heading"]["status"]=="success"
    assert fake.output["phases"]["initial_heading"]["duration_sim_s"]==1.
    assert fake.output["phases"]["terminal_heading"]["status"]=="success"
    assert fake.output["phases"]["terminal_heading"]["duration_sim_s"]==1.5
    assert fake.tracking_elapsed==3.5


def test_heading_handoff_is_angle_only_and_terminal_braking_is_retained(tmp_path):
    # Compile the actual standard-library-only helpers, no ROS required.
    import shutil
    import subprocess
    compiler=shutil.which("g++")
    if not compiler:
        pytest.skip("g++ is unavailable")
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    helpers=cpp[cpp.index("double headingStoppingAngle("):cpp.index("double yawOf(")]
    source=tmp_path/"heading_braking.cpp"
    source.write_text("#include <cmath>\n#include <cassert>\n"+helpers+"""
int main() {
    const double a=9.97331, T=.04, tol=0.2617993878;
    const double w=headingSpeedLimit(.1,a,T);
    assert(std::abs(headingStoppingAngle(w,a,T)-.1)<1e-10);
    assert(std::abs(headingSpeedLimit(-.1,a,T)-w)<1e-10);
    assert(headingSpeedLimit(0.,a,T)==0.);
    assert(initialHeadingHandoffReady(.15,tol));
    assert(initialHeadingHandoffReady(-.15,tol));
    assert(!initialHeadingHandoffReady(.30,tol));
    assert(!initialHeadingHandoffReady(-.30,tol));
    assert(initialHeadingHandoffReady(.01,tol));
    assert(initialHeadingHandoffReady(tol,tol));
    assert(initialHeadingHandoffReady(-tol,tol));
    assert(initialHeadingHandoffReady(0.,tol));
}
""")
    exe=tmp_path/"heading_braking"
    subprocess.run([compiler,"-std=c++17",str(source),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
    assert "std::atan2(bearing_dy,bearing_dx):ref.yaw" in cpp
    assert "ref.yaw=bearing;" in cpp
    assert "headingSpeedLimit(etheta,accel_angular_,heading_period)" in cpp
    cap=cpp[cpp.index("double heading_speed_cap=0.;"):cpp.index("// Preserve the sign chosen by the SMC law.")]
    assert "if(phase==2)" in cap
    assert "phase==1" not in cap
    assert "omega=initial_gain_*etheta+initial_eta_*sat(etheta/initial_phi_)" in cpp
    assert "omega=std::clamp(omega,-max_angular_,max_angular_)" in cpp
    assert "last_w_-accel_angular_*dt" in cpp
    assert "headingHandoffReady(" not in cpp


def test_batch_performance_groups_and_highlights_only_successful_runs(tmp_path):
    service=TrackingService(run_root=tmp_path)
    batch_id="batch_performance"
    cases=[
        ("rpp-str-A-261208010001-abcd","RPP","A","straight","success",.2,10.),
        ("sx1-str-A-261208010002-abcd","SMC_EX_1ST","A","straight","success",.1,20.),
        ("ey1-str-A-261208010003-abcd","SMC_EY_1ST","A","straight","error",.01,1.),
        ("sx2-str-B-261208010004-abcd","SMC_EX_2ND","B","straight","success",.3,30.),
        ("rpp-arc-A-261208010005-abcd","RPP","A","circle","success",.4,40.),
        ("ey1-str-B-261208010006-abcd","SMC_EY_1ST","B","straight","error",None,None),
    ]
    for name,controller,pose,path,status,e,yaw in cases:
        folder=tmp_path/name
        folder.mkdir()
        (folder/"summary.json").write_text(json.dumps({
            "controller":controller,"path":path,"status":status,
            "start_pose":{"x":0.,"y":0. if pose=="A" else 1.,"yaw_deg":0.}
        }))
        (folder/"batch_group.json").write_text(json.dumps({
            "id":batch_id,"pose":pose,"path":path
        }))
        if e is not None:
            (folder/"series.json").write_text(json.dumps([
                {"sim_s":i*.1,"error_m":e,"heading_error_deg":yaw}
                for i in range(21)
            ]))
    result=service.batch_performance(batch_id,.12)
    assert len(result["groups"])==3
    a=next(g for g in result["groups"] if g["pose"]=="A" and g["path"]=="straight")
    assert len(a["runs"])==3
    assert a["best"]["rmse_m"]==pytest.approx(.1)
    assert a["best"]["ise_m2_s"]==pytest.approx(.02)
    assert a["best"]["heading_rmse_deg"]==pytest.approx(10.)
    assert a["best"]["settling_sim_s"]==pytest.approx(0.)
    b=next(g for g in result["groups"] if g["pose"]=="B")
    assert len(b["runs"])==2
    assert b["best"]["rmse_m"]==pytest.approx(.3)
    assert "settling_sim_s" not in b["best"]
    assert "rmse_m" not in next(r for r in b["runs"] if r["status"]=="error")
    with pytest.raises(ValueError,match="Invalid batch"):
        service.batch_performance("../unsafe")
    with pytest.raises(FileNotFoundError):
        service.batch_performance("missing")
    app=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    assert 'id="batch-performance-panel"' in html
    assert "run.status==='success'&&hasData" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()
    assert "value===group.best[key]" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()


def test_batch_tally_uses_detail_winners_and_case_denominator():
    app=(HERE/"web/app.js").read_text()
    assert "view.append(summary,renderBatchTally(groups))" in app
    assert "if(isBatchMetricBest(run,group,key))" in app
    assert "runs.some(run=>isBatchMetricBest(run,group,key))" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()
    assert "row.score+'/'+maximum" in app
    assert "maximum=groups.length*3" in app
    assert "row.successfulCases+'/'+groups.length" in app
    assert "rows.findIndex(r=>r.score===row.score)+1" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()


def test_tracker_visual_system_and_controller_identity():
    app=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    html=(HERE/"web/index.html").read_text()
    assert '<body class="tracker-lab">' in html
    assert "Saved runs manager" in html
    assert "const CONTROLLER_COLORS=" in app
    assert "groupRunColors.set(row.name,controllerColor(row.summary?.controller,index))" in app
    assert "markController(cell(controllerDisplayName(run.controller)" in app
    assert "markController(cell(controllerDisplayName(row.controller)" in app
    shared_css=(HERE.parent/"planning"/"web"/"style.css").read_text()
    assert "--tracker-control-height:var(--lab-control-height)" in css
    assert "--tracker-radius:var(--lab-radius)" in css
    assert "--lab-control-height:34px" in shared_css
    assert "--lab-radius:6px" in shared_css
    assert ".tracker-lab .comparison-table td.batch-metric-best" in css
    assert 'height:clamp(260px,28vw,410px)' in css
    assert 'aspect-ratio:1/1' in css


def test_compact_tracker_naming():
    app=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    assert "function compactRunLabel(name,summary={},batch=null,withId=false)" in app
    assert "function shortPose(pose)" in app
    assert "['Run','Status','Time (s)','']" in app
    assert "compactRunLabel(row.name,data,row.batch,true)" in app
    assert "['straight','Str'],['circle','Arc']" in app
    assert '>Shared</h2>' in html
    assert "Saved runs manager" in html


def test_python_i4_y2_exact_reaching_identities_and_signed_guard():
    from tracking.carrot import ey_second_control
    cfg=defaults()
    p=cfg["smc_ey_2nd"]
    assert (p["c_y"],p["lam"],p["k_d"],p["k_a"])==(1.0,2.0,1.8,2.0)
    assert p["use_saturation"] is False
    e={"ex":.8,"ey":.18,"etheta":-.21}
    ref={"v_ref":.35,"w_ref":.11}
    measured_v,measured_w=.24,-.2
    for enabled in (False,True):
        p["use_saturation"]=enabled
        result=ey_second_control(e,ref,cfg,measured_v,measured_w,
                                 omega_integral=-.2,update_dt=.01)
        ex,ey,et=(e[k] for k in ("ex","ey","etheta"))
        dey=ref["v_ref"]*math.sin(et)-measured_w*ex
        fy=(ref["v_ref"]*ref["w_ref"]*math.cos(et)-
            2*ref["v_ref"]*measured_w*math.cos(et)+
            measured_w*measured_v-measured_w**2*ey)
        assert result["dey"]==pytest.approx(dey)
        assert result["Fy"]==pytest.approx(fy)
        assert result["s1"]==pytest.approx(dey+p["c_y"]*ey)
        assert result["s2"]==pytest.approx(et+p["lam"]*ex)
        assert result["wdot_cmd"]==pytest.approx(
            (fy+p["c_y"]*dey+result["R1"])/ex)
        assert result["desired_w"]==pytest.approx(-.2+result["wdot_cmd"]*.01)
        assert fy-ex*result["wdot_cmd"]+p["c_y"]*dey==pytest.approx(-result["R1"])
        wcmd,v=result["desired_w"],result["desired_v"]
        s2dot=(ref["w_ref"]+p["lam"]*ref["v_ref"]*math.cos(et)-
               p["lam"]*v+(p["lam"]*ey-1)*wcmd)
        assert s2dot==pytest.approx(-result["R2"])
        assert result["R1"]==pytest.approx(
            p["k_d"]*result["s1"]+
            (p["eta1"]*max(-1.,min(1.,result["s1"]/p["phi1"])) if enabled else 0.))
    for ex in (-.0001,0.,.0001):
        near=ey_second_control({**e,"ex":ex},ref,cfg,measured_v,measured_w,
                               omega_integral=0.,update_dt=.01)
        assert near["regularized"] is True
        assert near["denominator"]==pytest.approx(
            -p["singular_guard"] if ex<0 else p["singular_guard"])
        assert math.isfinite(near["desired_w"])
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    assert 'ey_second_=(variant=="SMC_EY_2ND")' in cpp
    assert 'const double dey=ref.vr*std::sin(etheta)-actual_w*ex' in cpp
    assert 'const double wdot=(Fy+cy_*dey+gx)/denominator' in cpp
    assert 'w_integrator_+=wdot*dt' in cpp
    assert 'w_integrator_=std::clamp(w_integrator_' in cpp
    assert '(ey-1./lambda_y_)*omega+q/lambda_y_' in cpp
    assert 'w_integrator_=std::clamp(velocity.angular.z' in cpp
    assert 'static_cast<double>(singularity_crossings_),requested_wdot};' in cpp
    assert 'surfaces["requested_wdot"]=d[31]' in (HERE/"runner.py").read_text()
    assert "SMC_EY_2ND" in CONTROLLERS


def test_y2_visible_and_math_matches_python_i4():
    app=(HERE/"web/app.js").read_text()
    html=(HERE/"web/index.html").read_text()
    css=(HERE/"web/style.css").read_text()
    formulas=(HERE/"web/math_formulas.js").read_text()
    assert "SMC_EY_2ND:'SMC-y2'" in app
    assert "ey2:'SMC-y2'" in app
    assert 'value="SMC_EY_2ND"' in html
    assert 'id="card-smc_ey_2nd"' in html
    assert "smc_ey_2nd:readExSMC('smc_ey_2nd')" in app
    assert "lateralSecond=mode==='SMC_EY_2ND'" in app
    assert "f.surfaces?.s1" in app
    assert "s1-c*e" in app
    assert "repeat(5,minmax(0,1fr))" in css
    for name in ("ey2-single","ey2-dey","ey2-fy","ey2-wdot",
                 "ey2-coupled","ey2-s2-rate","ey2-v","ey2-guard"):
        assert "'"+name+"':{" in formulas
        assert "'"+name+"'" in app or 'data-formula="'+name+'"' in html
    assert r'\\dot\\omega_d=\\frac{F_y+c_y\\dot e_y+R_1(s_1)}{e_x}' in formulas
    assert r'v_d=v_R\\cos(e_\\theta)+\\frac{\\omega_R}{\\lambda}' in formulas


def test_experiments_group_browser_is_nested_by_batch_then_path_and_pose():
    html=(HERE/"web/index.html").read_text()
    js=(HERE/"web/app.js").read_text()
    css=(HERE/"web/style.css").read_text()
    assert 'id="batch-group-browser"' in html
    assert "return metadata.id+'|'+metadata.pose+'|'+metadata.path;" in js
    assert "batches.set(group.id,{id:group.id,groups:[],runCount:0,successCount:0})" in js
    assert "entry.className='batch-group-batch'" in js
    assert "entry.dataset.batch=batch.id" in js
    assert "entry.open=expanded.has(batch.id)||batch.id===selectedBatch||" in js
    assert "children.className='batch-group-children'" in js
    assert "children.append(button)" in js
    assert "button.onclick=()=>inspectBatchGroup(group.key)" in js
    assert "batch.group" in js
    assert "browser.append(entry)" in js
    assert ".tracker-lab .batch-group-browser{" in css
    assert ".tracker-lab .batch-group-children{" in css
    assert "grid-template-columns:repeat(4,minmax(0,1fr))" in css


def test_analysis_velocity_plots_use_safe_command_and_ground_truth():
    html=(HERE/"web/index.html").read_text()
    app=(HERE/"web/app.js").read_text()
    runner=(HERE/"runner.py").read_text()
    for ident in ("analysis-linear-velocity","analysis-angular-velocity",
                  "analysis-velocity-label"):
        assert 'id="'+ident+'"' in html
    assert "self.safe_command_received=True" in runner
    assert '"v_measured":msg.twist.twist.linear.x' in runner
    assert '"w_measured":msg.twist.twist.angular.z' in runner
    assert '"cmd_v":round(self.last_v,5)' in runner
    assert '"cmd_w":round(self.last_w,5)' in runner
    assert '"actual_v":round(self.last_gt["v_measured"],5)' in runner
    assert '"actual_w":round(self.last_gt["w_measured"],5)' in runner
    assert "Commanded · safe" in app
    assert "Actual · GT" in app
    assert "velocitySeries('cmd_v','v')" in app
    assert "velocitySeries('cmd_w','w')" in app
    assert "velocitySeries('actual_v')" in app
    assert "velocitySeries('actual_w')" in app
    assert "estimated from saved ground-truth poses" in app
    assert "Actual · pose estimate" in app
    assert "const estimatedVelocity=(angular)=>" in app
    assert "plots[6][3]=[-guard,guard]" in app
    assert "plots[7][2].push" in app


def test_velocity_timeline_callbacks_record_actual_and_safe_commands_without_ros():
    import ast
    import time
    from types import SimpleNamespace

    syntax=ast.parse((HERE/"runner.py").read_text())
    funcs={"on_command","on_gt","make_timeline_sample"}
    methods=[node for node in ast.walk(syntax)
             if isinstance(node,ast.FunctionDef) and node.name in funcs]
    assert len(methods)==3
    scope={"time":time,"math":math,"yaw_of":lambda _:0.}
    exec(compile(ast.Module(body=methods,type_ignores=[]),"<velocity callbacks>","exec"),scope)

    fake=SimpleNamespace(
        last_v=0.,last_w=0.,safe_command_received=False,
        last_gt=None,last_gt_wall=0.,gt_count=0,active=True,
        output={"start_sim_s":9.},samples=[],timeline=[],
        tracking_metrics=SimpleNamespace(add=lambda sample:None),
        last_write=time.monotonic(),config={"controller":"SMC_EX_1ST","shared":{}},
        current_phase="follow_path",latest_smc_diag=[0.]*32,
        latest_smc_diag_wall=time.monotonic())
    fake.make_timeline_sample=lambda *a:scope["make_timeline_sample"](fake,*a)
    fake.write_progress=lambda *a:None
    cmd=SimpleNamespace(twist=SimpleNamespace(
        linear=SimpleNamespace(x=.38),angular=SimpleNamespace(z=-.31)))
    scope["on_command"](fake,cmd)
    pose=SimpleNamespace(position=SimpleNamespace(x=.4,y=.1),
        orientation=SimpleNamespace())
    msg=SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=0)),
        pose=SimpleNamespace(pose=pose),
        twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=.33),angular=SimpleNamespace(z=-.27))))
    scope["on_gt"](fake,msg)
    assert len(fake.timeline)==1
    f=fake.timeline[0]
    assert f["t"]==1.
    assert f["velocity"]=={
        "cmd_v":.38,"cmd_w":-.31,"actual_v":.33,"actual_w":-.27}
    assert f["v"]==.38 and f["w"]==-.31  # old replay remains compatible
    assert fake.last_gt["v_measured"]==.33


def test_named_tracker_poses_validate_and_migrate():
    older=defaults()
    older.pop("pose_presets")
    assert validate(older)["pose_presets"]=={}
    saved=defaults()
    saved["pose_presets"]={
        "A":{"x":-0.24,"y":-0.429,"yaw_deg":-106.9},
        "B":{"x":1.0,"y":0.4,"yaw_deg":45.0},
        "AA":{"x":-2.0,"y":1.2,"yaw_deg":180.0},
    }
    assert validate(saved)["pose_presets"]==saved["pose_presets"]
    for invalid in (
        {"a":{"x":0.,"y":0.,"yaw_deg":0.}},
        {"Current":{"x":0.,"y":0.,"yaw_deg":0.}},
        {"A":{"x":8.,"y":0.,"yaw_deg":0.}},
        {"A":{"x":0.,"y":0.,"yaw_deg":float("nan")}},
        {"A":{"x":True,"y":0.,"yaw_deg":0.}},
        {"A":{"x":0.,"y":0.}},
        [],
    ):
        bad=copy.deepcopy(saved)
        bad["pose_presets"]=invalid
        with pytest.raises(ValueError):validate(bad)


def test_tracker_save_roundtrips_named_poses_without_production_write(monkeypatch,tmp_path):
    from tracking import service as tracking_service
    file=tmp_path/"tracking_lab.yaml"
    def save_lab_mock(lab,settings,validator=None):
        assert lab=="tracking"
        data=validator(settings) if validator else settings
        file.write_text(yaml.safe_dump({"settings":data},sort_keys=False))
    def read_lab_mock(lab):
        if not file.exists():return None
        return yaml.safe_load(file.read_text())["settings"]
    monkeypatch.setattr(tracking_service,"save_lab",save_lab_mock)
    monkeypatch.setattr(tracking_service,"read_lab",read_lab_mock)
    lab=TrackingService(run_root=tmp_path)
    cfg=defaults()
    cfg["pose_presets"]={"A":{"x":.4,"y":-.3,"yaw_deg":90.},
                         "B":{"x":-1.,"y":.8,"yaw_deg":-20.}}
    lab.save(cfg)
    assert lab.config()["pose_presets"]==cfg["pose_presets"]
    updated=lab.config()
    del updated["pose_presets"]["A"]
    lab.save(updated)
    assert lab.config()["pose_presets"]=={"B":cfg["pose_presets"]["B"]}
    assert not (tmp_path/"nav2_params.yaml").exists()


def test_tracker_presets_are_wired_to_yaml_and_header_is_left_aligned():
    app=(HERE/"web/app.js").read_text()
    styles=(HERE/"web/style.css").read_text()
    for fragment in (
        "pose_presets:structuredClone(posePresets)",
        "mergeSavedPoses(x.pose_presets||{},posePresets)",
        "setForm(x,{mergeBrowserPresets:true})",
        "setForm(yaml)",
        "await api('/save',readForm())",
    ):
        assert fragment in app
    assert "body.tracker-lab .sidebar{padding-inline:24px}" in styles



def test_tracker_xy_plots_allow_independent_axis_zoom():
    js=(HERE/"web/app.js").read_text()
    layout=js[js.index("function plotLayout("):js.index("function visiblePlot(")]
    assert "scaleanchor" not in "\n".join(line for line in layout.splitlines() if not line.strip().startswith("//"))
    assert "scaleratio" not in layout
    assert "fixedrange:false" in layout
    assert "constrain:'range'" in layout
    assert "dragmode:'zoom'" in (REPO/"tools/labs/shared/plotly_theme.js").read_text()
    assert "scrollZoom:true" in js


def test_trajectory_inspector_has_matched_grid_ticks_with_free_aspect_zoom():
    js=(HERE/"web/app.js").read_text()
    square=js[js.index("function trajectoryGridLayout("):
              js.index("function visiblePlot(")]
    assert "scaleanchor" not in square
    assert "scaleratio" not in square
    assert "layout.xaxis.tick0=layout.yaxis.tick0=0" in square
    assert "layout.xaxis.dtick=layout.yaxis.dtick=" in square
    assert "const span=Math.max(" in square
    assert "const rough=span/8" in square
    assert "const step=(ratio<=1?1:ratio<=2?2:ratio<=5?5:10)*power" in square
    assert "'xaxis.dtick':step,'yaxis.dtick':step" in square
    assert "layout=trajectoryGridLayout(plotLayout('X (m)','Y (m)',true))" in js
    assert "if(graph.id==='timeline-map')syncTrajectoryGrid(graph);" in js
    # Preserve the separate free-aspect viewport for the live Tracker map.
    assert "renderPlot(graph,data,{...plotLayout('X (m)','Y (m)',true)" in js


def test_smc_carrot_uses_nearest_projection_without_forced_path_start():
    cpp=(REPO/"src/scrobot_tracker_controller/src/smc_controller.cpp").read_text()
    arc=reference("circle")
    assert arc[0]==pytest.approx((0.,0.))
    assert math.dist(arc[0],arc[-1])>1.0
    assert max(y for _,y in arc)==pytest.approx(6.,abs=.001)
    assert max(x for x,_ in arc)==pytest.approx(3.,abs=.001)
    near_end=arc[-1]
    assert projection(arc,*near_end)["s"]>cumulative(arc)[-1]-.1
    assert "start_acquired_" not in cpp
    assert "const double near_s=nearestS(x,y);" in cpp
    assert "Reference ref=carrot(x,y,near_s);" in cpp
    assert "const bool at_goal=goal_dist<=stop_radius && stop_radius>0.0;" in cpp


def test_tracker_group_scoreboard_is_group_first_3_2_1():
    app=(HERE/"web/app.js").read_text()
    assert "function groupControllerPlacements(group)" in app
    assert "function batchMetricTally(groups)" in app
    assert "row.score+=placement.points" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()
    assert "row.podium[placement.place-1]++" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()
    assert "const placements=groupControllerPlacements(group,BATCH_METRICS)" in (REPO/"tools/labs/shared/batch_scorecard.js").read_text()
    assert "column('Podium',3)" in app
    assert "column('Total pts',1,2)" in app
