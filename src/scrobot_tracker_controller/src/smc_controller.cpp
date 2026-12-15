// SCROBOT SMC-1s Legacy, Python e_x 1st order (II.2), and
// e_x 2nd order (I.3) from hai-hachi/smc/smc_lab/study.py.
// All three share the same robot-centered PP-circle reference generator.
// Nominal carrot (vR,wR) is NOT guaranteed to be the actual carrot derivative.
// Nav2 + physical wheel speed limiting invalidate ideal reaching identities.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace scrobot_tracker_controller
{
// Defaults match scrobot_description/urdf/scrobot.urdf.xacro (0.050 m
// radius and 0.420 m wheel-centre separation). Physical limits are
// injected from that URDF by tracking/configuration.py at every lab run.
constexpr double kWheelHalfBase=0.21;
constexpr double kWheelRadius=0.050;
constexpr double kWheelMaxRpm=100.0;
constexpr double kWheelRatedMps=0.5235987755982988;
constexpr double kPi=3.1415926535897932384626433832795;
constexpr double kWheelRpmMps=kWheelRadius*2*kPi*kWheelMaxRpm/60.0;
constexpr double kMaxWheelMps=kWheelRpmMps<kWheelRatedMps?
  kWheelRpmMps:kWheelRatedMps;
constexpr double kEps=1e-9;
double wrap(double a) {return std::atan2(std::sin(a),std::cos(a));}
double sat(double x) {return std::clamp(x,-1.0,1.0);}
// Braking estimate for diagnostics and terminal heading only.
double headingStoppingAngle(double omega,double accel,double period)
{
  return omega*period+omega*std::abs(omega)/(2.*accel);
}
double headingSpeedLimit(double error,double accel,double period)
{
  const double distance=std::abs(error);
  // Stable positive root of w*T + w^2/(2*a) = |error|.
  return 2.*accel*distance/
    (std::sqrt(accel*accel*period*period+2.*accel*distance)+accel*period);
}
bool initialHeadingHandoffReady(double error,double tolerance)
{
  // Angle-only handoff: no speed gate, braking prediction or dwell.
  return std::abs(error)<=tolerance;
}
double yawOf(const geometry_msgs::msg::Quaternion &q)
{
  return std::atan2(2.0*(q.w*q.z+q.x*q.y),1.0-2.0*(q.y*q.y+q.z*q.z));
}
struct Position {double x=0,y=0;};
struct Reference {
  Position p;
  double yaw=0,kappa=0,vr=0,wr=0,s=0;
  bool fallback=false;
};
class SMCController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> /*tf*/,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> /*costmap*/) override
  {
    node_=parent.lock();
    if(!node_) throw std::runtime_error("SMC parent node unavailable");
    name_=name;
    // Main Navigation2 retains the FollowPath controller ID expected by
    // its behavior trees. In that alias, select the SMC variant explicitly.
    // Tracker Lab instances continue to infer their variants from IDs.
    std::string variant=name_;
    if(name_=="FollowPath") {
      nav2_util::declare_parameter_if_not_declared(
        node_,name_+".smc_variant",rclcpp::ParameterValue(std::string("SMC_1S")));
      variant=node_->get_parameter(name_+".smc_variant").as_string();
    }
    // Legacy production FollowPath remains readable until republished.
    // It is not an available Tracker Lab controller.
    one_surface_=(name_=="FollowPath" && variant=="SMC_1S");
    ey_first_=(variant=="SMC_EY_1ST");
    ey_second_=(variant=="SMC_EY_2ND");
    ex_first_=(variant=="SMC_EX_1ST");
    ex_second_=(variant=="SMC_EX_2ND");
    if(!one_surface_ && !ey_first_ && !ey_second_ && !ex_first_ && !ex_second_)
      throw std::runtime_error("Unknown SMC plugin variant: "+variant+
        " (controller "+name_+"). Rebuild scrobot_tracker_controller and source install/setup.bash; "+
        "supported Tracker IDs: SMC_EY_1ST, SMC_EY_2ND, SMC_EX_1ST, SMC_EX_2ND.");
    auto param=[this](const std::string &key,double value) {
      nav2_util::declare_parameter_if_not_declared(
        node_,name_+"."+key,rclcpp::ParameterValue(value));
      return node_->get_parameter(name_+"."+key).as_double();
    };
    auto boolparam=[this](const std::string &key,bool value) {
      nav2_util::declare_parameter_if_not_declared(
        node_,name_+"."+key,rclcpp::ParameterValue(value));
      return node_->get_parameter(name_+"."+key).as_bool();
    };
    // The physical envelope is shared with RPP's command router. Read
    // the actual URDF geometry propagated by the generated Nav2 YAML.
    wheel_half_base_=param("wheel_separation_m",2*kWheelHalfBase)/2;
    const double wheel_radius=param("wheel_radius_m",kWheelRadius);
    const double wheel_rpm=param("wheel_max_rpm",kWheelMaxRpm);
    const double rated_wheel_mps=param("rated_wheel_max_mps",kWheelRatedMps);
    wheel_max_mps_=std::min(rated_wheel_mps,
      2*kPi*wheel_radius*wheel_rpm/60.0);
    vr_nominal_=param("linear_speed",.40);
    lookahead_=param("lookahead_radius_m",.60);
    // Old YAML curvature window is accepted but no longer used.
    (void)param("curvature_window_m",.14);
    if(ey_first_ || ey_second_ || ex_first_ || ex_second_) {
      // Python smc_lab.study.controller_command: II.3, I.4, II.2, I.3.
      lambda_y_=param("lam",2.0);
      if(ex_second_)cx_=param("c_x",1.0);
      if(ey_second_)cy_=param("c_y",1.0);
      ks_=param((ey_second_||ex_second_)?"k_a":"k_s",2.0);
      kx_=param(ey_first_?"k_y":((ey_second_||ex_second_)?"k_d":"k_x"),
                (ey_second_||ex_second_)?1.8:1.2);
      // All full-SMC variants always regularize denominators near zero.
      // Keep the legacy YAML key accepted but never let it disable safety.
      if(ey_first_) (void)boolparam("ignore_singularity",true);
      etax_=param("eta1",.3);phix_=param("phi1",.2);
      eta_=param("eta2",.3);phi_=param("phi2",.2);
      use_saturation_=boolparam("use_saturation",false);
      singular_guard_=param("singular_guard",.01);
    } else {
      lambda_y_=param("lambda_y",2.5);
      lambda_x_=param("lambda_x",.6);
      ks_=param("k_s",1.2);kx_=param("k_x",.8);
      eta_=param("eta",.40);phi_=param("phi",.30);
      etax_=param("eta_x",.25);phix_=param("phi_x",.30);
      use_saturation_=boolparam("use_saturation",true);
      singular_guard_=param("singular_guard",.06);
    }
    // Heading assistance is part of the same FollowPath control loop.
    initial_enabled_=boolparam("heading_initial_enabled",false);
    terminal_enabled_=boolparam("heading_terminal_enabled",false);
    initial_tol_=param("heading_initial_tolerance_rad",15.*kPi/180.);
    terminal_tol_=param("heading_terminal_tolerance_rad",9.17*kPi/180.);
    initial_gain_=param("heading_initial_gain",2.);
    terminal_gain_=param("heading_terminal_gain",2.);
    initial_phi_=param("heading_initial_boundary_rad",.15);
    terminal_phi_=param("heading_terminal_boundary_rad",.10);
    initial_eta_=param("heading_initial_switch_radps",.20);
    terminal_eta_=param("heading_terminal_switch_radps",.20);
    const double requested_max_angular=param("max_angular_cmd",1.50);
    if(!std::isfinite(wheel_half_base_) || wheel_half_base_<=0 ||
       !std::isfinite(wheel_max_mps_) || wheel_max_mps_<=0)
      throw std::runtime_error("Invalid physical differential-drive wheel limits");
    max_angular_=std::min(requested_max_angular,
                          wheel_max_mps_/wheel_half_base_);
    // Per-controller tuning may be more conservative, never faster than
    // 100 RPM reached in 0.25 s. The final command_router still enforces
    // the *coupled per-wheel* acceleration envelope for all controllers.
    const double wheel_accel=wheel_max_mps_/0.25;
    accel_linear_=std::min(param("max_linear_accel",1.0),wheel_accel);
    accel_angular_=std::min(
      param("max_angular_accel",2.0),wheel_accel/wheel_half_base_);
    // Independently computed 100-RPM maxima can differ by one ULP
    // (rated_wheel_max_mps vs wheel radius * RPM). Accept physically
    // identical boundary values, then clamp to the actual wheel bound.
    auto require_positive=[this](const char *key,double value) {
      if(!std::isfinite(value) || value<=0.0)
        throw std::runtime_error("Invalid full SMC tuning parameter "+
          name_+"."+key+"="+std::to_string(value)+": must be finite and > 0");
    };
    auto require_nonnegative=[this](const char *key,double value) {
      if(!std::isfinite(value) || value<0.0)
        throw std::runtime_error("Invalid full SMC tuning parameter "+
          name_+"."+key+"="+std::to_string(value)+": must be finite and >= 0");
    };
    require_positive("linear_speed",vr_nominal_);
    if(vr_nominal_>wheel_max_mps_+kEps)
      throw std::runtime_error("Invalid full SMC tuning parameter "+
        name_+".linear_speed="+std::to_string(vr_nominal_)+
        ": exceeds wheel limit "+std::to_string(wheel_max_mps_));
    vr_nominal_=std::min(vr_nominal_,wheel_max_mps_);
    require_positive("lookahead_radius_m",lookahead_);
    require_positive("heading_initial_tolerance_rad",initial_tol_);
    require_positive("heading_terminal_tolerance_rad",terminal_tol_);
    if(initial_tol_>kPi || terminal_tol_>kPi)
      throw std::runtime_error("Heading tolerance cannot exceed pi radians");
    require_positive("heading_initial_gain",initial_gain_);
    require_positive("heading_terminal_gain",terminal_gain_);
    require_positive("heading_initial_boundary_rad",initial_phi_);
    require_positive("heading_terminal_boundary_rad",terminal_phi_);
    require_nonnegative("heading_initial_switch_radps",initial_eta_);
    require_nonnegative("heading_terminal_switch_radps",terminal_eta_);
    require_positive("lambda_y/lam",lambda_y_);
    if(ey_second_)require_positive("c_y",cy_);
    require_nonnegative("lambda_x",lambda_x_);
    require_positive("k_s/k_a",ks_);
    require_positive("k_x/k_d",kx_);
    require_nonnegative("eta/eta2",eta_);
    require_nonnegative("eta_x/eta1",etax_);
    require_positive("phi/phi2",phi_);
    require_positive("phi_x/phi1",phix_);
    require_positive("singular_guard",singular_guard_);
    require_positive("max_angular_cmd",requested_max_angular);
    require_positive("bounded max_angular_cmd",max_angular_);
    require_positive("max_linear_accel",accel_linear_);
    require_positive("max_angular_accel",accel_angular_);

    carrot_pub_=node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/tracker/smc_carrot",10);
    diagnostics_pub_=node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/tracker/smc_diagnostics",10);
    reset();
  }
  void cleanup() override {
    plan_.poses.clear();lengths_.clear();node_.reset();
    carrot_pub_.reset();diagnostics_pub_.reset();
  }
  void activate() override {
    if(carrot_pub_)carrot_pub_->on_activate();
    if(diagnostics_pub_)diagnostics_pub_->on_activate();
  }
  void deactivate() override {
    if(carrot_pub_)carrot_pub_->on_deactivate();
    if(diagnostics_pub_)diagnostics_pub_->on_deactivate();
  }
  void reset() override {
    last_path_s_=-1.;
    start_acquired_=false;
    last_d_=std::numeric_limits<double>::quiet_NaN();
    last_command_stamp_=-1.;
    last_v_=0.;last_w_=0.;
    v_integrator_=0.;
    w_integrator_=0.;
    initial_done_=!initial_enabled_;
    previous_phase_=0;
  }
  void setPlan(const nav_msgs::msg::Path &path) override
  {
    if(path.poses.size()<2)
      throw std::runtime_error("SMC requires at least two path positions");
    plan_=path;
    lengths_.assign(plan_.poses.size(),0.0);
    for(size_t i=1;i<plan_.poses.size();++i) {
      const auto a=position(i-1),b=position(i);
      lengths_[i]=lengths_[i-1]+std::hypot(b.x-a.x,b.y-a.y);
    }
    if(lengths_.back()<kEps)
      throw std::runtime_error("SMC reference path has zero length");
    reset();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::Twist &velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    if(plan_.poses.size()<2)
      throw std::runtime_error("SMC plan not initialized");
    const double x=pose.pose.position.x,y=pose.pose.position.y;
    const double theta=yawOf(pose.pose.orientation);
    const auto goal=position(plan_.poses.size()-1);
    const double goal_dist=std::hypot(goal.x-x,goal.y-y);
    auto now=node_->now();
    geometry_msgs::msg::TwistStamped command;
    command.header.stamp=now;
    command.header.frame_id="base_footprint";

    // Do not let a nearby late arc segment hijack the initial reference.
    // Every fresh path first drives toward its actual first waypoint.
    // Only after reaching the path origin do we enable the regular
    // nearest-segment projection and forward PP-circle intersections.
    const auto start=position(0);
    if(!start_acquired_ && std::hypot(x-start.x,y-start.y)<=.12) {
      start_acquired_=true;
      last_path_s_=0.;
    }
    const double near_s=start_acquired_?nearestS(x,y):0.;
    Reference ref=carrot(x,y,near_s);
    if(!start_acquired_) {
      ref.p=start;
      ref.s=0.;
      ref.yaw=std::atan2(start.y-y,start.x-x);
      ref.vr=vr_nominal_*speed_ratio_;
      ref.wr=0.;
      ref.kappa=0.;
      ref.fallback=true;
    }
    // Do not stop outside Nav2's actual XY acceptance zone. The old
    // fixed 0.14 m cutoff could stall at a goal tolerance of 0.12 m.
    // Read tolerances without calling isGoalReached (which may mutate
    // the stateful goal checker). Leave a small margin for odom noise.
    geometry_msgs::msg::Pose goal_tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    const bool valid_goal_tolerance=goal_checker &&
      goal_checker->getTolerances(goal_tolerance,velocity_tolerance) &&
      std::isfinite(goal_tolerance.position.x) &&
      std::isfinite(goal_tolerance.position.y) &&
      goal_tolerance.position.x>0.0 && goal_tolerance.position.y>0.0;
    const double stop_radius=valid_goal_tolerance?
      (terminal_enabled_?1.0:.95)*std::min(goal_tolerance.position.x,goal_tolerance.position.y):0.0;
    const bool at_goal=start_acquired_ &&
      goal_dist<=stop_radius && stop_radius>0.0;
    // Phase codes: 0 main, 1 initial SMC, 2 terminal SMC, 3 legacy
    // endpoint P alignment (only when terminal SMC is disabled).
    int phase=0;
    double heading_tolerance=0.;
    const double actual_v=velocity.linear.x;
    const double actual_w=velocity.angular.z;
    // Tracker's main controller is scheduled at 25 sim Hz. Use the
    // observed elapsed interval too if a control cycle was delayed.
    const double t_now=now.seconds();
    const double heading_period=last_command_stamp_>=0 && t_now>last_command_stamp_?
      std::max(.04,std::min(.5,t_now-last_command_stamp_)):.04;
    const double bearing_dx=ref.p.x-x,bearing_dy=ref.p.y-y;
    // Bearing of the actual PP carrot, NOT its reference tangent.
    const double bearing=std::hypot(bearing_dx,bearing_dy)>kEps?
      std::atan2(bearing_dy,bearing_dx):ref.yaw;
    const double bearing_error=wrap(bearing-theta);
    const double bearing_stop_error=bearing_error-
      headingStoppingAngle(actual_w,accel_angular_,heading_period);
    if(at_goal) {
      initial_done_=true;
      phase=terminal_enabled_?2:3;
      ref.p=goal;
      ref.yaw=yawOf(plan_.poses.back().pose.orientation);
      heading_tolerance=terminal_tol_;
    } else if(!initial_done_) {
      if(initialHeadingHandoffReady(bearing_error,initial_tol_)) {
        // Continue directly to the main law in THIS cycle. Preserve
        // last_v_, last_w_ and time; the physical limiter smooths handoff.
        initial_done_=true;
      } else {
        phase=1;
        ref.yaw=bearing;
        heading_tolerance=initial_tol_;
      }
    }
    if(phase==0 && previous_phase_!=0) {
      // Reinitialize only the dynamic SMC state from the actual velocity.
      // Do not reset acceleration history or the path progress.
      last_d_=std::numeric_limits<double>::quiet_NaN();
      v_integrator_=std::clamp(velocity.linear.x,-wheel_max_mps_,wheel_max_mps_);
      w_integrator_=std::clamp(velocity.angular.z,-max_angular_,max_angular_);
    }
    previous_phase_=phase;
    if(phase!=0) {ref.vr=0.;ref.wr=0.;ref.kappa=0.;}
    const double dx=ref.p.x-x,dy=ref.p.y-y;
    const double ex=std::cos(theta)*dx+std::sin(theta)*dy;
    const double ey=-std::sin(theta)*dx+std::cos(theta)*dy;
    const double etheta=wrap(ref.yaw-theta);
    const double D=(ey_first_||ey_second_)?ex:1.0+lambda_y_*ex;
    double denominator=D;
    bool regularized=false;
    // II.3 and I.4 are singular at e_x=0. The endpoint handoff is
    // allowed only inside the active goal tolerance; it is not inversion.
    if(phase==0) {
      // Match Python's opt-in guarded continuation, now always enabled.
      // A sign crossing is counted even if both samples are outside the
      // guard; the inverse still uses the current signed denominator.
      const bool crossing=std::isfinite(last_d_) && D*last_d_<0.0;
      const bool near=std::abs(D)<singular_guard_;
      if(near) {
        denominator=std::copysign(singular_guard_,D==0.0?1.0:D);
      }
      regularized=near || crossing;
      if(regularized) {
        ++singularity_events_;
        if(near) ++singularity_clamps_;
        if(crossing) ++singularity_crossings_;
      }
      last_d_=D;
    }

    // All full SMC inversions use the guarded denominator; physical
    // wheel/acceleration clamps below remain active separately.
    // The two Python ex controllers share the angular inversion.
    // I.4 instead integrates angular acceleration and uses direct v.
    // Legacy one-surface remains independent and unchanged.
    const double dex=ref.vr*std::cos(etheta)-actual_v+actual_w*ey;
    const double dey=ref.vr*std::sin(etheta)-actual_w*ex;
    const double deth=ref.wr-actual_w;
    const double s2=etheta+lambda_y_*((ey_first_||ey_second_)?ex:ey);
    const double s1=one_surface_?s2+lambda_x_*ex:
      (ey_first_?ey:(ey_second_?dey+cy_*ey:(ex_second_?dex+cx_*ex:ex)));
    const double angular_s=one_surface_?s1:s2;
    const double longitudinal_s=one_surface_?ex:s1;
    const double gx=kx_*longitudinal_s+
      (use_saturation_?etax_*sat(longitudinal_s/phix_):0.0);
    const double q=ks_*angular_s+
      (use_saturation_?eta_*sat(angular_s/phi_):0.0);
    double omega=0.,v=0.,requested_wdot=0.;
    if(phase==1) {
      omega=initial_gain_*etheta+initial_eta_*sat(etheta/initial_phi_);
    } else if(phase==2) {
      omega=terminal_gain_*etheta+terminal_eta_*sat(etheta/terminal_phi_);
    } else if(phase==3) {
      // Existing endpoint behaviour for the optional-SMC-off case.
      omega=2.*etheta;
    } else if(ey_first_) {
      // II.3: R1 acts on e_y, R2 on e_theta + lambda*e_x.
      omega=(ref.vr*std::sin(etheta)+gx)/denominator;
      v=ref.vr*std::cos(etheta)+ref.wr/lambda_y_+
        (ey-1.0/lambda_y_)*omega+q/lambda_y_;
    } else if(!ey_second_) {
      omega=(ref.wr+lambda_y_*ref.vr*std::sin(etheta)+
             q-(one_surface_?lambda_x_*gx:0.0))/denominator;
    }
    if(phase==0 && ey_second_) {
      // Python I.4 (e_y second order): integrate omega_dot, command v
      // directly. F_y is the second-order lateral error drift term.
      const double Fy=ref.vr*ref.wr*std::cos(etheta)-
                      2.*ref.vr*actual_w*std::cos(etheta)+
                      actual_w*actual_v-actual_w*actual_w*ey;
      const double wdot=(Fy+cy_*dey+gx)/denominator;
      requested_wdot=wdot;
      const double dt=last_command_stamp_>=0 && t_now>last_command_stamp_?
        std::min(.5,t_now-last_command_stamp_):0.;
      w_integrator_+=wdot*dt;
      // Same integration and motor-rated angular bounds as Python I.4.
      w_integrator_=std::clamp(w_integrator_,
          -wheel_max_mps_/wheel_half_base_,wheel_max_mps_/wheel_half_base_);
      omega=w_integrator_;
      v=ref.vr*std::cos(etheta)+ref.wr/lambda_y_+
        (ey-1./lambda_y_)*omega+q/lambda_y_;
    }
    if(phase==0 && ex_second_) {
      // Faithful Python I.3: direct omega, integrated commanded v_dot.
      // Reaching term R2'(s2) is piecewise k_a+eta2/phi2 inside
      // the enabled boundary layer, k_a outside it.
      const double r2prime=ks_+
        ((use_saturation_ && std::abs(s2/phi_)<1.)?eta_/phi_:0.);
      const double dw_alg=(lambda_y_*ref.vr*std::cos(etheta)*deth-
                          r2prime*q-lambda_y_*omega*dex)/denominator;
      const double fx=-ref.vr*ref.wr*std::sin(etheta)+
                      2*ref.vr*actual_w*std::sin(etheta)-
                      actual_w*actual_w*ex;
      const double vdot=fx+ey*dw_alg+cx_*dex+gx;
      const double t=node_->now().seconds();
      const double dt=(last_command_stamp_>=0 && t>last_command_stamp_)?
        std::min(.5,t-last_command_stamp_):0.;
      v_integrator_+=vdot*dt;
      // The Python study clips the integrator under physical limits.
      v_integrator_=std::clamp(v_integrator_,-wheel_max_mps_,wheel_max_mps_);
      v=v_integrator_;
    } else if(phase==0 && !ey_first_ && !ey_second_) {
      v=ref.vr*std::cos(etheta)+ey*omega+gx;
    }
    if(!std::isfinite(v) || !std::isfinite(omega))
      throw std::runtime_error("Nonfinite full SMC velocity command: "+name_);
    const double desired_v=v,desired_w=omega;
    double heading_speed_cap=0.;
    if(phase==2) {
      // Terminal braking remains unchanged. Initial heading uses its
      // reaching law directly, with the shared physical limits below.
      heading_speed_cap=std::min(max_angular_,
        headingSpeedLimit(etheta,accel_angular_,heading_period));
      omega=std::clamp(omega,-heading_speed_cap,heading_speed_cap);
    }
    // Preserve the sign chosen by the SMC law. Initial/terminal heading
    // phases still request v=0; both travel directions obey motor limits.
    v=std::clamp(v,-wheel_max_mps_*speed_ratio_,wheel_max_mps_*speed_ratio_);
    omega=std::clamp(omega,-max_angular_,max_angular_);

    // SMC-specific rate preferences happen AFTER the full-law requests.
    // The shared 100 sim-Hz command router subsequently bounds changes
    // of each wheel to <= 400 RPM/s regardless of combined v/omega motion.
    const double t=now.seconds();
    if(last_command_stamp_>=0 && t>last_command_stamp_) {
      const double dt=std::min(.5,t-last_command_stamp_);
      v=std::clamp(v,last_v_-accel_linear_*dt,last_v_+accel_linear_*dt);
      omega=std::clamp(omega,last_w_-accel_angular_*dt,
                          last_w_+accel_angular_*dt);
    }
    // Left/right wheel speeds = v +/- (wheel_separation/2)*omega.
    // This coupled bound enforces *both* motor RPM ratings at once.
    const double wheel_demand=std::abs(v)+wheel_half_base_*std::abs(omega);
    if(wheel_demand>wheel_max_mps_) {
      const double factor=wheel_max_mps_/wheel_demand;
      v*=factor;omega*=factor;
    }
    last_v_=v;last_w_=omega;last_command_stamp_=t;
    command.twist.linear.x=v;
    command.twist.angular.z=omega;

    geometry_msgs::msg::PoseStamped cp;
    cp.header.frame_id="odom";cp.header.stamp=now;
    cp.pose.position.x=ref.p.x;cp.pose.position.y=ref.p.y;
    cp.pose.orientation.z=std::sin(ref.yaw/2);
    cp.pose.orientation.w=std::cos(ref.yaw/2);
    carrot_pub_->publish(cp);
    // Field order matches tracking/runner.py; this is the *actual* carrot
    // used by SMC and nominal (not measured) vR,wR at each control cycle.
    std_msgs::msg::Float64MultiArray diag;
    diag.data={ref.p.x,ref.p.y,ref.yaw,ref.vr,ref.wr,
      ex,ey,etheta,s1,s2,D,gx,q,lookahead_,
      ref.fallback?1.0:0.0,desired_v,desired_w,ref.kappa,
      regularized?1.0:0.0,at_goal?1.0:0.0,
      static_cast<double>(phase),heading_tolerance,now.seconds(),
      bearing,bearing_error,bearing_stop_error,actual_w,heading_speed_cap,
      static_cast<double>(singularity_events_),
      static_cast<double>(singularity_clamps_),
      static_cast<double>(singularity_crossings_),requested_wdot};
    diagnostics_pub_->publish(diag);
    return command;
  }

  void setSpeedLimit(const double &limit,const bool &percentage) override
  {
    speed_ratio_=percentage?std::clamp(limit/100.0,0.0,1.0):
      std::clamp(limit/std::max(vr_nominal_,.01),0.0,1.0);
  }

private:
  Position position(size_t i) const {
    const auto &p=plan_.poses[i].pose.position;
    return {p.x,p.y};
  }
  Position sample(double s) const {
    s=std::clamp(s,0.,lengths_.back());
    const auto i=std::lower_bound(lengths_.begin()+1,lengths_.end(),s);
    const size_t k=std::min(static_cast<size_t>(i-lengths_.begin()),
                            lengths_.size()-1);
    const auto a=position(k-1),b=position(k);
    const double span=lengths_[k]-lengths_[k-1];
    const double t=span>kEps?(s-lengths_[k-1])/span:0.0;
    return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)};
  }
  double nearestS(double x,double y)
  {
    double minDist=std::numeric_limits<double>::infinity();
    double best=0.;
    for(size_t i=0;i+1<lengths_.size();++i) {
      const auto a=position(i),b=position(i+1);
      const double dx=b.x-a.x,dy=b.y-a.y,span=dx*dx+dy*dy;
      if(span<1e-12)continue;
      const double t=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/span,0.,1.);
      const double s=lengths_[i]+t*std::sqrt(span);
      if(last_path_s_>=0 && (s<last_path_s_-.25 || s>last_path_s_+1.15))
        continue;
      const double dist=std::hypot(x-(a.x+t*dx),y-(a.y+t*dy));
      if(dist<minDist) {minDist=dist;best=s;}
    }
    if(!std::isfinite(minDist)) {
      last_path_s_=-1.;return nearestS(x,y);
    }
    last_path_s_=std::max(last_path_s_,best);
    return best;
  }
  Reference carrot(double x,double y,double nearest)
  {
    Reference ref;
    ref.s=nearest;
    ref.fallback=true;
    // Exact first forward path/circle intersection on polyline segments.
    // Start the search at the robot projection; never choose a point behind it.
    bool found=false;
    for(size_t i=0;i+1<lengths_.size();++i) {
      if(lengths_[i+1]<=nearest+1e-8)continue;
      const double lo=std::max(nearest,lengths_[i]);
      const double hi=lengths_[i+1];
      const auto a=sample(lo),b=sample(hi);
      const double dx=b.x-a.x,dy=b.y-a.y;
      const double ox=a.x-x,oy=a.y-y;
      const double aa=dx*dx+dy*dy;
      if(aa<1e-14)continue;
      const double bb=ox*dx+oy*dy;
      const double cc=ox*ox+oy*oy-lookahead_*lookahead_;
      const double disc=bb*bb-aa*cc;
      if(disc< -1e-12)continue;
      const double root=std::sqrt(std::max(0.,disc));
      for(double candidate:{(-bb-root)/aa,(-bb+root)/aa}) {
        if(candidate< -1e-8 || candidate>1.+1e-8)continue;
        const double s=lo+std::clamp(candidate,0.,1.)*(hi-lo);
        if(s>nearest+1e-7 && (!found||s<ref.s)) {
          ref.s=s;ref.fallback=false;found=true;
        }
      }
    }
    if(!found) {
      auto end=position(plan_.poses.size()-1);
      if(std::hypot(end.x-x,end.y-y)<lookahead_+1e-7)
        ref.s=lengths_.back();
    }
    ref.p=sample(ref.s);
    // Circle through the actual interpolated carrot and path waypoints
    // P[i-2], P[i+2]. Here i is the closest waypoint to the carrot in
    // arc length. This is waypoint-index based, NOT a metric-width window.
    // The carrot itself remains the exact forward path/circle intersection.
    const size_t last=plan_.poses.size()-1;
    const auto upper=std::lower_bound(lengths_.begin(),lengths_.end(),ref.s);
    size_t i=static_cast<size_t>(upper-lengths_.begin());
    if(i>0 && i<lengths_.size() &&
       ref.s-lengths_[i-1]<=lengths_[i]-ref.s) --i;
    i=std::min(i,last);
    const size_t before=i>=2?i-2:0;
    const size_t after=std::min(i+2,last);
    const auto a=position(before),b=ref.p,c=position(after);
    const double abx=b.x-a.x,aby=b.y-a.y;
    const double bcx=c.x-b.x,bcy=c.y-b.y;
    const double acx=c.x-a.x,acy=c.y-a.y;
    const double den=std::hypot(abx,aby)*std::hypot(bcx,bcy)*
                     std::hypot(acx,acy);
    // Signed circumcircle curvature: 2 * oriented cross / side product.
    // Collinear/repeated points have zero fitted curvature.
    ref.kappa=den>1e-12?2*(abx*acy-aby*acx)/den:0.;
    ref.yaw=std::atan2(acy,acx);
    const double length=lengths_.back();
    if(std::hypot(acx,acy)<1e-12) {
      // At a degenerate endpoint, use the local tangent instead.
      const auto p0=sample(std::max(0.,ref.s-.01)),
                 p1=sample(std::min(length,ref.s+.01));
      ref.yaw=std::atan2(p1.y-p0.y,p1.x-p0.x);
    }
    const double remaining=std::max(0.,length-nearest);
    ref.vr=vr_nominal_*speed_ratio_*
      std::min(1.0,remaining/.75);
    if(remaining<=.025)ref.vr=0.;
    ref.wr=ref.vr*ref.kappa;
    return ref;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  bool one_surface_=true,ey_first_=false,ey_second_=false,ex_first_=false,ex_second_=false,use_saturation_=true;
  // Lifetime counters are monotonic for this controller instance.
  std::uint64_t singularity_events_=0,singularity_clamps_=0,singularity_crossings_=0;
  bool initial_enabled_=false,terminal_enabled_=false,initial_done_=true;
  bool start_acquired_=false;  // Set only after physically reaching path[0].
  int previous_phase_=0;
  double initial_tol_{15.*kPi/180.},terminal_tol_{9.17*kPi/180.};
  double initial_gain_{2.},terminal_gain_{2.},initial_phi_{.15},terminal_phi_{.10};
  double initial_eta_{.20},terminal_eta_{.20};
  nav_msgs::msg::Path plan_;
  std::vector<double> lengths_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr carrot_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr diagnostics_pub_;
  double last_path_s_{-1.},last_d_{std::numeric_limits<double>::quiet_NaN()};
  double last_command_stamp_{-1.},last_v_{0.},last_w_{0.};
  double speed_ratio_{1.},vr_nominal_{.40};
  double wheel_half_base_{kWheelHalfBase},wheel_max_mps_{kMaxWheelMps};
  double lookahead_{.60};
  double cx_{1.0},cy_{1.0},v_integrator_{0.0},w_integrator_{0.0};
  double lambda_y_{2.5},lambda_x_{.6},ks_{1.2},kx_{.8};
  double eta_{.4},phi_{.3},etax_{.25},phix_{.3};
  double singular_guard_{.06},max_angular_{1.5};
  double accel_linear_{1.0},accel_angular_{2.0};
};
} // namespace scrobot_tracker_controller

PLUGINLIB_EXPORT_CLASS(
  scrobot_tracker_controller::SMCController,
  nav2_core::Controller)
