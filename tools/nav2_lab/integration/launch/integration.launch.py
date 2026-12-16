"""Physical Nav2 integration stack: calibrated court + three planners + RPP/SMC.

Combines the actual Planner Lab costmap and the Tracker Lab's calibrated
gz_ros2_control drivetrain, pose feedback, wheel limiter and ROS-clock Nav2.
"""
import os
import sys
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE=Path(__file__).resolve().parents[1]
LAB=HERE.parent
TRACKER=LAB/"tracking"
PLANNER=LAB/"planning"


def generate_launch_description():
    names=("world","nav2_params","controller_params","pose_file",
           "map_status_file","monitor_file","robot_x","robot_y","robot_yaw",
           "ground_truth_rate_hz","enable_motor_response","tau_left","tau_right",
           "gain_left","gain_right","motor_max_rpm","motor_accel_rpmps",
           "drive_contact_mu","caster_contact_mu","wheel_joint_damping",
           "wheel_collision_width","drive_slip1","drive_slip2")
    v={name:LaunchConfiguration(name) for name in names}
    sim_share=get_package_share_directory("scrobot_simulation")
    sim_prefix=get_package_prefix("scrobot_simulation")
    desc_share=get_package_share_directory("scrobot_description")
    gz_share=get_package_share_directory("ros_gz_sim")
    resources=[
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH",os.path.dirname(desc_share)),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH",os.path.join(sim_share,"models")),
        AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH",os.path.join(sim_prefix,"lib")),
    ]
    sim=IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(gz_share,"launch","gz_sim.launch.py")),
        launch_arguments={"gz_args":["-r -s -v 3 ",v["world"]],
                          "on_exit_shutdown":"true"}.items())
    bridge=Node(package="ros_gz_bridge",executable="parameter_bridge",
                name="integration_bridge",output="screen",
                parameters=[{"config_file":str(TRACKER/"config/bridge.yaml")}])
    contacts=Node(package="ros_gz_bridge",executable="parameter_bridge",
        name="integration_contacts_bridge",output="screen",
        arguments=["/nav2_lab/integration/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"])
    spawn=IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(sim_share,"launch","spawn_robot.launch.py")),
        launch_arguments={
            "world_name":"badminton_court","use_sim_time":"true",
            "robot_name":"scrobot",
            "x":v["robot_x"],"y":v["robot_y"],"yaw":v["robot_yaw"],"z":"0.003",
            "enable_magnetometer":"false","enable_depth_camera":"false",
            "robot_visual_mode":"simple",
            "ground_truth_rate_hz":v["ground_truth_rate_hz"],
            "controller_params":v["controller_params"],
            **{key:v[key] for key in (
                "drive_contact_mu","caster_contact_mu","wheel_joint_damping",
                "wheel_collision_width","drive_slip1","drive_slip2")},
        }.items())
    broadcaster=[
        Node(package="controller_manager",executable="spawner",output="screen",
             arguments=[name,"--controller-manager","/controller_manager",
                        "--controller-manager-timeout","120"])
        for name in ("joint_state_broadcaster","diff_drive_controller")
    ]
    map_to_odom=Node(package="tf2_ros",executable="static_transform_publisher",
                     name="integration_map_to_odom",output="screen",
                     arguments=["--x","0","--y","0","--z","0","--yaw","0",
                                "--frame-id","map","--child-frame-id","odom"])
    feedback=ExecuteProcess(
        cmd=[sys.executable,str(TRACKER/"feedback_tf.py")],output="screen")
    router=ExecuteProcess(cmd=[sys.executable,str(TRACKER/"command_router.py"),
                                "--motor-response",v["enable_motor_response"]],
                          output="screen")
    motor=Node(package="scrobot_simulation",executable="sim_motor_response",
               name="sim_motor_response",output="screen",
               condition=IfCondition(v["enable_motor_response"]),
               parameters=[{"use_sim_time":True,
                            **{key:ParameterValue(v[key],value_type=float)
                               for key in ("tau_left","tau_right","gain_left","gain_right")},
                            "max_wheel_rpm":ParameterValue(v["motor_max_rpm"],value_type=float),
                            "max_wheel_accel_rpmps":ParameterValue(v["motor_accel_rpmps"],value_type=float)}])
    map_server=Node(package="nav2_map_server",executable="map_server",
                    name="map_server",output="screen",
                    parameters=[v["nav2_params"],{"use_sim_time":True}])
    planner=Node(package="nav2_planner",executable="planner_server",
                 name="planner_server",output="screen",
                 parameters=[v["nav2_params"],{"use_sim_time":True}])
    controller=Node(package="nav2_controller",executable="controller_server",
                    name="controller_server",output="screen",
                    parameters=[v["nav2_params"],{"use_sim_time":True}],
                    remappings=[("cmd_vel","/tracker/cmd_vel_raw")])
    lifecycle=Node(package="nav2_lifecycle_manager",executable="lifecycle_manager",
                   name="integration_lifecycle",output="screen",
                   parameters=[{"use_sim_time":True,"autostart":True,
                                "node_names":["map_server","planner_server","controller_server"]}])
    map_monitor=ExecuteProcess(
        cmd=[sys.executable,str(PLANNER/"map_status.py"),
             "--output",v["map_status_file"],"--world",v["world"],
             "--pose-file",v["pose_file"],"--nav2-params",v["nav2_params"]],
        output="screen")
    monitor=ExecuteProcess(
        cmd=[sys.executable,str(TRACKER/"monitor.py"),"--output",v["monitor_file"]],
        output="screen")
    return LaunchDescription([
        *[DeclareLaunchArgument(name) for name in names],
        *resources,sim,bridge,contacts,map_to_odom,feedback,router,motor,
        map_monitor,monitor,
        TimerAction(period=2.5,actions=[spawn]),
        TimerAction(period=5.5,actions=broadcaster),
        TimerAction(period=9.0,actions=[map_server,planner,controller,lifecycle]),
    ])
