"""MoveIt and a Jazzy trajectory controller for an already loaded Isaac robot1."""
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mobile_manipulator_set.model import ARM, robot_tree, semantic


def setup(context):
    assets = get_package_share_path('mobile_manipulator_set') / 'assets'
    package = get_package_share_path('front_arm_isaac')
    root = robot_tree(assets)
    hardware = ET.SubElement(root, 'ros2_control', name='IsaacRobot1', type='system')
    plugin = ET.SubElement(hardware, 'hardware')
    ET.SubElement(plugin, 'plugin').text = 'front_arm_isaac/JointTopicSystem'
    ET.SubElement(plugin, 'param', name='feedback_timeout_ms').text = str(
        LaunchConfiguration('feedback_timeout_ms').perform(context))
    for name in ARM:
        joint = ET.SubElement(hardware, 'joint', name=name)
        ET.SubElement(joint, 'command_interface', name='position')
        ET.SubElement(joint, 'state_interface', name='position')
    use_sim_time = LaunchConfiguration('use_sim_time')
    description = {'robot_description': ET.tostring(root, encoding='unicode'),
                   'use_sim_time': use_sim_time}
    moveit = {
        'robot_description_semantic': semantic(assets),
        'robot_description_kinematics': {'arm': {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_timeout': 0.15,
        }},
        'robot_description_planning': {'joint_limits': {
            name: {'has_acceleration_limits': True, 'max_acceleration': 1.0}
            for name in ARM
        }},
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': [
                'default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision',
            ],
            'response_adapters': [
                'default_planning_response_adapters/AddTimeOptimalParameterization',
                'default_planning_response_adapters/ValidateSolution',
            ],
            'planner_configs': {'RRTConnect': {'type': 'geometric::RRTConnect'}},
            'arm': {'planner_configs': ['RRTConnect'], 'longest_valid_segment_fraction': 0.001},
        },
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['arm_controller'],
            'arm_controller': {
                'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                'default': True, 'joints': ARM,
            },
        },
        'publish_robot_description_semantic': True,
        'publish_planning_scene': True,
    }
    feedback = [('joint_states', '/robot1/joint_states')]
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description], remappings=feedback, output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[str(package / 'config/controllers.yaml'), {
                 'use_sim_time': use_sim_time,
                 'hardware_components_initial_state': {'inactive': ['IsaacRobot1']},
             }], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group',
             condition=IfCondition(LaunchConfiguration('moveit')),
             parameters=[description, moveit], remappings=feedback, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        # use_sim_time:=true needs a /clock publisher (Isaac ROS2PublishClock). Without
        # /clock the controller_manager never advances: GPU_VALIDATION_PENDING.
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('moveit', default_value='true'),
        DeclareLaunchArgument('feedback_timeout_ms', default_value='500'),
        OpaqueFunction(function=setup),
    ])
