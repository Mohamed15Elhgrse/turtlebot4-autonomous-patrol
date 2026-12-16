"""Localization + Nav2 for running ON THE ROBOT (Raspberry Pi 4), made light:
all in ONE process, and only the parts the patrol uses (no path smoother, waypoint follower
or Nav2 docking server - the patrol docks with the Create 3 dock action).
Navigation starts paused (autostart off): patrol_robot.sh starts it once the robot is localized.

ros2 launch nav_robot.launch.py map:=<map.yaml> loc_params:=<amcl.yaml> nav_params:=<nav2.yaml>
    robot_params:=<robot/nav2_robot.yaml>
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
             'velocity_smoother', 'collision_monitor']


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    loc = LaunchConfiguration('loc_params')
    nav = LaunchConfiguration('nav_params')
    robot = LaunchConfiguration('robot_params')     # overrides of nav_params for the Pi

    def node(pkg, plugin, name, params, remaps=()):
        return ComposableNode(package=pkg, plugin=plugin, name=name, parameters=params,
                              remappings=TF + list(remaps))

    nodes = [
        node('nav2_map_server', 'nav2_map_server::MapServer', 'map_server',
             [loc, {'yaml_filename': map_yaml}]),
        node('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl', [loc]),
        node('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
             'lifecycle_manager_localization',
             [{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        node('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
             [nav, robot], [('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', [nav, robot]),
        node('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server',
             [nav], [('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', [nav]),
        node('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
             'velocity_smoother', [nav], [('cmd_vel', 'cmd_vel_nav')]),
        node('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
             'collision_monitor', [nav, robot]),
        node('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
             'lifecycle_manager_navigation', [{'autostart': False, 'node_names': NAV_NODES}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('loc_params'),
        DeclareLaunchArgument('nav_params'),
        DeclareLaunchArgument('robot_params'),
        ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components',
            executable='component_container_isolated', composable_node_descriptions=nodes,
            # The parameter files must ALSO go to the whole process: the costmaps are sub-nodes
            # of the controller/planner and only read their sections from process-wide files
            # (without this they ran on defaults and ignored the LIDAR completely).
            parameters=[loc, nav, robot],
            output='screen'),
    ])
