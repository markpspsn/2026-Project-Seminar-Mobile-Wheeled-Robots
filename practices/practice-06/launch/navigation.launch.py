import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

PACKAGE = 'practice06_nav2'
SIM_TIME = {'use_sim_time': True}


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE))
    params = LaunchConfiguration('params_file')
    port = os.environ.get('WEBOTS_PORT', '1234')
    webots = WebotsLauncher(
        world=str(share / 'worlds/digits_10.wbt'), ros2_supervisor=False, port=port,
        mode=LaunchConfiguration('mode'), gui=LaunchConfiguration('gui'),
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor', port=port,
        parameters=[SIM_TIME, {
            'robot_description': str(share / 'urdf/ground_truth_supervisor.urdf'),
        }],
    )
    driver = WebotsController(
        robot_name='TurtleBot3Burger', port=port,
        parameters=[SIM_TIME, {
            'robot_description': str(share / 'urdf/turtlebot.urdf'),
            'set_robot_state_publisher': True,
        }, str(share / 'config/ros2_control.yaml')],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel'),
                    ('/diffdrive_controller/odom', '/odom')],
    )
    controllers = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=[name, '--controller-manager-timeout', '45'])
        for name in ('diffdrive_controller', 'joint_state_broadcaster')
    ]
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[SIM_TIME, {
            'robot_description': '<robot name="turtlebot"><link name="base_link"/></robot>',
        }],
    )
    footprint = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--frame-id', 'base_link', '--child-frame-id', 'base_footprint'],
    )
    lidar = Node(package=PACKAGE, executable='scan_order', parameters=[SIM_TIME])

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[params, SIM_TIME, {'yaml_filename': str(share / 'maps/digits_10.yaml')}],
    )
    amcl = Node(package='nav2_amcl', executable='amcl', name='amcl',
                parameters=[params, SIM_TIME])
    localizer = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[SIM_TIME, {'autostart': True, 'node_names': ['map_server', 'amcl']}],
    )
    navigator = Node(
        package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
        parameters=[params, SIM_TIME, {
            'default_nav_through_poses_bt_xml': str(
                share / 'behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml'
            ),
        }],
    )
    servers = [
        Node(package='nav2_' + name.split('_', 1)[0], executable=name, name=name,
             parameters=[params, SIM_TIME], output='screen')
        for name in ('controller_server', 'planner_server')
    ]
    behaviors = Node(package='nav2_behaviors', executable='behavior_server',
                     name='behavior_server', parameters=[params, SIM_TIME])
    navigation = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[SIM_TIME, {'autostart': True, 'node_names': [
            'controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
        ]}],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', parameters=[SIM_TIME],
        arguments=['-d', str(share / 'rviz/nav2.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    def shutdown_on_exit(process, label):
        return RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown(reason=f'{label} exited'))],
        ))

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='realtime', choices=['realtime', 'fast']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config/nav2_params.yaml')),
        shutdown_on_exit(webots, 'Webots'),
        shutdown_on_exit(supervisor, 'Webots supervisor'),
        shutdown_on_exit(driver, 'Webots robot controller'),
        webots, supervisor, driver, state_publisher, footprint, lidar,
        WaitForControllerConnection(target_driver=driver, nodes_to_start=controllers),
        map_server, amcl, localizer, *servers, behaviors, navigator, navigation, rviz,
    ])
