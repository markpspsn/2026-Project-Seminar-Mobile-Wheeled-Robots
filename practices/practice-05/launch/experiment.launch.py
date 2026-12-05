import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

from practice05_slam.drive import BAG_TOPICS, RECORDER_NAME


PACKAGE = 'practice05_slam'
EXPERIMENTS = {
    'standard_0': ('standard.yaml', '0'),
    'standard_002': ('standard.yaml', '0.02'),
    'standard_01': ('standard.yaml', '0.1'),
    'tuned_0': ('tuned.yaml', '0'),
}
SIM_TIME = {'use_sim_time': True}


def launch_experiment(context):
    package = Path(get_package_share_directory(PACKAGE))
    experiment = LaunchConfiguration('experiment').perform(context)
    configuration, noise = EXPERIMENTS[experiment]
    bags = Path(LaunchConfiguration('bags_dir').perform(context)).expanduser().resolve()
    bag = bags / experiment
    if bag.exists():
        raise FileExistsError(f'Bag already exists: {bag}. Select a new bags_dir for another run.')
    bags.mkdir(parents=True, exist_ok=True)

    temporary = TemporaryDirectory(prefix='practice05-')
    world = Path(temporary.name) / 'digits_10.wbt'
    scene = (package / 'worlds' / world.name).read_text(encoding='utf-8')
    scene = scene.replace('../protos/', f'{package / "protos"}/')
    scene = scene.replace('encoderNoise 0', f'encoderNoise {noise}')
    world.write_text(scene, encoding='utf-8')

    webots = WebotsLauncher(
        world=str(world), gui=LaunchConfiguration('gui'), mode=LaunchConfiguration('mode'),
        ros2_supervisor=False,
    )
    supervisor = WebotsController(
        robot_name='ground_truth_supervisor',
        parameters=[{'robot_description': str(package / 'urdf/ground_truth_supervisor.urdf'),
                     **SIM_TIME}],
    )
    driver = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[
            {'robot_description': str(package / 'urdf/turtlebot.urdf'),
             'set_robot_state_publisher': True, **SIM_TIME},
            str(package / 'config/ros2_control.yaml'),
        ],
        remappings=[('/diffdrive_controller/cmd_vel', '/cmd_vel')],
    )
    controllers = [
        Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=[name, '--controller-manager-timeout', '50'],
        )
        for name in ('diffdrive_controller', 'joint_state_broadcaster')
    ]
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': '<robot name="turtlebot"><link name="base_link"/></robot>',
                     **SIM_TIME}],
    )

    # The empty SLAM map starts at the robot's scene pose (0, -2.2, 0).
    world_to_map = Node(
        package='tf2_ros', executable='static_transform_publisher',
        parameters=[SIM_TIME],
        arguments=['--y', '-2.2', '--frame-id', 'world', '--child-frame-id', 'map'],
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch/online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': str(package / 'config' / configuration),
            'use_sim_time': 'true',
            'use_lifecycle_manager': 'true',
        }.items(),
    )
    reference_map = Node(
        package='nav2_map_server', executable='map_server', name='reference_map_server',
        parameters=[{
            **SIM_TIME, 'yaml_filename': str(package / 'maps/digits_10.yaml'),
            'frame_id': 'world', 'topic_name': 'reference_map',
        }],
    )
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        parameters=[{
            **SIM_TIME, 'autostart': True, 'node_names': ['slam_toolbox', 'reference_map_server'],
        }],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', parameters=[SIM_TIME],
        arguments=['-d', str(package / 'rviz/slam.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )
    recorder = ExecuteProcess(
        name='bag_recorder', output='screen', sigterm_timeout='12',
        cmd=[
            'ros2', 'bag', 'record', '--use-sim-time', '--disable-keyboard-controls',
            '--node-name', RECORDER_NAME, '--storage', 'mcap',
            '--storage-preset-profile', 'zstd_fast', '--output', str(bag),
            '--qos-profile-overrides-path', str(package / 'config/bag_qos.yaml'),
            '--custom-data', f'experiment={experiment}', f'encoder_noise={noise}',
            f'slam_config={configuration}', '--topics', *BAG_TOPICS,
        ],
    )
    drive = Node(package=PACKAGE, executable='drive', parameters=[SIM_TIME], output='screen')
    scan_order = Node(package=PACKAGE, executable='scan_order', parameters=[SIM_TIME])

    def stop_on_exit(action, name):
        def on_exit(event, context):
            if context.is_shutdown:
                return []
            return [EmitEvent(event=Shutdown(reason=f'{name} exited with code {event.returncode}'))]

        return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: temporary.cleanup())),
        stop_on_exit(drive, 'Drive'),
        stop_on_exit(recorder, 'Bag recorder'),
        stop_on_exit(webots, 'Webots'),
        stop_on_exit(scan_order, 'Lidar adapter'),
        recorder, webots, supervisor, driver, state_publisher, world_to_map,
        WaitForControllerConnection(target_driver=driver, nodes_to_start=controllers),
        scan_order, slam, reference_map, lifecycle, rviz, drive,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='standard_0', choices=list(EXPERIMENTS)),
        DeclareLaunchArgument('bags_dir', default_value=os.path.join(os.getcwd(), 'bags')),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mode', default_value='realtime', choices=['realtime', 'fast']),
        OpaqueFunction(function=launch_experiment),
    ])
