import os
import launch
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from launch_ros.actions import Node  

def generate_launch_description():
    package_dir = get_package_share_directory('my_simple_slam')
    robot_description_path = os.path.join(package_dir, 'resource', 'MyCreate_realsense.urdf')
    world_path = os.path.join(package_dir, 'worlds', 'school-2nd-floor.wbt')

    webots = WebotsLauncher(world=world_path, ros2_supervisor=True)

    my_robot_driver = WebotsController(
        robot_name='MyCreate_realsense',
        parameters=[{'robot_description': robot_description_path, 'use_sim_time': True}]
    )

    with open(robot_description_path, 'r') as infp:
        robot_desc = infp.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    # 【加回壓扁器：把 3D 點雲轉換成 SLAM 需要的 2D 雷射】
    pc_to_laser = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan_node',
        remappings=[
            ('cloud_in', '/MyCreate_realsense/RealsenseD455_depth/point_cloud'),
            ('scan', '/scan')
        ],
        parameters=[{
            'target_frame': 'base_link',  # 【關鍵修正：以底盤為基準，這樣才會平行地面切！】
            'transform_tolerance': 0.01,
            'min_height': 0.02,  # 【修正：只掃描高於底盤 2 公分的障礙物，濾掉地板】
            'max_height': 0.20,  # 【修正：最高掃描到底盤上方 20 公分處】
            'angle_min': -1.5708,
            'angle_max': 1.5708,
            'use_sim_time': True,
            'qos_overrides./cloud_in.subscriber.reliability': 'best_effort'
        }]
    )

    return LaunchDescription([
        webots,
        webots._supervisor,
        my_robot_driver,
        robot_state_publisher,
        pc_to_laser,  # 【確保壓扁器有被啟動】
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])