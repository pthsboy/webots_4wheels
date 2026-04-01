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

    # =====================================================================
    # 【純淨版大廚：開除壓扁器，RTAB-Map 靠自己畫實心射線！】
    # =====================================================================
    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        parameters=[{
            'frame_id': 'base_link',
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': False,  # 【關閉歪掉的雷射】
            'use_sim_time': True,
            'approx_sync': True,
            
            # 👇 大廚原生實心建圖魔法 👇
            'Grid/FromDepth': 'true',   # 直接用深度相機畫 2D 地圖
            'Grid/RayTracing': 'true',  # 開啟光線追蹤，填滿實心白色錐形！
            'Grid/3D': 'false',         # 強制輸出乾淨的 2D 平面
            'Grid/RangeMax': '3.0',     # 限制視野，讓邊界更銳利
            # 👆👆👆👆👆👆👆👆👆👆
        }],
        remappings=[
            ('rgb/image', '/MyCreate_realsense/RealsenseD455_rgb/image_color'),
            ('depth/image', '/MyCreate_realsense/RealsenseD455_depth/image'),
            ('rgb/camera_info', '/MyCreate_realsense/RealsenseD455_rgb/camera_info'),
            ('odom', '/odom')
        ],
        arguments=['-d'], 
        output='screen'
    )

    return LaunchDescription([
        webots,
        webots._supervisor,
        my_robot_driver,
        robot_state_publisher,
        rtabmap_node,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])