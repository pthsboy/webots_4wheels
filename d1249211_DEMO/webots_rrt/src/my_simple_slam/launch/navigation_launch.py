import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from launch_ros.actions import Node  
import launch

def generate_launch_description():
    package_dir = get_package_share_directory('my_simple_slam')
    robot_description_path = os.path.join(package_dir, 'resource', 'MyCreate_realsense.urdf')
    world_path = os.path.join(package_dir, 'worlds', 'school-2nd-floor.wbt')
    ekf_params_path = os.path.join(get_package_share_directory('my_create_simulation'), 'config', 'ekf.yaml')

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

    # --- 底層感測器與法官 (維持不變) ---
    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[{'publish_tf': False, 'use_sim_time': True, 'use_mag': False}] 
    )

    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        parameters=[ekf_params_path, {'use_sim_time': True}],
        remappings=[('/odometry/filtered', '/odom')]
    )

    depth_to_laser = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        remappings=[
            ('depth', '/MyCreate_realsense/RealsenseD455_depth/image'),
            ('depth_camera_info', '/MyCreate_realsense/RealsenseD455_rgb/camera_info'), 
            ('scan', '/scan')
        ],
        parameters=[{'range_min': 0.1, 'range_max': 4.0, 'scan_height': 10, 'use_sim_time': True, 'qos_overrides./depth.subscriber.reliability': 'best_effort'}]
    )

    # =====================================================================
    # 【改變一：RTAB-Map 切換為 Localization (純定位) 模式】
    # =====================================================================
    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        parameters=[{
            'frame_id': 'base_link',
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': True,  
            'use_sim_time': True,
            'approx_sync': True,
            
            'Grid/Sensor': '2',              
            'Grid/RangeMax': '4.0',          
            'Grid/RangeMin': '0.1',          
            'Grid/MaxObstacleHeight': '0.4', 
            'Grid/NormalsSegmentation': 'false', 
            'Grid/RayTracing': 'true',

            'RGBD/NeighborLinkRefining': 'true', 
            'Reg/Strategy': '1',                 
            'Icp/VoxelSize': '0.05',             
            'Icp/PointToPlane': 'true',          
            'Reg/Force3DoF': 'true',

            # 👇 導航關鍵：開啟純定位模式，不寫入新地圖！
            'Mem/IncrementalMemory': 'false',    
            'Mem/InitWMWithAllNodes': 'true'     
        }],
        remappings=[
            ('rgb/image', '/MyCreate_realsense/RealsenseD455_rgb/image_color'),
            ('depth/image', '/MyCreate_realsense/RealsenseD455_depth/image'),
            ('rgb/camera_info', '/MyCreate_realsense/RealsenseD455_rgb/camera_info'),
            ('odom', '/odom'),
            ('scan', '/scan') 
        ],
        # 👇 導航關鍵：移除 '-d' (刪除地圖)，這樣大廚才會讀取你辛苦存下來的 rtabmap.db
        output='screen'
    )

    # =====================================================================
    # 【改變二：召喚 Nav2 司機】
    # =====================================================================
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    return LaunchDescription([
        webots,
        webots._supervisor,
        my_robot_driver,
        robot_state_publisher,
        imu_filter,        
        ekf_filter_node,   
        depth_to_laser,    
        rtabmap_node,      
        nav2_launch,       # 👈 啟動 Nav2 司機！
        RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])