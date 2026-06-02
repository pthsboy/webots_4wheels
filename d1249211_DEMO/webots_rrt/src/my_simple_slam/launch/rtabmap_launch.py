import os
import launch
# 在檔案最上方加入這些 import
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from launch_ros.actions import Node  

def generate_launch_description():
    package_dir = get_package_share_directory('my_simple_slam')
    robot_description_path = os.path.join(package_dir, 'resource', 'MyCreate_realsense.urdf')
    world_path = os.path.join(package_dir, 'worlds', 'school-2nd-floor.wbt')

    # 宣告 Nav2 的路徑與參數檔
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_params_path = os.path.join(package_dir, 'config', 'nav2_params.yaml') # 👈 這裡需要你舊專案的檔案！
    
    # 【借用舊專案的 EKF 參數設定檔】
    old_package_dir = get_package_share_directory('my_create_simulation')
    ekf_params_path = os.path.join(old_package_dir, 'config', 'ekf.yaml')

    rrt_package_dir = get_package_share_directory('single_agent_rrt')
    rviz_config_path = os.path.join(rrt_package_dir, 'rviz', 'rrt_exploration.rviz')

    webots = WebotsLauncher(world=world_path, ros2_supervisor=True)


    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path], # 這裡就是告訴它要吃剛剛那個懶人包
        output='screen'
    )

    nav2_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params_path
        }.items()
    )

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
    # 【加入防打滑法官：IMU Filter + EKF】
    # =====================================================================
    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        parameters=[{'publish_tf': False, 'use_sim_time': True,'use_mag': False}] 
    )

    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params_path, {'use_sim_time': True}],
        remappings=[('/odometry/filtered', '/odom')]
    )

    # =====================================================================
    # 【保留舊版神器：產出 87 度漂亮扇形雷射】
    # =====================================================================
    depth_to_laser = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        remappings=[
            ('depth', '/MyCreate_realsense/RealsenseD455_depth/image'),
            ('depth_camera_info', '/MyCreate_realsense/RealsenseD455_depth/camera_info'), 
            ('scan', '/scan')
        ],
        parameters=[{
            'range_min': 0.1,
            'range_max': 4.0,
            'scan_height': 10,  
            'use_sim_time': True,
            'qos_overrides./depth.subscriber.reliability': 'best_effort',
        }]
    )
    
    # =====================================================================
    # 【究極版 RTAB-Map：完全信任 EKF，專心畫出舊版質感地圖】
    # =====================================================================
    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        parameters=[{
            'frame_id': 'base_link',
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': True,  
            'use_sim_time': True,
            'approx_sync': True,
            'approx_sync_max_interval': 0.2,
            
            'Grid/Sensor': '2',              
            'Grid/RangeMax': '4.0',          
            'Grid/RangeMin': '0.1',          
            'Grid/MaxObstacleHeight': '0.4', 
            'Grid/NormalsSegmentation': 'false', 
            'Grid/RayTracing': 'true',
            
            # 👇👇👇 關鍵修改：因為 EKF 已經完美了，我們強制大廚「不准亂修正」！ 👇👇👇
            'RGBD/NeighborLinkRefining': 'true', # 重新允許大廚修正地圖
            'Reg/Strategy': '1',                 # 1 = 強制使用 ICP (雷射對齊)，白牆的絕對剋星！
            'Icp/VoxelSize': '0.05',             # 讓對齊運算更精準
            'Icp/PointToPlane': 'true',          # 告訴大廚牆壁是平的，強力吸附直角！
            'Reg/Force3DoF': 'true',             
            # 👆👆👆 👆👆👆
        }],
        remappings=[
            ('rgb/image', '/MyCreate_realsense/RealsenseD455_rgb/image_color'),
            ('depth/image', '/MyCreate_realsense/RealsenseD455_depth/image'),
            ('rgb/camera_info', '/MyCreate_realsense/RealsenseD455_rgb/camera_info'),
            ('odom', '/odom'), # 接收 EKF 法官的完美座標！
            ('scan', '/scan') 
        ],
        arguments=['-d'], 
        output='screen'
    )

    """
    explore_lite_node = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_base_frame': 'base_link',
            'costmap_topic': 'map',            # 看著大廚畫的地圖找目標
            'costmap_updates_topic': 'map_updates',
            'visualize': True,                 # 在 RViz 畫出探索目標點
            'planner_frequency': 0.33,         # 每 3 秒重新思考一次要去哪
            'progress_timeout': 30.0,          # 如果卡住 30 秒就換個目標
            'potential_scale': 3.0,            # 傾向去沒去過的地方
            'orientation_scale': 0.0,
            'gain_scale': 1.0,                 # 傾向去能看到最大未知區域的地方
            'transform_tolerance': 0.3,
            'min_frontier_size': 0.5,          # 忽略太小的角落
        }]
    )
    """
    
    # 1. 局部樹狀探索
    local_frontier_detector_node = Node(
        package="single_agent_rrt",
        executable="local_frontier_detector",
        name='local_frontier_detector',
        output='screen',
        parameters=[{
            'robot_base_frame': 'base_link',   # 👈 告訴它你的機器人叫 base_link
            'map_topic': '/map',
        }]
    )
    
    # 2. 全域樹狀探索
    global_frontier_detector_node = Node(
        package="single_agent_rrt",
        executable="global_frontier_detector",
        name='global_frontier_detector',
        output='screen',
        parameters=[{
            'robot_base_frame': 'base_link',   # 👈 告訴它你的機器人叫 base_link
            'map_topic': '/map',
        }]
    )
    
    # 3. 雜訊過濾與目標指派
    filter_node = Node(
        package="single_agent_rrt",
        executable="filter",
        name='filter',
        output='screen',
        parameters=[{
            'robot_base_frame': 'base_link',   # 👈 告訴它你的機器人叫 base_link
            'map_topic': '/map',
        }]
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
        nav2_node,         # 這是你原本就有的 Nav2 司機
        # explore_lite_node,
        local_frontier_detector_node,
        global_frontier_detector_node,
        filter_node,
        rviz_node,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])