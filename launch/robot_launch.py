import os
import launch
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController

def generate_launch_description():
    package_dir = get_package_share_directory('my_package')

    # 1. 啟動 Webots 模擬器，並載入我們下載的地圖
    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'my_world.wbt')
    )

    # 2. 啟動 ROS 2 控制器，並把 URDF 描述檔餵給它
    my_robot_driver = WebotsController(
        robot_name='my_robot',
        parameters=[
            {'robot_description': os.path.join(package_dir, 'resource', 'my_robot.urdf')},
        ]
    )

    return LaunchDescription([
        webots,
        my_robot_driver,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])