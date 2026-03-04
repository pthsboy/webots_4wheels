#include "my_package/MyRobotDriver.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <webots/motor.h>
#include <webots/robot.h>

// 從你的 .wbt 檔案抓出來的精準數據！
#define HALF_DISTANCE_BETWEEN_WHEELS 0.06  // 左右 Y 軸距離 0.06
#define WHEEL_RADIUS 0.04                  // 輪子半徑 0.04

namespace my_robot_driver {

void MyRobotDriver::init(webots_ros2_driver::WebotsNode *node, std::unordered_map<std::string, std::string> &parameters) {
    // 根據剛剛 .wbt 取的名字，抓取四個馬達
    front_left_motor  = wb_robot_get_device("wheel1"); // 左前輪
    front_right_motor = wb_robot_get_device("wheel2"); // 右前輪
    rear_left_motor   = wb_robot_get_device("wheel3"); // 左後輪
    rear_right_motor  = wb_robot_get_device("wheel4"); // 右後輪

    // 把四個馬達都設定為「速度控制模式」
    WbDeviceTag motors[4] = {front_left_motor, front_right_motor, rear_left_motor, rear_right_motor};
    for (int i = 0; i < 4; i++) {
        wb_motor_set_position(motors[i], INFINITY);
        wb_motor_set_velocity(motors[i], 0.0);
    }

    // 訂閱鍵盤的 /cmd_vel 頻道
    cmd_vel_subscription_ = node->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::SensorDataQoS().reliable(),
        std::bind(&MyRobotDriver::cmdVelCallback, this, std::placeholders::_1));
}

void MyRobotDriver::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    cmd_vel_msg = *msg;
}

void MyRobotDriver::step() {
    // 取得前進速度與旋轉速度
    double forward_speed = cmd_vel_msg.linear.x;
    double angular_speed = cmd_vel_msg.angular.z;

    // 運動學計算：左邊兩輪同速、右邊兩輪同速
    double command_motor_left = (forward_speed - angular_speed * HALF_DISTANCE_BETWEEN_WHEELS) / WHEEL_RADIUS;
    double command_motor_right = (forward_speed + angular_speed * HALF_DISTANCE_BETWEEN_WHEELS) / WHEEL_RADIUS;

    // 將轉速寫回四個馬達
    wb_motor_set_velocity(front_left_motor, command_motor_left);
    wb_motor_set_velocity(rear_left_motor, command_motor_left);
    wb_motor_set_velocity(front_right_motor, command_motor_right);
    wb_motor_set_velocity(rear_right_motor, command_motor_right);
}

} // namespace my_robot_driver

// 魔法印章：註冊外掛！
PLUGINLIB_EXPORT_CLASS(my_robot_driver::MyRobotDriver, webots_ros2_driver::PluginInterface)