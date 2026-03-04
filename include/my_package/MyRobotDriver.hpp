#ifndef MY_ROBOT_DRIVER_HPP
#define MY_ROBOT_DRIVER_HPP

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "webots_ros2_driver/PluginInterface.hpp"
#include "webots_ros2_driver/WebotsNode.hpp"

namespace my_robot_driver {
class MyRobotDriver : public webots_ros2_driver::PluginInterface {
public:
    void step() override;
    void init(webots_ros2_driver::WebotsNode *node, std::unordered_map<std::string, std::string> &parameters) override;

// ... 前面維持不變 ...
private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
    geometry_msgs::msg::Twist cmd_vel_msg;
    
    // 宣告四個馬達的把手
    WbDeviceTag front_left_motor;
    WbDeviceTag front_right_motor;
    WbDeviceTag rear_left_motor;
    WbDeviceTag rear_right_motor;
};
} // namespace my_robot_driver
#endif