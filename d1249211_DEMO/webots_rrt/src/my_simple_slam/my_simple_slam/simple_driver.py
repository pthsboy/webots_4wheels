import rclpy
import math
from rclpy.parameter import Parameter
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from sensor_msgs.msg import LaserScan

class MySimpleDriver:
    def init(self, webots_node, properties):
        self._robot = webots_node.robot
        self.timestep = int(self._robot.getBasicTimeStep())

        self._left_motor = self._robot.getDevice("left wheel motor")
        self._right_motor = self._robot.getDevice("right wheel motor")
        self._left_motor.setPosition(float('inf'))
        self._right_motor.setPosition(float('inf'))
        self._left_motor.setVelocity(0.0)
        self._right_motor.setVelocity(0.0)

        self._left_sensor = self._robot.getDevice("left wheel sensor")
        self._right_sensor = self._robot.getDevice("right wheel sensor")
        self._left_sensor.enable(self.timestep)
        self._right_sensor.enable(self.timestep)

        self.imu_accelerometer = self._robot.getDevice("MPU-9250 accelerometer")
        self.imu_gyro = self._robot.getDevice("MPU-9250 gyro")
        self.imu_accelerometer.enable(self.timestep)
        self.imu_gyro.enable(self.timestep)

        self.WHEEL_RADIUS = 0.031    
        self.WHEEL_DISTANCE = 0.2718 

        self.prev_left_pos = 0.0  
        self.prev_right_pos = 0.0 
        self.x = 0.0              
        self.y = 0.0              
        self.theta = 0.0          
        
        # 👇 新增：保存速度變數 👇
        self.vx = 0.0
        self.vtheta = 0.0

        self.target_linear = 0.0
        self.target_angular = 0.0

        if not rclpy.ok():
            rclpy.init(args=None)
        
        self.node = rclpy.create_node(
            'simple_driver_node',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        
        self.node.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 1)

        self.odom_pub = self.node.create_publisher(Odometry, 'wheel/odom', 10)
        self.imu_pub = self.node.create_publisher(Imu, 'imu/data_raw', 10)
        # 👇 新增：防撞系統變數與雷射訂閱 👇
        self.emergency_stop = False
        self.node.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

    def cmd_vel_callback(self, msg):
        self.target_linear = msg.linear.x   
        self.target_angular = msg.angular.z 
    
    # 新增這個函數：AEB 雷達測距 
    def scan_callback(self, msg):
        valid_ranges = [r for r in msg.ranges if not math.isnan(r) and 0.05 < r < 10.0]
        
        if valid_ranges:
            # 1. 先算出 min_dist
            min_dist = min(valid_ranges)
            
            # 2. 判斷是否要印出警告
            if self.emergency_stop and self.target_linear > 0.0:
                self.node.get_logger().warn(f"💥 AEB 介入！最近距離為 {min_dist:.2f} m")
                
            # 3. 更新煞車狀態
            if min_dist < 0.15:
                self.emergency_stop = True
            else:
                self.emergency_stop = False
        else:
            # 如果沒有讀到任何有效距離，確保不要卡在死鎖狀態
            self.emergency_stop = False

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        
        left_pos = self._left_sensor.getValue()
        right_pos = self._right_sensor.getValue()
        if math.isnan(left_pos) or math.isnan(right_pos):
            return

        d_left_pos = left_pos - self.prev_left_pos
        d_right_pos = right_pos - self.prev_right_pos
        self.prev_left_pos = left_pos
        self.prev_right_pos = right_pos

        d_left_dist = d_left_pos * self.WHEEL_RADIUS
        d_right_dist = d_right_pos * self.WHEEL_RADIUS
        d_dist = (d_right_dist + d_left_dist) / 2.0
        d_theta = (d_right_dist - d_left_dist) / self.WHEEL_DISTANCE

        # 這裡借用了舊專案的優化：加上 d_theta/2.0 會讓轉彎軌跡更精準
        self.x += d_dist * math.cos(self.theta + d_theta / 2.0)
        self.y += d_dist * math.sin(self.theta + d_theta / 2.0)
        self.theta += d_theta

        # 👇👇👇 【本次終極修復：計算真實的速度 (Twist)】 👇👇👇
        dt = self.timestep / 1000.0
        if dt > 0:
            self.vx = d_dist / dt
            self.vtheta = d_theta / dt

        self.publish_sensor_data()

        v_left_m_s = self.target_linear - (self.target_angular * self.WHEEL_DISTANCE / 2.0)
        v_right_m_s = self.target_linear + (self.target_angular * self.WHEEL_DISTANCE / 2.0)
        
        # 【方案B：虛擬防撞桿強制介入】
        # 如果觸發防撞，而且使用者還試圖「往前開 (target_linear > 0)」
        if self.emergency_stop and self.target_linear > 0.0:
            self.node.get_logger().warn("💥 AEB 系統介入：前方過近，切斷前進動力！")
            # 切斷前進動力，但保留角速度（讓車子可以原地轉彎逃脫）
            v_left_m_s = - (self.target_angular * self.WHEEL_DISTANCE / 2.0)
            v_right_m_s = + (self.target_angular * self.WHEEL_DISTANCE / 2.0)
        # 
        
        self._left_motor.setVelocity(v_left_m_s / self.WHEEL_RADIUS)
        self._right_motor.setVelocity(v_right_m_s / self.WHEEL_RADIUS)

    def publish_sensor_data(self):
        now = Time(seconds=self._robot.getTime()).to_msg()
        half_theta = self.theta / 2.0
        q_z = math.sin(half_theta)
        q_w = math.cos(half_theta)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        
        # 1. 填入位置 (Pose)
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = q_z
        odom.pose.pose.orientation.w = q_w
        odom.pose.covariance[0] = 0.01   
        odom.pose.covariance[7] = 0.01   
        odom.pose.covariance[35] = 0.01  

        # 👇👇👇 2. 填入速度 (Twist) - EKF 放行的通關密語！ 👇👇👇
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.vtheta
        odom.twist.covariance[0] = 0.01  
        odom.twist.covariance[35] = 0.01 
        
        self.odom_pub.publish(odom)

        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = 'imu_link'
        accel = self.imu_accelerometer.getValues()
        gyro = self.imu_gyro.getValues()
        
        if not math.isnan(accel[0]) and not math.isnan(gyro[0]):
            imu_msg.linear_acceleration.x = accel[0]
            imu_msg.linear_acceleration.y = accel[1]
            imu_msg.linear_acceleration.z = accel[2]
            imu_msg.angular_velocity.x = gyro[0]
            imu_msg.angular_velocity.y = gyro[1]
            imu_msg.angular_velocity.z = gyro[2]
            
            # 確保四元數格式絕對合法，才不會被過濾掉
            imu_msg.orientation.x = 0.0
            imu_msg.orientation.y = 0.0
            imu_msg.orientation.z = 0.0
            imu_msg.orientation.w = 1.0
            imu_msg.orientation_covariance[0] = -1.0 
            
            imu_msg.angular_velocity_covariance[0] = 0.001
            imu_msg.angular_velocity_covariance[4] = 0.001
            imu_msg.angular_velocity_covariance[8] = 0.001
            self.imu_pub.publish(imu_msg)