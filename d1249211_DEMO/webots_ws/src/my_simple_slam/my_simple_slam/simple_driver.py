import rclpy
import math  # 【新增：為了使用 sin, cos 數學函數】
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, TransformStamped # 【新增：用來發佈座標的信封袋】
from nav_msgs.msg import Odometry                     # 【新增：用來發佈里程計的信封袋】
from tf2_ros import TransformBroadcaster              # 【新增：ROS 2 專門用來廣播 3D 座標系的神器】

class MySimpleDriver:
    def init(self, webots_node, properties):
        self._robot = webots_node.robot

        # 【連接虛擬馬達】
        self._left_motor = self._robot.getDevice("left wheel motor")
        self._right_motor = self._robot.getDevice("right wheel motor")
        self._left_motor.setPosition(float('inf'))
        self._right_motor.setPosition(float('inf'))
        self._left_motor.setVelocity(0.0)
        self._right_motor.setVelocity(0.0)

        # 【新增：連接輪子上的感測器 (編碼器)】
        # 在 Webots 中，馬達用來「動」，感測器用來「讀取現在轉了幾度」
        self.timestep = int(self._robot.getBasicTimeStep())
        self._left_sensor = self._robot.getDevice("left wheel sensor")
        self._right_sensor = self._robot.getDevice("right wheel sensor")
        self._left_sensor.enable(self.timestep)
        self._right_sensor.enable(self.timestep)

        # 【宣告機器的物理尺寸】
        self.WHEEL_RADIUS = 0.031    
        self.WHEEL_DISTANCE = 0.2718 

        # 【新增：建立里程計的記憶體 (初始化在地圖的原點)】
        self.prev_left_pos = 0.0  # 上次左輪轉動的弧度
        self.prev_right_pos = 0.0 # 上次右輪轉動的弧度
        self.x = 0.0              # 機器人在世界中的 X 座標
        self.y = 0.0              # 機器人在世界中的 Y 座標
        self.theta = 0.0          # 機器人在世界中面向的角度 (弧度)

        self.target_linear = 0.0
        self.target_angular = 0.0

        # 【啟動 ROS 2 節點】
        rclpy.init(args=None)
        self.node = rclpy.create_node(
         'simple_driver_node',
         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
     )
        self.node.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 1)

        # 【新增：準備用來發佈 Odometry (里程計) 和 TF (座標系) 的廣播器】
        self.odom_pub = self.node.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self.node)

    def cmd_vel_callback(self, msg):
        self.target_linear = msg.linear.x   
        self.target_angular = msg.angular.z 

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        # --------------------------------------------------------
        # 【新增區塊：里程計核心演算法 (正向運動學)】
        # --------------------------------------------------------
        
        # 1. 讀取「現在」輪子總共轉了多少弧度
        left_pos = self._left_sensor.getValue()
        right_pos = self._right_sensor.getValue()

        # 防呆機制：確保讀取到的不是空值 (NaN)
        if math.isnan(left_pos) or math.isnan(right_pos):
            return

        # 2. 算出跟「上一個瞬間」相比，輪子多轉了多少弧度 (Delta)
        d_left_pos = left_pos - self.prev_left_pos
        d_right_pos = right_pos - self.prev_right_pos

        # 更新記憶，把現在的值變成「過去的值」，留給下一次迴圈用
        self.prev_left_pos = left_pos
        self.prev_right_pos = right_pos

        # 3. 算出左右輪各自在地上「走了多遠」 (公式：距離 = 弧度 * 半徑)
        d_left_dist = d_left_pos * self.WHEEL_RADIUS
        d_right_dist = d_right_pos * self.WHEEL_RADIUS

        # 4. 正向運動學：推算車體的移動
        # 車體中心實際走的直線距離 (左右輪距離的平均)
        d_dist = (d_right_dist + d_left_dist) / 2.0
        # 車體實際轉動的角度 (右輪走得比左輪多，就是向左轉，所以用減的除以輪距)
        d_theta = (d_right_dist - d_left_dist) / self.WHEEL_DISTANCE

        # 5. 更新機器人在 2D 世界中的 X, Y, Theta 座標 (幾何投影)
        self.x += d_dist * math.cos(self.theta)
        self.y += d_dist * math.sin(self.theta)
        self.theta += d_theta

        # 6. 把算出來的座標廣播給整個 ROS 2 系統知道
        self.publish_odometry()

        # --------------------------------------------------------
        # 【原本的區塊：接收鍵盤指令讓車子移動 (逆向運動學)】
        # --------------------------------------------------------
        v_left_m_s = self.target_linear - (self.target_angular * self.WHEEL_DISTANCE / 2.0)
        v_right_m_s = self.target_linear + (self.target_angular * self.WHEEL_DISTANCE / 2.0)

        v_left_rad_s = v_left_m_s / self.WHEEL_RADIUS
        v_right_rad_s = v_right_m_s / self.WHEEL_RADIUS

        self._left_motor.setVelocity(v_left_rad_s)
        self._right_motor.setVelocity(v_right_rad_s)

    # 【新增：專門用來打包發佈座標的函數】
    def publish_odometry(self):
        now = self.node.get_clock().now().to_msg()
        
        # --- 魔法轉換：Euler Angle (純角度) -> Quaternion (四元數) ---
        # ROS 2 的 3D 空間不接受單純的 "30度"，必須轉換成稱為「四元數」的 3D 矩陣格式
        half_theta = self.theta / 2.0
        q_z = math.sin(half_theta)
        q_w = math.cos(half_theta)

        # --- 第一封信：發佈 /tf (Transform，這對 RViz 與 SLAM 最重要！) ---
        # 告訴系統：底盤 (base_link) 相對於原點 (odom) 飄移了多少距離
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = q_z
        t.transform.rotation.w = q_w
        self.tf_broadcaster.sendTransform(t)

        # --- 第二封信：發佈 /odom (詳細的里程計數據) ---
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = q_z
        odom.pose.pose.orientation.w = q_w
        self.odom_pub.publish(odom)