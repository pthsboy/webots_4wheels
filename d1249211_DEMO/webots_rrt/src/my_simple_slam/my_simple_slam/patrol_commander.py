import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import time

def main():
    rclpy.init()
    
    # 拿起對講機，召喚 Nav2 導航司機
    navigator = BasicNavigator()

    print("⏳ 等待 Nav2 導航系統啟動...")
    navigator.waitUntilNav2Active(localizer='bt_navigator')
    print("✅ 導航系統已就緒！開始自動巡邏任務！")

    # ==========================================
    # 📍 任務清單：設定巡邏航點 (Waypoints)
    # ==========================================
    waypoints = []
    
    # 航點 1：教室前方 (你可以事後根據你的地圖修改 x, y 座標)
    goal1 = PoseStamped()
    goal1.header.frame_id = 'map'
    goal1.pose.position.x = 2.0   # 往前 2 公尺
    goal1.pose.position.y = 0.5   # 往左 0.5 公尺
    goal1.pose.orientation.w = 1.0
    waypoints.append(goal1)

    # 航點 2：教室後方
    goal2 = PoseStamped()
    goal2.header.frame_id = 'map'
    goal2.pose.position.x = 0.0   # 回到原點 X
    goal2.pose.position.y = 0.0   # 回到原點 Y
    goal2.pose.orientation.w = 1.0
    waypoints.append(goal2)

    # ==========================================
    # 🔄 無限巡邏迴圈
    # ==========================================
    while rclpy.ok():
        for i, goal in enumerate(waypoints):
            print(f"\n🚀 出發前往巡邏點 {i+1}...")
            
            # 對司機下達前往目標的指令
            navigator.goToPose(goal)

            # 當司機還在開車時，持續監控進度
            while not navigator.isTaskComplete():
                feedback = navigator.getFeedback()
                if feedback:
                    print(f"📏 距離目標還有: {feedback.distance_remaining:.2f} 公尺", end='\r')
                time.sleep(0.5)

            # 抵達目標後的結果判定
            result = navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                print(f"\n🎉 成功抵達巡邏點 {i+1}！休息 5 秒鐘準備前往下一站...")
                time.sleep(5.0)
            elif result == TaskResult.CANCELED:
                print(f"\n⚠️ 巡邏點 {i+1} 任務被取消！")
            elif result == TaskResult.FAILED:
                print(f"\n❌ 抵達巡邏點 {i+1} 失敗 (可能是撞牆或找不到路)！")

if __name__ == '__main__':
    main()