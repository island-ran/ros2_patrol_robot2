# 单点导航
from geometry_msgs.msg import PoseStamped   # 消息接口
from nav2_simple_commander.robot_navigator import BasicNavigator    # 通过话题初始化
import rclpy

def main():
    rclpy.init()
    nav = BasicNavigator()  # 节点
    nav.waitUntilNav2Active()   # 等待导航可用

    goal_pose = PoseStamped()
    goal_pose.header._frame_id = "map"
    goal_pose.header.stamp = nav.get_clock().now().to_msg()
    goal_pose.pose.position.x = 2.0
    goal_pose.pose.position.y = 1.0
    goal_pose.pose.orientation.w = 1.0

    nav.goToPose(goal_pose)
    while not nav.isTaskComplete(): # 如果该导航还未完成
        feedback = nav.getFeedback()
        nav.get_logger().info(f'剩余距离：{feedback.distance_remaining}')
        # nav.cancelTask()超时取消任务

    result = nav.getResult()
    nav.get_logger().info(f'导航结果：{result}')

    # goToPose()里面有下面两行代码
    # rclpy.spin(nav)
    # rclpy.shutdown()
