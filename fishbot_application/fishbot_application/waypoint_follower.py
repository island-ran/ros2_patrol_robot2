# 多点导航
from geometry_msgs.msg import PoseStamped   # 消息接口
from nav2_simple_commander.robot_navigator import BasicNavigator    # 通过话题初始化
import rclpy

def main():
    rclpy.init()
    nav = BasicNavigator()  # 节点
    nav.waitUntilNav2Active()   # 等待导航可用
    goal_poses = []

    goal_pose = PoseStamped()
    goal_pose.header._frame_id = "map"
    goal_pose.header.stamp = nav.get_clock().now().to_msg()
    goal_pose.pose.position.x = 2.0
    goal_pose.pose.position.y = 1.0
    goal_pose.pose.orientation.w = 1.0
    goal_poses.append(goal_pose)

    goal_pose1 = PoseStamped()
    goal_pose1.header._frame_id = "map"
    goal_pose1.header.stamp = nav.get_clock().now().to_msg()
    goal_pose1.pose.position.x = 0.0
    goal_pose1.pose.position.y = 1.0
    goal_pose1.pose.orientation.w = 1.0
    goal_poses.append(goal_pose1)

    goal_pose2 = PoseStamped()
    goal_pose2.header._frame_id = "map"
    goal_pose2.header.stamp = nav.get_clock().now().to_msg()
    goal_pose2.pose.position.x = 0.0
    goal_pose2.pose.position.y = 0.0
    goal_pose2.pose.orientation.w = 1.0
    goal_poses.append(goal_pose2)

    nav.followWaypoints(goal_poses)
    while not nav.isTaskComplete(): # 如果该导航还未完成
        feedback = nav.getFeedback()
        nav.get_logger().info(f'路点编号：{feedback.current_waypoint}')
        # nav.cancelTask()超时取消任务

    result = nav.getResult()
    nav.get_logger().info(f'导航结果：{result}')

    # goToPose()里面有下面两行代码
    # rclpy.spin(nav)
    # rclpy.shutdown()
