from geometry_msgs.msg import PoseStamped   # 消息接口
from nav2_simple_commander.robot_navigator import BasicNavigator    # 通过话题初始化
import rclpy

def main():
    rclpy.init()
    nav = BasicNavigator()  # 节点
    init_pose = PoseStamped()
    init_pose.header._frame_id = "map"
    init_pose.header.stamp = nav.get_clock().now().to_msg()
    init_pose.pose.position.x = 0.0
    init_pose.pose.position.y = 0.0
    init_pose.pose.orientation.w = 1.0

    nav.setInitialPose(init_pose)
    nav.waitUntilNav2Active()   # 等待导航可用

    rclpy.spin(nav)
    rclpy.shutdown()
