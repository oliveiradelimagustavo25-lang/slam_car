from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy

def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active() #当未进行设置init_pose时，该函数内部会判断并且运行InitPose()，应此如果没有该函数，或者小车显示位置与origin位置不同，就需要自行调用ini_pose.py节点了

    goal_pose = PoseStamped()
    goal_pose.header.frame_id = "map"
    goal_pose.header.stamp = nav.get_clock().now().to_msg()
    goal_pose.pose.position.x = 2.0
    goal_pose.pose.position.y = 1.0
    goal_pose.pose.orientation.w = 1.0
    nav.goToPose(goal_pose)
    while not nav.isTaskComplete() :
        feedback = nav.getFeedback()
        if feedback is not None:
            nav.get_logger().info(f"剩下距离:{feedback.distance_remaining}")
        else:
            nav.get_logger().info("等待导航反馈...")
        #nav.cancelTask() #超时取消函数

    result = nav.getResult()
    nav.get_logger().info(f"结果：{result}")
    
    rclpy.shutdown()

