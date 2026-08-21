import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener,Buffer #静态监听器
from tf_transformations import euler_from_quaternion #四元函数转欧拉角
from rclpy.duration import Duration
from rclpy.time import Time


class ListeneTF(Node):
    def __init__(self,node_name):
        super().__init__(node_name)
        self.buffer = Buffer()    #类似于接听接口，TF缓存器
        self.listener = TransformListener(buffer=self.buffer,node=self)  #类似于订阅者
        self.timer = self.create_timer(0.01,self.listener_tf)

    def listener_tf(self):

        try:
            result = self.buffer.lookup_transform("map","base_footprint",Time(),timeout=Duration(seconds=2))
            transform = result.transform
            self.get_logger().info(f"平移：{transform.translation}")
            self.get_logger().info(f"旋转：{transform.rotation}")
            rotation_euler = euler_from_quaternion(
                [
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w,
                ]
            )
            self.get_logger().info(f"旋转rpy:{transform.rotation}")
        except Exception as e:
            self.get_logger().info(f"失败原因:{str(e)}")
        
        


def main():
    rclpy.init()
    node = ListeneTF("listener_tf")
    rclpy.spin(node)
    rclpy.shutdown()
        