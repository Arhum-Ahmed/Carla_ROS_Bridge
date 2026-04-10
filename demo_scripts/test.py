#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class TestNode(Node):
    def __init__(self):
        super().__init__('test_node')
        self.pub = self.create_publisher(String, '/test_topic', 10)
        self.timer = self.create_timer(1.0, self.publish_message)
        
    def publish_message(self):
        msg = String()
        msg.data = f'Hello from ROS2! Time: {self.get_clock().now()}'
        self.pub.publish(msg)
        print(f'Published: {msg.data}')

def main():
    rclpy.init()
    node = TestNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
