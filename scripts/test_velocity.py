#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class VelocityMonitor(Node):
    def __init__(self):
        super().__init__('velocity_monitor')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.velocity_callback,
            10)
        self.get_logger().info('Velocity Monitor started. Listening to /cmd_vel topic...')
        
    def velocity_callback(self, msg):
        if msg.linear.x != 0.0 or msg.angular.z != 0.0:
            self.get_logger().info(f'Received cmd_vel - Linear: {msg.linear.x:.2f} m/s, Angular: {msg.angular.z:.2f} rad/s')

def main(args=None):
    rclpy.init(args=args)
    monitor = VelocityMonitor()
    
    try:
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        pass
    finally:
        monitor.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
