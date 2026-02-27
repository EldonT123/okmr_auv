#!/usr/bin/env python3
"""
Keyboard Control for Ogopogo AUV
Works with the existing okmr_controls package
Publishes to /velocity_target which is processed by the control layers
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import select
import termios
import tty

class AUVKeyboardControl(Node):
    def __init__(self):
        super().__init__('auv_keyboard_control')
        
        # Publisher for velocity commands
        # This goes to your velocity_control_layer
        self.velocity_pub = self.create_publisher(
            Twist,
            '/velocity_target',
            10)
        
        # Create a timer to continuously publish velocity
        # This ensures smooth control
        self.timer = self.create_timer(0.1, self.publish_velocity)
        
        # Current velocity command
        self.current_twist = Twist()
        
        # Movement speeds (adjust these if too fast/slow)
        self.linear_speed = 0.3  # m/s - forward/backward
        self.strafe_speed = 0.2  # m/s - left/right
        self.vertical_speed = 0.2  # m/s - up/down
        self.angular_speed = 0.3  # rad/s - rotation
        
        # Speed multiplier (can be changed with +/-)
        self.speed_multiplier = 1.0
        
        self.get_logger().info('=' * 70)
        self.get_logger().info('Ogopogo AUV Keyboard Control')
        self.get_logger().info('=' * 70)
        self.get_logger().info('Controls:')
        self.get_logger().info('  Movement:')
        self.get_logger().info('    W/S       - Forward/Backward')
        self.get_logger().info('    A/D       - Strafe Left/Right')
        self.get_logger().info('    Q/E       - Up/Down')
        self.get_logger().info('    Z/C       - Rotate Left/Right (yaw)')
        self.get_logger().info('')
        self.get_logger().info('  Speed:')
        self.get_logger().info('    +/-       - Increase/Decrease speed')
        self.get_logger().info('    Space     - Stop all motion')
        self.get_logger().info('    X         - Exit')
        self.get_logger().info('=' * 70)
        self.get_logger().info(f'Current speed multiplier: {self.speed_multiplier:.1f}x')
        self.get_logger().info('=' * 70)
        
        # Terminal settings for non-blocking input
        self.settings = termios.tcgetattr(sys.stdin)
        
    def get_key(self, timeout=0.1):
        """Non-blocking key input"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    def publish_velocity(self):
        """Publish current velocity command"""
        self.velocity_pub.publish(self.current_twist)
    
    def update_velocity(self, linear_x=None, linear_y=None, linear_z=None,
                       angular_x=None, angular_y=None, angular_z=None):
        """Update velocity command"""
        if linear_x is not None:
            self.current_twist.linear.x = linear_x * self.speed_multiplier
        if linear_y is not None:
            self.current_twist.linear.y = linear_y * self.speed_multiplier
        if linear_z is not None:
            self.current_twist.linear.z = linear_z * self.speed_multiplier
        if angular_x is not None:
            self.current_twist.angular.x = angular_x * self.speed_multiplier
        if angular_y is not None:
            self.current_twist.angular.y = angular_y * self.speed_multiplier
        if angular_z is not None:
            self.current_twist.angular.z = angular_z * self.speed_multiplier
    
    def stop_all(self):
        """Stop all motion"""
        self.current_twist = Twist()  # All zeros
        self.get_logger().info('STOPPED')
    
    def run(self):
        """Main control loop"""
        try:
            self.get_logger().info('Ready! Press keys to control...')
            while rclpy.ok():
                key = self.get_key(timeout=0.1)
                
                if key:
                    key_lower = key.lower()
                    
                    # Forward/Backward
                    if key_lower == 'w':
                        self.update_velocity(linear_x=self.linear_speed)
                        self.get_logger().info('→ Forward')
                    elif key_lower == 's':
                        self.update_velocity(linear_x=-self.linear_speed)
                        self.get_logger().info('← Backward')
                    
                    # Strafe Left/Right
                    elif key_lower == 'a':
                        self.update_velocity(linear_y=self.strafe_speed)
                        self.get_logger().info('⇐ Strafe Left')
                    elif key_lower == 'd':
                        self.update_velocity(linear_y=-self.strafe_speed)
                        self.get_logger().info('⇒ Strafe Right')
                    
                    # Up/Down
                    elif key_lower == 'q':
                        self.update_velocity(linear_z=self.vertical_speed)
                        self.get_logger().info('↑ Up')
                    elif key_lower == 'e':
                        self.update_velocity(linear_z=-self.vertical_speed)
                        self.get_logger().info('↓ Down')
                    
                    # Rotate
                    elif key_lower == 'z':
                        self.update_velocity(angular_z=self.angular_speed)
                        self.get_logger().info('↺ Rotate Left')
                    elif key_lower == 'c':
                        self.update_velocity(angular_z=-self.angular_speed)
                        self.get_logger().info('↻ Rotate Right')
                    
                    # Speed control
                    elif key == '+' or key == '=':
                        self.speed_multiplier = min(3.0, self.speed_multiplier + 0.1)
                        self.get_logger().info(f'Speed: {self.speed_multiplier:.1f}x')
                    elif key == '-' or key == '_':
                        self.speed_multiplier = max(0.1, self.speed_multiplier - 0.1)
                        self.get_logger().info(f'Speed: {self.speed_multiplier:.1f}x')
                    
                    # Stop
                    elif key == ' ':
                        self.stop_all()
                    
                    # Exit
                    elif key_lower == 'x':
                        self.get_logger().info('Exiting... Stopping AUV')
                        self.stop_all()
                        break
                
                # Spin once to process callbacks
                rclpy.spin_once(self, timeout_sec=0)
        
        except KeyboardInterrupt:
            self.get_logger().info('Keyboard interrupt - stopping')
            self.stop_all()
        
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main(args=None):
    rclpy.init(args=args)
    controller = AUVKeyboardControl()
    
    try:
        controller.run()
    except Exception as e:
        controller.get_logger().error(f'Error: {e}')
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()