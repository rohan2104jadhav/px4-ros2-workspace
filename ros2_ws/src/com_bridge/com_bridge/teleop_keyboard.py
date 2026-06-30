#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

import sys
import termios
import tty
import select

THROTTLE_INCREMENT = 0.05
MIN_THROTTLE = 0.0
MAX_THROTTLE = 1.0
HOVER_THROTTLE = 0.5

XY_VELOCITY = 0.8
YAW_RATE = 1.5

class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')

        # ── FIXED: Both publishers use VOLATILE so they match the subscriber ──
        common_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.pub     = self.create_publisher(Twist, '/offboard_velocity_cmd', common_qos)
        self.arm_pub = self.create_publisher(Bool,  '/arm_message',           common_qos)

        self.throttle  = HOVER_THROTTLE
        self.vx        = 0.0
        self.vy        = 0.0
        self.yaw_rate  = 0.0
        self.armed     = False

        self.key_held_time = {}
        self.key_timeout   = 0.3

        self.get_logger().info("\n" + "="*50)
        self.get_logger().info("Drone Keyboard Teleop Ready!")
        self.get_logger().info("="*50)
        self.get_logger().info("SPACE       = Arm / Disarm")
        self.get_logger().info("W           = Throttle UP   (+0.05)")
        self.get_logger().info("S           = Throttle DOWN (-0.05)")
        self.get_logger().info("Arrow UP    = Move Forward")
        self.get_logger().info("Arrow DOWN  = Move Backward")
        self.get_logger().info("Arrow LEFT  = Move Left")
        self.get_logger().info("Arrow RIGHT = Move Right")
        self.get_logger().info("A           = Yaw Left")
        self.get_logger().info("D           = Yaw Right")
        self.get_logger().info("Q           = Emergency Stop")
        self.get_logger().info("="*50 + "\n")

        self.timer = self.create_timer(0.05, self.loop)

    def get_key(self):
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        if dr:
            return sys.stdin.read(1)
        return None

    def loop(self):
        key          = self.get_key()
        current_time = time.time()

        self.vx       = 0.0
        self.vy       = 0.0
        self.yaw_rate = 0.0

        expired = [k for k, t in self.key_held_time.items()
                   if current_time - t > self.key_timeout]
        for k in expired:
            del self.key_held_time[k]

        if key is not None:
            if key == '\x03':
                raise KeyboardInterrupt()

            elif key == ' ':
                self.armed = not self.armed
                msg      = Bool()
                msg.data = self.armed
                self.arm_pub.publish(msg)
                status = "ARMED" if self.armed else "DISARMED"
                self.get_logger().info(f"*** {status} ***")
                if not self.armed:
                    self.throttle = 0.0

            elif key.lower() == 'q':
                self.armed    = False
                self.throttle = 0.0
                self.key_held_time.clear()
                msg      = Bool()
                msg.data = False
                self.arm_pub.publish(msg)
                self.get_logger().warn("!!! EMERGENCY STOP !!!")

            elif key.lower() == 'w':
                self.throttle = min(MAX_THROTTLE, self.throttle + THROTTLE_INCREMENT)
                self.get_logger().info(f"Throttle UP:   {self.throttle:.2f}")

            elif key.lower() == 's':
                self.throttle = max(MIN_THROTTLE, self.throttle - THROTTLE_INCREMENT)
                self.get_logger().info(f"Throttle DOWN: {self.throttle:.2f}")

            elif key.lower() == 'a':
                self.key_held_time['a'] = current_time

            elif key.lower() == 'd':
                self.key_held_time['d'] = current_time

            elif key == '\x1b':
                seq = sys.stdin.read(2)
                if   seq == '[A': self.key_held_time['up']    = current_time
                elif seq == '[B': self.key_held_time['down']  = current_time
                elif seq == '[C': self.key_held_time['right'] = current_time
                elif seq == '[D': self.key_held_time['left']  = current_time

        if 'a'     in self.key_held_time: self.yaw_rate = -YAW_RATE
        if 'd'     in self.key_held_time: self.yaw_rate =  YAW_RATE
        if 'up'    in self.key_held_time: self.vx =  XY_VELOCITY
        if 'down'  in self.key_held_time: self.vx = -XY_VELOCITY
        if 'left'  in self.key_held_time: self.vy =  XY_VELOCITY
        if 'right' in self.key_held_time: self.vy = -XY_VELOCITY

        vz = (self.throttle - HOVER_THROTTLE) * 2.0

        twist             = Twist()
        twist.linear.x    = self.vx
        twist.linear.y    = self.vy
        twist.linear.z    = vz
        twist.angular.z   = self.yaw_rate
        self.pub.publish(twist)


def main(args=None):
    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()