#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleStatus,
    VehicleLocalPosition,
)


class OffboardController(Node):
    def __init__(self):
        super().__init__('offboard_controller')

        # ── QoS for PX4 topics ────────────────────────────────────────
        px4_pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        px4_sub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── FIXED: Teleop QoS matches teleop publisher exactly ────────
        teleop_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        # ── PX4 Publishers ────────────────────────────────────────────
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', px4_pub_qos)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', px4_pub_qos)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', px4_pub_qos)

        # ── PX4 Subscribers ───────────────────────────────────────────
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v2',
            self.vehicle_status_callback, px4_sub_qos)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback, px4_sub_qos)

        # ── Teleop Subscribers (FIXED QoS matches teleop publisher) ───
        self.create_subscription(
            Twist, '/offboard_velocity_cmd',
            self.velocity_cmd_callback, teleop_qos)
        self.create_subscription(
            Bool, '/arm_message',
            self.arm_callback, teleop_qos)

        # ── State ─────────────────────────────────────────────────────
        self.vx        = 0.0
        self.vy        = 0.0
        self.vz        = 0.0
        self.yaw_rate  = 0.0

        self.arm_requested    = False
        self.disarm_requested = False

        self.nav_state    = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED

        self.local_x = 0.0
        self.local_y = 0.0
        self.local_z = 0.0

        self.setpoint_counter          = 0
        self.SETPOINTS_BEFORE_OFFBOARD = 15

        self.timer = self.create_timer(0.05, self.timer_callback)

        self.get_logger().info("Offboard Controller started")
        self.get_logger().info("Waiting for SPACE in teleop window...")

    # ── Callbacks ─────────────────────────────────────────────────────

    def vehicle_status_callback(self, msg: VehicleStatus):
        self.nav_state    = msg.nav_state
        self.arming_state = msg.arming_state

    def local_position_callback(self, msg: VehicleLocalPosition):
        self.local_x = msg.x
        self.local_y = msg.y
        self.local_z = msg.z

    def velocity_cmd_callback(self, msg: Twist):
        # FIXED: Added debug log so you can confirm messages arrive
        self.vx       = msg.linear.x
        self.vy       = msg.linear.y
        self.vz       = msg.linear.z
        self.yaw_rate = msg.angular.z
        self.get_logger().info(
            f"Teleop received → vx={self.vx:.2f} vy={self.vy:.2f} "
            f"vz={self.vz:.2f} yaw={self.yaw_rate:.2f}",
            throttle_duration_sec=0.5
        )

    def arm_callback(self, msg: Bool):
        if msg.data:
            self.arm_requested    = True
            self.disarm_requested = False
            self.get_logger().info(">>> ARM request received from teleop")
        else:
            self.disarm_requested = True
            self.arm_requested    = False
            self.get_logger().info(">>> DISARM request received from teleop")

    # ── PX4 helpers ───────────────────────────────────────────────────

    def get_timestamp(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg                  = VehicleCommand()
        msg.timestamp        = self.get_timestamp()
        msg.command          = command
        msg.param1           = param1
        msg.param2           = param2
        msg.target_system    = 1
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        self.vehicle_command_pub.publish(msg)

    def publish_offboard_control_mode(self):
        msg              = OffboardControlMode()
        msg.timestamp    = self.get_timestamp()
        msg.position     = False
        msg.velocity     = True
        msg.acceleration = False
        msg.attitude     = False
        msg.body_rate    = False
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self):
        msg              = TrajectorySetpoint()
        msg.timestamp    = self.get_timestamp()
        msg.velocity     = [self.vx, -self.vy, -self.vz]  # ENU → NED
        msg.position     = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.yawspeed     = self.yaw_rate
        self.trajectory_pub.publish(msg)

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0, param2=6.0)
        self.get_logger().info(">>> Sent OFFBOARD mode command")

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info(">>> Sent ARM command")

    def disarm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.arm_requested    = False
        self.disarm_requested = False
        self.setpoint_counter = 0
        self.get_logger().info(">>> Sent DISARM command")

    def is_armed(self):
        return self.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def is_offboard(self):
        return self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    # ── Main loop ─────────────────────────────────────────────────────

    def timer_callback(self):
        # Always stream — PX4 needs this at >2Hz or exits offboard
        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        # Gate: don't arm until enough setpoints sent
        if self.setpoint_counter < self.SETPOINTS_BEFORE_OFFBOARD:
            self.setpoint_counter += 1
            self.get_logger().info(
                f"Pre-streaming: {self.setpoint_counter}/{self.SETPOINTS_BEFORE_OFFBOARD}",
                throttle_duration_sec=1.0)
            return

        # Arm sequence: offboard first, then arm
        if self.arm_requested and not self.is_armed():
            self.engage_offboard_mode()
            self.arm()
            return

        # Re-engage offboard if it dropped
        if self.is_armed() and not self.is_offboard():
            self.engage_offboard_mode()
            self.get_logger().warn(
                "Armed but not OFFBOARD — resending",
                throttle_duration_sec=1.0)

        # Disarm
        if self.disarm_requested:
            self.disarm()

        # Status log
        self.get_logger().info(
            f"[{'ARMED' if self.is_armed() else 'DISARMED'}] "
            f"[{'OFFBOARD' if self.is_offboard() else f'nav={self.nav_state}'}] "
            f"pos=({self.local_x:.1f},{self.local_y:.1f},{self.local_z:.1f}) "
            f"vx={self.vx:.2f} vy={self.vy:.2f} vz={self.vz:.2f}",
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = OffboardController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()