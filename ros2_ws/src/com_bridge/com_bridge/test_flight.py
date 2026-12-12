#!/usr/bin/env python3
import rclpy
import time
import sys
import termios
import tty
import select
import math  # Added for rotation math
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleStatus,
    VehicleLocalPosition,
)

CLIMB_RATE    = 1.5   # m/s
DESCEND_RATE  = 1.5   # m/s
XY_SPEED      = 2.0   # m/s
YAW_SPEED     = 1.0   # rad/s
STEP_DISTANCE = 1.0   # m, per position step

class DirectFlight(Node):
    def __init__(self):
        super().__init__('direct_flight')

        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        sub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', px4_qos)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', px4_qos)
        self.cmd_pub      = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', px4_qos)

        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v2', self.status_cb, sub_qos)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.position_cb, sub_qos)

        self.nav_state    = 255
        self.arming_state = 0
        self.pos_x        = 0.0  # North (m)
        self.pos_y        = 0.0  # East (m)
        self.pos_z        = 0.0  # Down (m)
        self.xy_valid     = False
        self.heading      = 0.0  # Current yaw in radians
        self.counter      = 0
        self.armed        = False

        # Position target [north, east, down]. None = velocity control
        self.target     = None
        self.target_yaw = 0.0

        # Internal state (Body Frame)
        self.cmd_vx  = 0.0  # Forward(+) / Backward(-)
        self.cmd_vy  = 0.0  # Right(+) / Left(-)
        self.cmd_vz  = 0.0  # Up(+) / Down(-)
        self.cmd_yaw = 0.0  # CW(+) / CCW(-)

        self.timer = self.create_timer(0.02, self.loop)
        self.print_help()

    def print_help(self):
        print("\n" + "="*55)
        print("  DIRECT FLIGHT CONTROLLER (Heading-Oriented)")
        print("="*55)
        print("  SPACE       = Arm + Engage Offboard")
        print("  X           = Disarm / Stop")
        print("  W / S       = Climb / Descend")
        print("  Arrow Keys  = Move relative to current facing")
        print(f"  I / K       = Step Forward / Backward {STEP_DISTANCE} m")
        print(f"  J / L       = Step Left / Right {STEP_DISTANCE} m")
        print("  A / D       = Rotate (Yaw) Left / Right")
        print("  H           = Hover (Full Stop)")
        print("  Q           = Emergency Disarm")
        print("="*55 + "\n")

    def status_cb(self, msg):
        self.nav_state    = msg.nav_state
        self.arming_state = msg.arming_state

    def position_cb(self, msg):
        self.pos_x = msg.x
        self.pos_y = msg.y
        self.pos_z = msg.z
        self.xy_valid = msg.xy_valid
        self.heading = msg.heading # PX4 heading is in radians

    def ts(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def move_position(self, forward=0.0, right=0.0):
        """
        Move a fixed distance (m) relative to the current heading,
        then hold that position. Negative forward = backward,
        negative right = left.
        """
        if not (self.is_armed() and self.is_offboard() and self.xy_valid):
            print("[STEP IGNORED] Need armed, offboard and a valid position")
            return
        if self.pos_z > -0.5:  # NED: less than 0.5 m above origin
            print("[STEP IGNORED] Climb first (W), then press H")
            return

        cos_h = math.cos(self.heading)
        sin_h = math.sin(self.heading)
        d_north = forward * cos_h - right * sin_h
        d_east  = forward * sin_h + right * cos_h

        # Clear velocity commands so they don't resume later
        self.cmd_vx = self.cmd_vy = self.cmd_vz = self.cmd_yaw = 0.0
        self.target = [self.pos_x + d_north, self.pos_y + d_east, self.pos_z]
        self.target_yaw = self.heading
        print(f"[STEP] Target N: {self.target[0]:.1f} | E: {self.target[1]:.1f}")

    def send_offboard(self):
        msg = OffboardControlMode()
        msg.timestamp = self.ts()
        msg.position = self.target is not None
        msg.velocity = self.target is None
        msg.acceleration, msg.attitude, msg.body_rate = False, False, False
        self.offboard_pub.publish(msg)

    def send_setpoint(self):
        """
        Publishes a position setpoint if a target is active, otherwise
        transforms Body-Frame velocities to Local-Frame (NED)
        based on current drone heading.
        """
        msg = TrajectorySetpoint()
        msg.timestamp = self.ts()

        if self.target is not None:
            msg.position = [float(v) for v in self.target]
            msg.velocity = [float('nan')] * 3
            msg.yaw      = float(self.target_yaw)
            msg.yawspeed = float('nan')
        else:
            # Rotation Matrix for Heading
            # Local North = vx*cos(psi) - vy*sin(psi)
            # Local East  = vx*sin(psi) + vy*cos(psi)
            cos_h = math.cos(self.heading)
            sin_h = math.sin(self.heading)

            # Body to NED conversion
            # Note: In our mapping cmd_vy+ is Right, cmd_vx+ is Forward
            vel_north = self.cmd_vx * cos_h - self.cmd_vy * sin_h
            vel_east  = self.cmd_vx * sin_h + self.cmd_vy * cos_h
            vel_down  = -self.cmd_vz  # Up is negative Down

            msg.velocity = [vel_north, vel_east, vel_down]
            msg.position = [float('nan')] * 3
            msg.yawspeed = self.cmd_yaw
            msg.yaw      = float('nan') # Crucial: tells PX4 to use yawspeed

        self.setpoint_pub.publish(msg)

    def send_cmd(self, cmd, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.ts()
        msg.command, msg.param1, msg.param2 = cmd, p1, p2
        msg.target_system = msg.target_component = 1
        msg.source_system = msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def is_armed(self): return self.arming_state == 2
    def is_offboard(self): return self.nav_state == 14

    def read_key(self):
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        if dr:
            ch = sys.stdin.read(1)
            if ch == '\x1b':
                seq = sys.stdin.read(2)
                return '\x1b' + seq
            return ch
        return None

    def loop(self):
            self.counter += 1
            self.send_offboard()
            self.send_setpoint()

            if self.counter < 50: return

            key = self.read_key()

            # Any velocity, yaw, hover or disarm key cancels the position target
            if key is not None and (key.lower() in ('w', 's', 'a', 'd', 'h', 'x', 'q')
                                    or key.startswith('\x1b[')):
                self.target = None

            if key is None: pass
            elif key == '\x03': raise KeyboardInterrupt()

            # --- SYSTEM COMMANDS ---
            elif key == ' ':
                if not self.is_armed():
                    print("[ARMING]")
                    self.target = None
                    self.send_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=6.0)
                    time.sleep(0.1)
                    self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

            elif key.lower() == 'x' or key.lower() == 'q':
                self.cmd_vx = self.cmd_vy = self.cmd_vz = self.cmd_yaw = 0.0
                self.send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=0.0)

            elif key.lower() == 'h':
                print("[HOVER]")
                self.cmd_vx = self.cmd_vy = self.cmd_vz = self.cmd_yaw = 0.0

            # --- POSITION STEPS ---
            elif key.lower() == 'i':
                self.move_position(forward=STEP_DISTANCE)
            elif key.lower() == 'k':
                self.move_position(forward=-STEP_DISTANCE)
            elif key.lower() == 'j':
                self.move_position(right=-STEP_DISTANCE)
            elif key.lower() == 'l':
                self.move_position(right=STEP_DISTANCE)

            # --- VERTICAL (Independent) ---
            elif key.lower() == 'w': 
                self.cmd_vz = CLIMB_RATE
            elif key.lower() == 's': 
                self.cmd_vz = -DESCEND_RATE

            # --- DIRECTIONAL COMMANDS (Interrupts Yaw) ---
            elif key == '\x1b[A': # Up Arrow (Forward)
                self.cmd_vx = XY_SPEED
                self.cmd_vy = 0.0
                self.cmd_yaw = 0.0  # STOP YAW
                print(f"[FORWARD] relative to heading {math.degrees(self.heading):.1f}°")

            elif key == '\x1b[B': # Down Arrow (Backward)
                self.cmd_vx = -XY_SPEED
                self.cmd_vy = 0.0
                self.cmd_yaw = 0.0  # STOP YAW
                print("[BACKWARD]")

            elif key == '\x1b[D': # Left Arrow (Strafe Left)
                self.cmd_vy = -XY_SPEED
                self.cmd_vx = 0.0
                self.cmd_yaw = 0.0  # STOP YAW
                print("[LEFT]")

            elif key == '\x1b[C': # Right Arrow (Strafe Right)
                self.cmd_vy = XY_SPEED
                self.cmd_vx = 0.0
                self.cmd_yaw = 0.0  # STOP YAW
                print("[RIGHT]")

            # --- YAW COMMANDS (Interrupts Movement) ---
            elif key.lower() == 'a':
                self.cmd_yaw = -YAW_SPEED
                self.cmd_vx = 0.0   # STOP MOVING
                self.cmd_vy = 0.0   # STOP MOVING
                print("  Rotating Left...")

            elif key.lower() == 'd':
                self.cmd_yaw = YAW_SPEED
                self.cmd_vx = 0.0   # STOP MOVING
                self.cmd_vy = 0.0   # STOP MOVING
                print("  Rotating Right...")

            # Status Update
            if self.counter % 50 == 0:
                deg = math.degrees(self.heading)
                # Ensure degrees are 0-360 for easier reading
                if deg < 0: deg += 360
                mode = 'POSITION' if self.target is not None else 'VELOCITY'
                print(f"[STATUS] {mode} | Heading: {deg:.1f}° | N: {self.pos_x:.1f} E: {self.pos_y:.1f} Z: {self.pos_z:.1f}m")

def main():
    settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    rclpy.init()
    node = DirectFlight()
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
