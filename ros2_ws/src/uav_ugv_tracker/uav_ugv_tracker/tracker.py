import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    VehicleLocalPosition,
    VehicleStatus,
    VehicleLandDetected,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
)

from uav_ugv_tracker.ugv_tracker import UGVPoseHandler
from uav_ugv_tracker.state_machine import (
    UAVStateMachine,
    FlightState,
)
from uav_ugv_tracker.csv_logger import DistanceLogger


class UAVTracker(Node):
    """ROS 2 UAV tracker for the UAV-UGV mission."""

    def __init__(self):
        super().__init__('uav_ugv_tracker')

        # Mission parameters.
        self.declare_parameter('ugv_pose_topic', '/ugv/pose')
        self.declare_parameter('ugv_input_frame', 'enu')
        self.declare_parameter('max_pose_age', 1.0)
        self.declare_parameter('tracking_tolerance', 2.0)
        self.declare_parameter('hover_altitude', 5.0)
        self.declare_parameter('assist_altitude', 1.5)
        self.declare_parameter('stationary_duration', 3.0)
        self.declare_parameter('assist_hold_duration', 3.0)
        self.declare_parameter('landing_offset', 1.0)
        self.declare_parameter('landing_duration', 5.0)
        self.declare_parameter('enable_px4_commands', False)
        self.declare_parameter('csv_path', 'uav_ugv_distance.csv')

        self.ugv_topic = self.get_parameter(
            'ugv_pose_topic'
        ).value

        self.tracking_tolerance = float(
            self.get_parameter('tracking_tolerance').value
        )
        self.hover_altitude = float(
            self.get_parameter('hover_altitude').value
        )
        self.assist_altitude = float(
            self.get_parameter('assist_altitude').value
        )
        self.stationary_duration = float(
            self.get_parameter('stationary_duration').value
        )
        self.assist_hold_duration = float(
            self.get_parameter('assist_hold_duration').value
        )
        self.landing_offset = float(
            self.get_parameter('landing_offset').value
        )
        self.landing_duration = float(
            self.get_parameter('landing_duration').value
        )
        self.enable_px4_commands = bool(
            self.get_parameter('enable_px4_commands').value
        )

        max_pose_age = float(
            self.get_parameter('max_pose_age').value
        )

        if (
            self.tracking_tolerance <= 0.0
            or self.hover_altitude <= 0.0
            or self.assist_altitude <= 0.0
            or self.landing_duration <= 0.0
        ):
            raise ValueError('Mission distances and durations must be positive.')

        self.pose_handler = UGVPoseHandler(
            max_pose_age=max_pose_age,
            input_frame=self.get_parameter('ugv_input_frame').value,
        )

        self.state_machine = UAVStateMachine(
            max_pose_age=max_pose_age
        )

        self.distance_logger = DistanceLogger(
            self.get_parameter('csv_path').value
        )

        # Vehicle and mission state.
        self.uav_position = None
        self.uav_position_valid = False

        self.takeoff_start_z = None
        self.last_ugv_position = None
        self.stationary_since = None

        self.hold_position = None
        self.landing_position = None
        self.landing_start_z = None
        self.landing_start_time = None
        self.assist_hold_since = None

        self.px4_timestamp_anchor = None
        self.monotonic_timestamp_anchor = None

        self.vehicle_armed = False
        self.preflight_ok = False
        self.vehicle_failsafe = False
        self.vehicle_nav_state = None
        self.vehicle_landed = False
        self.vehicle_at_rest = False

        self.last_command_ack = None
        self.last_command_result = None

        self.offboard_warmup_since = None
        self.last_offboard_request = 0.0
        self.last_arm_request = 0.0
        self.last_disarm_request = 0.0

        self.last_invalid_pose_warning = 0.0

        # PX4 uses best-effort QoS.
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # UGV pose publisher uses reliable QoS.
        ugv_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # PX4 subscriptions.
        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            px4_qos,
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v5',
            self.status_callback,
            px4_qos,
        )

        self.land_detected_sub = self.create_subscription(
            VehicleLandDetected,
            '/fmu/out/vehicle_land_detected',
            self.land_detected_callback,
            px4_qos,
        )

        self.command_ack_sub = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack_v2',
            self.command_ack_callback,
            px4_qos,
        )

        # UGV pose subscription.
        self.ugv_sub = self.create_subscription(
            PoseStamped,
            self.ugv_topic,
            self.ugv_callback,
            ugv_qos,
        )

        # PX4 publishers.
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            px4_qos,
        )

        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            px4_qos,
        )

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            px4_qos,
        )

        # 10 Hz control loop: exceeds the required 2 Hz heartbeat.
        self.control_timer = self.create_timer(
            0.1,
            self.control_loop,
        )

        self.get_logger().info('UAV-UGV tracker initialized.')
        self.get_logger().info(
            f'UGV pose topic: {self.ugv_topic}'
        )
        self.get_logger().info(
            f'Tracking tolerance: {self.tracking_tolerance:.2f} m'
        )
        self.get_logger().info(
            f'Hover altitude: {self.hover_altitude:.2f} m'
        )

        if self.enable_px4_commands:
            self.get_logger().warning(
                'PX4 commands enabled. PX4 preflight checks are required.'
            )
        else:
            self.get_logger().warning(
                'PX4 command execution disabled. Software-test mode.'
            )

    # ---------------------------------------------------------
    # PX4 vehicle commands
    # ---------------------------------------------------------

    def send_vehicle_command(
        self,
        timestamp,
        command,
        param1=0.0,
        param2=0.0,
    ):
        """Publish a PX4 vehicle command."""
        msg = VehicleCommand()
        msg.timestamp = timestamp

        msg.param1 = float(param1)
        msg.param2 = float(param2)

        msg.param3 = 0.0
        msg.param4 = 0.0
        msg.param5 = 0.0
        msg.param6 = 0.0
        msg.param7 = 0.0

        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.confirmation = 0
        msg.from_external = True

        self.vehicle_command_pub.publish(msg)

    def request_offboard(self, timestamp):
        """Request PX4 Offboard mode after setpoint warmup."""
        now = time.monotonic()

        if self.offboard_warmup_since is None:
            self.offboard_warmup_since = now
            return

        if now - self.offboard_warmup_since < 1.0:
            return

        if now - self.last_offboard_request < 2.0:
            return

        self.send_vehicle_command(
            timestamp,
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0,
        )

        self.last_offboard_request = now

        self.get_logger().info(
            'PX4 Offboard mode activation requested.'
        )

    def request_arm(self, timestamp):
        """Request arming only after PX4 enters Offboard mode."""
        if not self.enable_px4_commands:
            return

        if not self.preflight_ok or self.vehicle_failsafe:
            return

        if self.vehicle_armed:
            return

        if (
            self.vehicle_nav_state
            != VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ):
            return

        now = time.monotonic()

        if now - self.last_arm_request < 2.0:
            return

        self.send_vehicle_command(
            timestamp,
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
        )

        self.last_arm_request = now

        self.get_logger().warning(
            'PX4 arming requested after preflight and Offboard checks.'
        )

    def request_disarm(self, timestamp):
        """Request disarming only after confirmed touchdown."""
        if not self.enable_px4_commands:
            return

        if not (
            self.vehicle_landed
            and self.vehicle_at_rest
            and self.vehicle_armed
        ):
            return

        now = time.monotonic()

        if now - self.last_disarm_request < 2.0:
            return

        self.send_vehicle_command(
            timestamp,
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,
        )

        self.last_disarm_request = now

        self.get_logger().warning(
            'Touchdown confirmed; PX4 disarm requested.'
        )

    # ---------------------------------------------------------
    # PX4 callbacks
    # ---------------------------------------------------------

    def status_callback(self, msg):
        self.vehicle_armed = (
            msg.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

        self.preflight_ok = msg.pre_flight_checks_pass
        self.vehicle_failsafe = msg.failsafe
        self.vehicle_nav_state = msg.nav_state

    def command_ack_callback(self, msg):
        """Record PX4 vehicle command acknowledgements."""
        self.last_command_ack = msg.command
        self.last_command_result = msg.result

        if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().info(
                f'PX4 accepted command {msg.command}.'
            )
        else:
            self.get_logger().warning(
                f'PX4 command {msg.command} result: {msg.result}'
            )

    def land_detected_callback(self, msg):
        self.vehicle_landed = msg.landed
        self.vehicle_at_rest = msg.at_rest

    def position_callback(self, msg):
        """Receive PX4 local position in NED coordinates."""
        if not (msg.xy_valid and msg.z_valid):
            self.uav_position_valid = False
            return

        self.uav_position = (
            float(msg.x),
            float(msg.y),
            float(msg.z),
        )

        self.uav_position_valid = True

        if self.takeoff_start_z is None:
            self.takeoff_start_z = self.uav_position[2]

            self.get_logger().info(
                'Initial PX4 NED position recorded.'
            )

        self.px4_timestamp_anchor = int(msg.timestamp)
        self.monotonic_timestamp_anchor = time.monotonic_ns()

    # ---------------------------------------------------------
    # UGV pose and timestamp handling
    # ---------------------------------------------------------

    def ugv_callback(self, msg):
        """Validate the incoming UGV pose without blocking."""
        now = self.get_clock().now().nanoseconds / 1e9

        if not self.pose_handler.update(msg, now):
            if time.monotonic() - self.last_invalid_pose_warning > 2.0:
                self.get_logger().warning(
                    'Rejected invalid or stale UGV pose.'
                )
                self.last_invalid_pose_warning = time.monotonic()
            return

        position = self.pose_handler.latest_position
        current = (position.x, position.y)

        if self.last_ugv_position is None:
            self.last_ugv_position = current
            self.stationary_since = now
            return

        movement = math.hypot(
            current[0] - self.last_ugv_position[0],
            current[1] - self.last_ugv_position[1],
        )

        if movement >= 0.15:
            self.last_ugv_position = current
            self.stationary_since = now

    def pose_age(self):
        """Return the age of the latest accepted UGV pose."""
        if self.pose_handler.latest_position is None:
            return float('inf')

        now = self.get_clock().now().nanoseconds / 1e9

        return (
            now
            - self.pose_handler.latest_position.timestamp
        )

    def ugv_at_goal(self):
        """Check whether the UGV has remained stationary."""
        if self.stationary_since is None:
            return False

        now = self.get_clock().now().nanoseconds / 1e9

        return (
            self.pose_handler.is_fresh(now)
            and now - self.stationary_since
            >= self.stationary_duration
        )

    # ---------------------------------------------------------
    # PX4 timestamp and setpoint publishing
    # ---------------------------------------------------------

    def px4_timestamp(self):
        """Convert monotonic elapsed time to PX4 timestamp."""
        if self.px4_timestamp_anchor is None:
            return None

        elapsed = (
            time.monotonic_ns()
            - self.monotonic_timestamp_anchor
        ) // 1000

        return self.px4_timestamp_anchor + elapsed

    def publish_heartbeat(self, timestamp):
        """Publish Offboard heartbeat."""
        msg = OffboardControlMode()
        msg.timestamp = timestamp

        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        self.offboard_pub.publish(msg)

    def publish_setpoint(self, timestamp, x, y, z):
        """Publish a local NED position setpoint."""
        msg = TrajectorySetpoint()
        msg.timestamp = timestamp

        msg.position = [
            float(x),
            float(y),
            float(z),
        ]

        msg.velocity = [float('nan')] * 3
        msg.acceleration = [float('nan')] * 3
        msg.jerk = [float('nan')] * 3

        msg.yaw = float('nan')
        msg.yawspeed = float('nan')

        self.setpoint_pub.publish(msg)

    # ---------------------------------------------------------
    # Mission control
    # ---------------------------------------------------------

    def select_landing_position(self, ugv):
        """Choose a landing point beside the UGV."""
        dx = self.uav_position[0] - ugv.x
        dy = self.uav_position[1] - ugv.y

        norm = math.hypot(dx, dy)

        if norm < 0.1:
            dx = 1.0
            dy = 0.0
            norm = 1.0

        offset = min(self.landing_offset, 1.0)

        self.landing_position = (
            ugv.x + offset * dx / norm,
            ugv.y + offset * dy / norm,
            ugv.z,
        )

        self.landing_start_z = self.uav_position[2]
        self.landing_start_time = time.monotonic()

        self.get_logger().info(
            'Landing point beside UGV selected.'
        )

    def get_hold_setpoint(self):
        """Return the fixed position captured on entering HOLD."""
        if self.hold_position is None:
            return self.uav_position

        return self.hold_position

    def control_loop(self):
        """Execute the non-blocking 10 Hz mission controller."""
        timestamp = self.px4_timestamp()

        if timestamp is None:
            return

        if not self.uav_position_valid or self.uav_position is None:
            return

        # Publish heartbeat before mission processing.
        self.publish_heartbeat(timestamp)

        now = self.get_clock().now().nanoseconds / 1e9

        fresh = self.pose_handler.is_fresh(now)
        age = self.pose_age()
        ugv = self.pose_handler.latest_position

        previous_state = self.state_machine.state

        # Takeoff completion is measured using PX4 NED position.
        takeoff_complete = False

        if (
            previous_state == FlightState.TAKEOFF
            and self.takeoff_start_z is not None
        ):
            climbed = (
                self.takeoff_start_z
                - self.uav_position[2]
            )

            takeoff_complete = (
                climbed >= self.hover_altitude - 0.3
            )

        # Assistance completion requires fresh UGV data.
        assist_complete = False

        if (
            previous_state == FlightState.ASSIST
            and fresh
            and ugv is not None
        ):
            assist_target_z = (
                ugv.z - self.assist_altitude
            )

            horizontal_error = math.hypot(
                self.uav_position[0] - ugv.x,
                self.uav_position[1] - ugv.y,
            )

            vertical_error = abs(
                self.uav_position[2] - assist_target_z
            )

            within_assist_tolerance = (
                horizontal_error <= self.tracking_tolerance
                and vertical_error <= 0.3
            )

            if within_assist_tolerance:
                if self.assist_hold_since is None:
                    self.assist_hold_since = now

                assist_complete = (
                    now - self.assist_hold_since
                    >= self.assist_hold_duration
                )
            else:
                self.assist_hold_since = None
        else:
            self.assist_hold_since = None

        # State machine update.
        self.state_machine.update(
            ugv_visible=fresh,
            pose_age=age,
            ugv_at_goal=self.ugv_at_goal(),
            takeoff_complete=takeoff_complete,
            assist_complete=assist_complete,
            landed=(
                self.vehicle_landed
                and self.vehicle_at_rest
            ),
            disarmed=not self.vehicle_armed,
        )

        state = self.state_machine.state

        # Capture a fixed position when entering HOLD.
        if (
            state == FlightState.HOLD
            and previous_state != FlightState.HOLD
        ):
            self.hold_position = self.uav_position

            self.get_logger().warning(
                'UGV pose lost. Holding last UAV position.'
            )

        if (
            state == FlightState.TRACK
            and previous_state == FlightState.HOLD
        ):
            self.hold_position = None

            self.get_logger().info(
                'Fresh UGV pose recovered. Resuming tracking.'
            )

        # Reset assistance timer on entry.
        if (
            state == FlightState.ASSIST
            and previous_state != FlightState.ASSIST
        ):
            self.assist_hold_since = None

        # Select landing position on LAND entry.
        if (
            state == FlightState.LAND
            and previous_state != FlightState.LAND
        ):
            if fresh and ugv is not None:
                self.select_landing_position(ugv)
            else:
                self.get_logger().error(
                    'Cannot select landing point: UGV pose is stale.'
                )

        # Default: maintain current position.
        target_x, target_y, target_z = self.uav_position

        # SEARCH: wait at the initial position for a valid UGV pose.
        if state == FlightState.SEARCH:
            pass

        # TAKEOFF: climb vertically to 5 m.
        elif state == FlightState.TAKEOFF:
            target_x = self.uav_position[0]
            target_y = self.uav_position[1]
            target_z = (
                self.takeoff_start_z
                - self.hover_altitude
            )

        # TRACK: follow only a fresh UGV pose.
        elif state == FlightState.TRACK:
            if fresh and ugv is not None:
                target_x = ugv.x
                target_y = ugv.y
                target_z = ugv.z - self.hover_altitude

                distance = math.hypot(
                    self.uav_position[0] - ugv.x,
                    self.uav_position[1] - ugv.y,
                )

                self.distance_logger.log_distance(
                    now,
                    self.uav_position[0],
                    self.uav_position[1],
                    ugv.x,
                    ugv.y,
                )

                if distance > self.tracking_tolerance:
                    self.get_logger().warning(
                        f'Tracking error: {distance:.2f} m'
                    )
            else:
                # Never use a stale UGV target.
                target_x, target_y, target_z = (
                    self.get_hold_setpoint()
                )

        # HOLD: maintain the last safe UAV position.
        elif state == FlightState.HOLD:
            target_x, target_y, target_z = (
                self.get_hold_setpoint()
            )

        # ASSIST: descend to the assistance altitude.
        elif state == FlightState.ASSIST:
            if fresh and ugv is not None:
                target_x = ugv.x
                target_y = ugv.y
                target_z = ugv.z - self.assist_altitude

                self.distance_logger.log_distance(
                    now,
                    self.uav_position[0],
                    self.uav_position[1],
                    ugv.x,
                    ugv.y,
                )
            else:
                # Hold position if the pose becomes stale.
                target_x, target_y, target_z = (
                    self.uav_position
                )

        # LAND: descend gradually beside the UGV.
        elif state == FlightState.LAND:
            if self.landing_position is not None:
                target_x = self.landing_position[0]
                target_y = self.landing_position[1]

                elapsed = (
                    time.monotonic()
                    - self.landing_start_time
                )

                progress = min(
                    elapsed / self.landing_duration,
                    1.0,
                )

                ground_z = self.landing_position[2]

                target_z = (
                    self.landing_start_z
                    + progress
                    * (ground_z - self.landing_start_z)
                )
            else:
                # Do not invent a landing point.
                target_x, target_y, target_z = (
                    self.uav_position
                )

        elif state == FlightState.DONE:
            target_x, target_y, target_z = (
                self.uav_position
            )

        # Publish the target at 10 Hz.
        self.publish_setpoint(
            timestamp,
            target_x,
            target_y,
            target_z,
        )

        # PX4 command sequence.
        if self.enable_px4_commands:
            if self.vehicle_failsafe:
                self.get_logger().error(
                    'PX4 reports failsafe. No new arm or mode request.'
                )
                self.offboard_warmup_since = None
                return

            if not self.preflight_ok:
                self.offboard_warmup_since = None
                return

            if (
                self.vehicle_nav_state
                != VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                self.request_offboard(timestamp)
            elif not self.vehicle_armed:
                self.request_arm(timestamp)

            if state == FlightState.LAND:
                self.request_disarm(timestamp)


def main(args=None):
    """Start the UAV tracker ROS 2 node."""
    rclpy.init(args=args)

    node = UAVTracker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
