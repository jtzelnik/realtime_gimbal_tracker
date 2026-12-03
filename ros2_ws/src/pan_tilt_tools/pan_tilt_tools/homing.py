"""Startup homing for the pan/tilt (ROS 2 Jazzy).

Once ros2_control is up, smoothly drives yaw and pitch from wherever they are to the
home pose (homing.yaml in pan_tilt_bringup, default [0, 0]) with a quintic profile,
checks they arrived, then exits:
  exit code 0 = READY (both axes at home and settled)
  exit code 1 = FAULT (timeout, stale feedback, ...) or interrupted
pan_tilt_bringup/home.launch.py uses the exit code to start the slider GUI only after a
successful home (start_sliders:=true, which all.launch.py sets).

Owns no hardware: it only reads /joint_states and publishes to the
forward_position_controller, like the sliders do. Status messages also go out on
/pan_tilt_homing/status.
"""

import math
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String


COMMAND_TOPIC = '/forward_position_controller/commands'
STATE_TOPIC = '/joint_states'
LIST_CONTROLLERS_SERVICE = '/controller_manager/list_controllers'
CONTROLLER_NAME = 'forward_position_controller'


def quintic_blend(s):
    """Zero velocity and acceleration at both ends of a normalized move."""
    s = min(1.0, max(0.0, s))
    return 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5


class StartupCoordinator(Node):
    def __init__(self):
        super().__init__('pan_tilt_homing')
        defaults = {
            'joint_names': ['yaw_joint', 'pitch_joint'],
            'home_positions_rad': [0.0, 0.0],
            'lower_limits_rad': [-3.141592653589793, -3.141592653589793],
            'upper_limits_rad': [3.141592653589793, 3.141592653589793],
            'max_velocity_rad_s': 0.12,
            'max_acceleration_rad_s2': 0.25,
            'minimum_duration_s': 2.0,
            'update_rate_hz': 25.0,
            'startup_timeout_s': 30.0,
            'feedback_timeout_s': 0.6,
            'completion_timeout_s': 5.0,
            'position_tolerance_rad': 0.0175,
            'settle_time_s': 0.5,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = lambda key: self.get_parameter(key).value
        self.joints = list(p('joint_names'))
        self.home = tuple(float(x) for x in p('home_positions_rad'))
        self.lower = tuple(float(x) for x in p('lower_limits_rad'))
        self.upper = tuple(float(x) for x in p('upper_limits_rad'))
        self.max_velocity = float(p('max_velocity_rad_s'))
        self.max_acceleration = float(p('max_acceleration_rad_s2'))
        self.minimum_duration = float(p('minimum_duration_s'))
        self.update_rate = float(p('update_rate_hz'))
        self.startup_timeout = float(p('startup_timeout_s'))
        self.feedback_timeout = float(p('feedback_timeout_s'))
        self.completion_timeout = float(p('completion_timeout_s'))
        self.tolerance = float(p('position_tolerance_rad'))
        self.settle_time = float(p('settle_time_s'))
        self._validate_parameters()

        # Best-effort subscriber can receive joint states from reliable or
        # best-effort joint_state_broadcaster publishers.
        feedback_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, STATE_TOPIC, self._feedback, feedback_qos)
        self.command_pub = self.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', status_qos)
        self.client = self.create_client(ListControllers, LIST_CONTROLLERS_SERVICE)
        self.service_future = None
        self.last_controller_check = float('-inf')
        self.controller_active = False
        self.controller_check_at = 0.0

        self.start_at = time.monotonic()
        self.positions = {}
        self.feedback_times = {}
        self.feedback_counts = {joint: 0 for joint in self.joints}
        self.phase = 'WAITING'
        self.initial = None
        self.move_start = 0.0
        self.duration = 0.0
        self.within_tolerance_since = None
        self.last_command = None
        self._publish_status('WAITING: controller and live joint states')
        self.create_timer(1.0 / self.update_rate, self._tick)

    def _validate_parameters(self):
        if len(self.joints) != 2 or self.joints != ['yaw_joint', 'pitch_joint']:
            raise ValueError('joint_names must be [yaw_joint, pitch_joint], in controller order')
        if any(len(x) != 2 for x in (self.home, self.lower, self.upper)):
            raise ValueError('home_positions_rad and joint limits must each have two entries')
        if any(not math.isfinite(x) for seq in (self.home, self.lower, self.upper) for x in seq):
            raise ValueError('non-finite home position or limit')
        for index, joint in enumerate(self.joints):
            if not self.lower[index] < self.upper[index]:
                raise ValueError(f'bad limits for {joint}')
            if not self.lower[index] <= self.home[index] <= self.upper[index]:
                raise ValueError(f'home outside limits for {joint}')
        for name in (
            'max_velocity', 'max_acceleration', 'minimum_duration',
            'update_rate', 'startup_timeout', 'feedback_timeout',
            'completion_timeout', 'tolerance', 'settle_time'
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be a positive finite number')

    def _publish_status(self, message):
        msg = String()
        msg.data = message
        self.status_pub.publish(msg)
        self.get_logger().info(message)

    def _feedback(self, msg):
        now = time.monotonic()
        for name, position in zip(msg.name, msg.position):
            if name in self.joints and math.isfinite(position):
                self.positions[name] = float(position)
                self.feedback_times[name] = now
                self.feedback_counts[name] += 1

    def _fresh_feedback(self, now):
        return all(
            joint in self.positions
            and now - self.feedback_times.get(joint, 0.0) <= self.feedback_timeout
            for joint in self.joints
        )

    def _check_controller(self, now):
        # Use the real controller_manager service, not simply a topic subscriber count.
        if self.service_future is not None:
            return
        if now - self.last_controller_check < 0.5:
            return
        self.last_controller_check = now
        if self.client.service_is_ready():
            self.service_future = self.client.call_async(ListControllers.Request())
            self.service_future.add_done_callback(self._on_controllers)

    def _on_controllers(self, future):
        self.service_future = None
        try:
            result = future.result()
            self.controller_active = any(
                controller.name == CONTROLLER_NAME and controller.state == 'active'
                for controller in result.controller
            )
            self.controller_check_at = time.monotonic()
        except Exception as exc:
            self.get_logger().warning(f'Controller manager check failed: {exc}')
            self.controller_active = False

    def _command(self, targets):
        msg = Float64MultiArray()
        msg.data = [float(value) for value in targets]
        self.command_pub.publish(msg)
        self.last_command = tuple(targets)

    def _fault(self, reason):
        if self.phase == 'FAULT':
            return
        was_homing = self.phase == 'HOMING'
        self.phase = 'FAULT'
        # Best-effort hold at the measured position if feedback remains valid.
        # This is NOT an emergency stop: the controller retains its last command.
        now = time.monotonic()
        if was_homing and self._fresh_feedback(now) and self.controller_active:
            hold = tuple(self.positions[joint] for joint in self.joints)
            if all(self.lower[i] <= hold[i] <= self.upper[i] for i in range(2)):
                self._command(hold)
        self.get_logger().error(f'FAULT: {reason}')
        self._publish_status(f'FAULT: {reason}')

    def _start_homing(self, now):
        current = tuple(self.positions[joint] for joint in self.joints)
        for i, joint in enumerate(self.joints):
            if not self.lower[i] <= current[i] <= self.upper[i]:
                self._fault(
                    f'{joint} starts at {current[i]:.3f} rad outside '
                    f'[{self.lower[i]:.3f}, {self.upper[i]:.3f}] rad; '
                    'no command issued. Verify travel and update driver/URDF limits first.'
                )
                return
        self.initial = current
        largest_move = max(abs(self.home[i] - current[i]) for i in range(2))
        # Quintic blend has max normalized slope 1.875 and acceleration ~5.774.
        self.duration = max(
            self.minimum_duration,
            1.875 * largest_move / self.max_velocity,
            math.sqrt(5.774 * largest_move / self.max_acceleration),
        )
        self.move_start = now
        self.phase = 'HOMING'
        self._publish_status(
            f'HOMING: from yaw={current[0]:+.3f}, pitch={current[1]:+.3f} rad '
            f'to {self.home}; nominal duration {self.duration:.2f}s'
        )
        # First command matches the measured joint positions; no startup jump.
        self._command(current)

    def _tick(self):
        now = time.monotonic()
        if self.phase in ('READY', 'FAULT'):
            return
        self._check_controller(now)
        if self.phase == 'WAITING':
            if now - self.start_at > self.startup_timeout:
                self._fault('Timed out waiting for active controller and fresh joint feedback')
                return
            if not self.controller_active or now - self.controller_check_at > 1.5:
                return
            if not self._fresh_feedback(now):
                return
            if not all(self.feedback_counts[j] >= 2 for j in self.joints):
                return
            if self.command_pub.get_subscription_count() < 1:
                return
            self._start_homing(now)
            return

        if not self.controller_active or now - self.controller_check_at > 1.5:
            self._fault('Controller is not confirmed active')
            return
        if not self._fresh_feedback(now):
            self._fault('Joint feedback became stale during homing')
            return
        elapsed = now - self.move_start
        if elapsed > self.duration + self.completion_timeout:
            self._fault('Joint positions did not settle at home before timeout')
            return
        phase_fraction = elapsed / self.duration
        progress = quintic_blend(phase_fraction)
        target = tuple(
            self.initial[i] + progress * (self.home[i] - self.initial[i])
            for i in range(2)
        )
        self._command(target)
        if elapsed < self.duration:
            return
        arrived = all(
            abs(self.positions[joint] - self.home[i]) <= self.tolerance
            for i, joint in enumerate(self.joints)
        )
        if arrived:
            if self.within_tolerance_since is None:
                self.within_tolerance_since = now
            elif now - self.within_tolerance_since >= self.settle_time:
                self.phase = 'READY'
                self._publish_status('READY: yaw and pitch verified at configured home positions')
        else:
            self.within_tolerance_since = None


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 1
    try:
        node = StartupCoordinator()
        # Run until homing is decided either way, then exit so launch files can react
        # (home.launch.py starts the sliders only on exit code 0).
        while rclpy.ok() and node.phase not in ('READY', 'FAULT'):
            rclpy.spin_once(node, timeout_sec=0.1)
        exit_code = 0 if node.phase == 'READY' else 1
        # Keep spinning briefly so the last messages (status, and on FAULT the hold
        # command) actually leave the process before it exits. _tick does nothing more
        # once the phase is READY or FAULT.
        flush_until = time.monotonic() + 0.5
        while rclpy.ok() and time.monotonic() < flush_until:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
