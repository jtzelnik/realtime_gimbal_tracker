"""Two-axis position GUI for the existing pan_tilt_bringup forward controller,
plus a laser on/off checkbox.

This node does not command anything on startup. It synchronizes its two
command sliders from /joint_states, then requires an explicit user action.
The laser checkbox starts unticked; while ticked, the GUI keeps publishing
true on /laser/enable, which is what the laser driver's dead-man wants.
"""

import math
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray


JOINT_NAMES = ('yaw_joint', 'pitch_joint')
COMMAND_TOPIC = '/forward_position_controller/commands'
FEEDBACK_TOPIC = '/joint_states'
MAX_FEEDBACK_AGE = 1.0  # seconds; block commands if feedback is stale
LIVE_MIN_INTERVAL = 0.08  # seconds between live slider publications
# laser_driver: true on /laser/enable keeps the laser on for 200 ms, so the GUI resends it on
# every tick (40 ms) while the box is ticked. /laser/state is what the ESP32 reports.
LASER_ENABLE_TOPIC = '/laser/enable'
LASER_STATE_TOPIC = '/laser/state'
MAX_CALLBACKS_PER_TICK = 50  # drain what arrived since the last tick, but never hang the GUI


class SliderNode(Node):
    def __init__(self):
        super().__init__('pan_tilt_slider_gui')
        self.declare_parameter('yaw_min_rad', -3.141592653589793)
        self.declare_parameter('yaw_max_rad', 3.141592653589793)
        self.declare_parameter('pitch_min_rad', -3.141592653589793)
        self.declare_parameter('pitch_max_rad', 3.141592653589793)
        self.limits = {
            'yaw_joint': (
                float(self.get_parameter('yaw_min_rad').value),
                float(self.get_parameter('yaw_max_rad').value)),
            'pitch_joint': (
                float(self.get_parameter('pitch_min_rad').value),
                float(self.get_parameter('pitch_max_rad').value)),
        }
        for joint, (low, high) in self.limits.items():
            if not (math.isfinite(low) and math.isfinite(high) and low < high):
                raise ValueError(f'Invalid limits for {joint}: {low}, {high}')
        self.latest = {}
        self.received_at = {}
        self.publisher = self.create_publisher(Float64MultiArray, COMMAND_TOPIC, 10)
        self.create_subscription(JointState, FEEDBACK_TOPIC, self._on_state, 10)
        self.laser_state = None  # None until the laser driver has said anything
        self.laser_publisher = self.create_publisher(Bool, LASER_ENABLE_TOPIC, 10)
        # transient_local, like the driver's publisher: we get its last state on joining
        self.create_subscription(
            Bool, LASER_STATE_TOPIC, self._on_laser_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_state(self, msg):
        for name, value in zip(msg.name, msg.position):
            if name in JOINT_NAMES and math.isfinite(value):
                self.latest[name] = float(value)
                self.received_at[name] = time.monotonic()

    def _on_laser_state(self, msg):
        self.laser_state = bool(msg.data)

    def send_laser(self, on):
        msg = Bool()
        msg.data = on
        self.laser_publisher.publish(msg)

    def feedback_is_current(self):
        now = time.monotonic()
        return all(
            name in self.latest
            and now - self.received_at.get(name, 0.0) < MAX_FEEDBACK_AGE
            for name in JOINT_NAMES
        )

    def within_limits(self, values):
        return all(
            self.limits[joint][0] <= values[joint] <= self.limits[joint][1]
            for joint in JOINT_NAMES
        )

    def publish_targets(self, values):
        if not self.feedback_is_current():
            return False, 'No recent feedback. Commands blocked.'
        if not self.within_limits(values):
            return False, 'Target outside GUI limits. Commands blocked.'
        # The order must match config/controllers.yaml: yaw_joint, pitch_joint.
        msg = Float64MultiArray()
        msg.data = [values[joint] for joint in JOINT_NAMES]
        self.publisher.publish(msg)
        return True, 'Target sent; the servos may still be moving.'


class SliderWindow:
    def __init__(self, node):
        self.node = node
        # Own executor, so each tick can work through every message that arrived since the
        # last one (/joint_states alone comes faster than one per 40 ms tick).
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.root = tk.Tk()
        self.root.title('STS3250 pan / tilt control')
        self.root.geometry('560x420')
        self.root.minsize(485, 395)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.ready = False
        self.suppress_change = False
        self.last_sent = 0.0
        self.live = tk.BooleanVar(value=False)
        self.laser = tk.BooleanVar(value=False)
        self.laser_text = tk.StringVar(value='Laser driver: not seen')
        self.status = tk.StringVar(value='Waiting for yaw and pitch joint feedback...')
        self.actual_text = {}
        self.target_text = {}
        self.target_scale = {}

        frame = ttk.Frame(self.root, padding=16)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='STS3250  |  Pan / tilt', font=('Sans', 15, 'bold')).pack(anchor='w')
        ttk.Label(frame,
            text='Drag targets in degrees. No commands are sent until you press Move or enable live control.',
            wraplength=505).pack(anchor='w', pady=(4, 12))

        for joint in JOINT_NAMES:
            block = ttk.LabelFrame(frame, text=joint, padding=8)
            block.pack(fill='x', pady=4)
            row = ttk.Frame(block)
            row.pack(fill='x')
            actual = tk.StringVar(value='Actual: waiting...')
            target = tk.StringVar(value='Target: --')
            self.actual_text[joint] = actual
            self.target_text[joint] = target
            ttk.Label(row, textvariable=actual).pack(side='left')
            ttk.Label(row, textvariable=target).pack(side='right')
            lower, upper = node.limits[joint]
            slider = ttk.Scale(block, from_=math.degrees(lower), to=math.degrees(upper),
                orient='horizontal', command=lambda value, j=joint: self.on_slider(j, value))
            slider.pack(fill='x', pady=(4, 2))
            slider.bind('<ButtonRelease-1>', self.on_slider_released)
            slider.state(['disabled'])
            self.target_scale[joint] = slider

        controls = ttk.Frame(frame)
        controls.pack(fill='x', pady=(12, 8))
        self.move_button = ttk.Button(controls, text='Move to targets', command=self.move_once)
        self.move_button.pack(side='left', padx=(0, 8))
        self.move_button.state(['disabled'])
        self.sync_button = ttk.Button(controls, text='Copy actual → targets', command=self.sync)
        self.sync_button.pack(side='left', padx=(0, 12))
        self.sync_button.state(['disabled'])
        self.live_check = ttk.Checkbutton(controls, text='Live control', variable=self.live)
        self.live_check.pack(side='left')
        self.live_check.state(['disabled'])

        laser_box = ttk.LabelFrame(frame, text='Laser', padding=8)
        laser_box.pack(fill='x', pady=(0, 8))
        ttk.Checkbutton(laser_box, text='Laser on (while ticked)', variable=self.laser,
            command=self.on_laser_toggled).pack(side='left')
        ttk.Label(laser_box, textvariable=self.laser_text).pack(side='right')
        ttk.Label(laser_box, text='Kill switch still rules. Goes off within 0.2 s if this window '
            'closes, freezes or loses the network.', foreground='#995000',
            wraplength=505).pack(side='bottom', anchor='w', pady=(6, 0))

        ttk.Label(frame, textvariable=self.status, wraplength=510).pack(anchor='w')
        ttk.Label(frame, text='Closing this GUI stops new commands, not a move already in progress.',
            foreground='#995000', wraplength=510).pack(anchor='w', pady=(6, 0))
        self.root.after(40, self.tick)

    def targets(self):
        return {j: math.radians(float(self.target_scale[j].get())) for j in JOINT_NAMES}

    def set_target_from_actual(self):
        self.suppress_change = True
        try:
            for joint in JOINT_NAMES:
                value_deg = math.degrees(self.node.latest[joint])
                self.target_scale[joint].set(value_deg)
                self.target_text[joint].set(f'Target: {value_deg:+.1f}°')
        finally:
            self.suppress_change = False

    def sync(self):
        if self.node.feedback_is_current() and self.node.within_limits(self.node.latest):
            self.set_target_from_actual()
            self.status.set('Targets copied from measured pose. No command sent.')
        else:
            self.status.set('Cannot sync: feedback is stale or outside GUI limits.')

    def on_slider(self, joint, value):
        if self.suppress_change or not self.ready:
            return
        self.target_text[joint].set(f'Target: {float(value):+.1f}°')
        if self.live.get() and time.monotonic() - self.last_sent >= LIVE_MIN_INTERVAL:
            self._publish()

    def on_slider_released(self, _event):
        # Send the final slider position even if intermediate live updates were throttled.
        if self.live.get() and self.ready:
            self._publish()

    def move_once(self):
        self._publish()

    def _publish(self):
        if not self.ready:
            return
        ok, status = self.node.publish_targets(self.targets())
        self.status.set(status)
        if ok:
            self.last_sent = time.monotonic()

    def on_laser_toggled(self):
        # Right away, not at the next tick: unticking turns it off now.
        self.node.send_laser(self.laser.get())

    def update_laser(self):
        if self.laser.get():
            self.node.send_laser(True)  # keeps the driver's 200 ms dead-man fed
        state = self.node.laser_state
        if state is None:
            self.laser_text.set('Laser driver: not seen')
        else:
            self.laser_text.set('Laser: ON' if state else 'Laser: off')

    def tick(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(MAX_CALLBACKS_PER_TICK):
            self.executor.spin_once(timeout_sec=0.0)
        self.update_laser()
        current = self.node.feedback_is_current()
        in_range = current and self.node.within_limits(self.node.latest)
        if current:
            for joint in JOINT_NAMES:
                self.actual_text[joint].set(
                    f'Actual: {math.degrees(self.node.latest[joint]):+.1f}°')
        if current and in_range and not self.ready:
            self.set_target_from_actual()
            self.ready = True
            self.status.set('Ready. Sliders match measured position; no command sent.')
        elif not current:
            self.status.set('Waiting for live /joint_states feedback. Commands blocked.')
        elif not in_range:
            self.status.set('Measured position outside GUI travel limits. Commands blocked.')
        enabled = self.ready and current and in_range
        for slider in self.target_scale.values():
            slider.state(['!disabled'] if enabled else ['disabled'])
        self.move_button.state(['!disabled'] if enabled else ['disabled'])
        self.sync_button.state(['!disabled'] if enabled else ['disabled'])
        self.live_check.state(['!disabled'] if enabled else ['disabled'])
        self.root.after(40, self.tick)

    def close(self):
        if self.laser.get():
            self.laser.set(False)
            self.node.send_laser(False)  # if this gets lost, the dead-man still ends it
        try:
            self.root.destroy()
        except tk.TclError:
            pass

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SliderNode()
        SliderWindow(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
