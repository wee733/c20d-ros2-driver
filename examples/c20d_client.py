#!/usr/bin/env python3
"""Synchronous rclpy client. Running this file prints one feedback sample."""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from c20d_driver.msg import AngularRateCommand, AttitudeCommand, GimbalState, RelativeAngleCommand
from c20d_driver.srv import DeviceCommand


class C20DClient(Node):
    """Use from one thread without a separate executor; methods spin this node."""

    def __init__(self, driver='/c20d_driver'):
        super().__init__('c20d_client')
        self.attitude = self.create_publisher(AttitudeCommand, driver + '/command/attitude', 1)
        self.relative = self.create_publisher(RelativeAngleCommand, driver + '/command/relative_angle', 1)
        self.rate = self.create_publisher(AngularRateCommand, driver + '/command/angular_rate', 1)
        self.device = self.create_client(DeviceCommand, driver + '/device_command')
        self.sample = None
        self.create_subscription(GimbalState, driver + '/state', self._on_state, qos_profile_sensor_data)

    def _on_state(self, sample):
        self.sample = sample

    def _wait(self, predicate, description, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(description)
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.05))

    def read_state(self, timeout=2.0):
        self.sample = None
        self._wait(lambda: self.sample is not None, 'No gimbal feedback', timeout)
        return self.sample

    def _publish(self, publisher, msg):
        self._wait(publisher.get_subscription_count, 'No driver subscription', 2.0)
        msg.header.stamp = self.get_clock().now().to_msg()
        publisher.publish(msg)

    def set_attitude(self, roll_deg, pitch_deg):
        self._publish(self.attitude, AttitudeCommand(roll_deg=float(roll_deg), pitch_deg=float(pitch_deg)))

    def set_relative_angle(self, roll_deg, pitch_deg):
        self._publish(self.relative, RelativeAngleCommand(roll_deg=float(roll_deg), pitch_deg=float(pitch_deg)))

    def set_angular_rate(self, roll_deg_s, pitch_deg_s):
        self._publish(self.rate, AngularRateCommand(roll_deg_s=float(roll_deg_s), pitch_deg_s=float(pitch_deg_s)))

    def center(self):
        self._publish(self.relative, RelativeAngleCommand(center_roll=True, center_pitch=True))

    def look_down(self):
        if not self.device.wait_for_service(timeout_sec=2.0):
            raise TimeoutError('Device command service unavailable')
        future = self.device.call_async(DeviceCommand.Request(command=DeviceCommand.Request.MANUAL))
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if not future.done():
            self.device.remove_pending_request(future)
            raise TimeoutError('Timed out waiting for hold acknowledgement')
        reply = future.result()
        if not reply.accepted:
            raise RuntimeError(reply.message)
        self.set_relative_angle(0, -90)


if __name__ == '__main__':
    rclpy.init()
    client = C20DClient()
    try:
        print(client.read_state().relative_angle_rpy)
    finally:
        client.destroy_node()
        rclpy.shutdown()
