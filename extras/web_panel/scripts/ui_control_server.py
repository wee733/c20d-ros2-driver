#!/usr/bin/env python3
"""Local, authenticated HTTP bridge for the C20D embedded UI."""
import argparse
from functools import partial
import json
import mimetypes
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from c20d_driver.msg import (AngularRateCommand, AttitudeCommand, GimbalState,
                             ProportionalRateCommand, RelativeAngleCommand)
from c20d_driver.srv import DeviceCommand

from ui_control_logic import (MAX_RATE_DEG_S, ControlCore, allowed_origin,
                              availability_error, bearer_token, parse_command_request)


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


_AUTH_OPENER = build_opener(ProxyHandler({}), NoRedirect())


def validate_token(auth_url, token):
    url = auth_url + '?' + urlencode({'token': token})
    try:
        with _AUTH_OPENER.open(Request(url, headers={'Accept': 'application/json'}), timeout=2) as response:
            data = json.loads(response.read(8192))
            return response.status == 200 and isinstance(data, dict) and bool(data.get('username'))
    except HTTPError as exc:
        if exc.code in (401, 403):
            return False
        raise RuntimeError('Authentication service unavailable') from None
    except (URLError, OSError, ValueError, TypeError):
        raise RuntimeError('Authentication service unavailable') from None


def load_settings(path, teleop_enabled):
    params = yaml.safe_load(Path(path).read_text())['c20d_driver']['ros__parameters']
    for key in ('control_enabled', 'publish_joint_states', 'enable_auxiliary_interfaces'):
        if type(params[key]) is not bool:
            raise ValueError(f'{key} must be boolean')
    for key, limit in (('max_rate', 1500), ('pitch_limit', 120), ('roll_limit', 60),
                       ('command_timeout', math.inf)):
        value = params[key]
        if type(value) not in (int, float) or not math.isfinite(value) or not 0 < value <= limit:
            raise ValueError(f'invalid {key}')
    return {**params, 'max_rate': min(params['max_rate'], MAX_RATE_DEG_S),
            'teleop_enabled': teleop_enabled}


class ControlNode(Node):
    def __init__(self, cfg):
        super().__init__('c20d_web_control')
        self.control_enabled = cfg['control_enabled']
        self.teleop_enabled = cfg['teleop_enabled']
        self.max_rate_deg_s = cfg['max_rate']
        self.roll_limit_deg = cfg['roll_limit']
        self.pitch_limit_deg = cfg['pitch_limit']
        self.command_timeout_sec = cfg['command_timeout']
        self.publish_joint_states = cfg['publish_joint_states']
        self.enable_auxiliary_interfaces = cfg['enable_auxiliary_interfaces']

        self.rate_pub = self.create_publisher(AngularRateCommand, '/c20d_driver/command/angular_rate', 1)
        self.center_pub = self.create_publisher(RelativeAngleCommand, '/c20d_driver/command/relative_angle', 1)
        self.attitude_pub = self.create_publisher(AttitudeCommand, '/c20d_driver/command/attitude', 1)
        self.proportional_pub = self.create_publisher(
            ProportionalRateCommand, '/c20d_driver/command/proportional_rate', 1)

        self.feedback = None
        self.feedback_received = None
        self.feedback_lock = threading.Lock()
        self.sub = self.create_subscription(GimbalState, '/c20d_driver/state', self.on_feedback,
                                            qos_profile_sensor_data)
        self.device = self.create_client(DeviceCommand, '/c20d_driver/device_command')
        self.core = ControlCore(
            self.send_rate,
            self.send_center,
            publish_down_view=self.send_down_view,
            begin_down_fence=self.begin_down_fence,
            publish_fpv_angle=self.send_fpv_angle,
            publish_attitude=self.send_attitude,
            publish_proportional_rate=self.send_proportional_rate,
            send_device_command=self.send_device_command,
        )
        self.watchdog_timer = self.create_timer(0.05, self.core.watchdog)

    def on_feedback(self, msg):
        # Use monotonic arrival age; the ROS clock may change or be unsynchronized.
        def safe_array(values):
            return [float(v) if math.isfinite(float(v)) else None for v in values]

        data = {
            'relative_angle_rpy': safe_array(msg.relative_angle_rpy),
            'camera_attitude_rpy': safe_array(msg.camera_attitude_rpy),
            'camera_rate_rpy': safe_array(msg.camera_rate_rpy),
            'hardware_error': int(msg.hardware_error),
            'gimbal_state': int(msg.gimbal_state),
            'upright': bool(msg.upright),
            'temperature_ready': bool(msg.temperature_ready),
            'firmware_version_raw': int(msg.firmware_version_raw),
            'command_code': int(msg.command_code),
            'command_status': int(msg.command_status),
        }
        with self.feedback_lock:
            self.feedback = data
            self.feedback_received = time.monotonic()

    def send_rate(self, roll, pitch):
        msg = AngularRateCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.roll_deg_s, msg.pitch_deg_s = float(roll), float(pitch)
        self.rate_pub.publish(msg)

    def send_proportional_rate(self, roll, pitch):
        msg = ProportionalRateCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.roll_deg_s, msg.pitch_deg_s = float(roll), float(pitch)
        self.proportional_pub.publish(msg)

    def send_center(self):
        msg = RelativeAngleCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.center_roll = True
        msg.center_pitch = True
        self.center_pub.publish(msg)

    def send_fpv_angle(self, roll, pitch, sensitivity=0):
        msg = RelativeAngleCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.roll_deg, msg.pitch_deg = float(roll), float(pitch)
        msg.fpv_sensitivity = int(sensitivity)
        self.center_pub.publish(msg)

    def send_attitude(self, roll, pitch):
        msg = AttitudeCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.roll_deg, msg.pitch_deg = float(roll), float(pitch)
        self.attitude_pub.publish(msg)

    def _call_device_service(self, cmd, timeout_sec=1.5):
        request = DeviceCommand.Request()
        request.command = int(cmd)
        future = self.device.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=timeout_sec):
            self.device.remove_pending_request(future)
            return None
        return future.result()

    def begin_down_fence(self):
        request = DeviceCommand.Request()
        request.command = DeviceCommand.Request.MANUAL
        future = self.device.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())

        def wait_for_hold():
            if not done.wait(timeout=1.0):
                self.device.remove_pending_request(future)
                return False
            response = future.result()
            if not response.accepted:
                raise ValueError(response.message)
            return True
        return wait_for_hold

    def send_device_command(self, cmd):
        response = self._call_device_service(cmd, timeout_sec=1.5)
        if response is None:
            raise TimeoutError(f'Device command {cmd} timed out')
        if not response.accepted:
            raise ValueError(response.message)
        return f'Device command {cmd}: {response.message}'

    def send_down_view(self):
        error = availability_error('down_view', self.status())
        if error:
            raise ValueError(error)
        # FPV relative angle: mechanical zero looks forward, negative pitch looks down.
        # This controls both axes; keep roll at zero and do not toggle center bits.
        msg = RelativeAngleCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.roll_deg, msg.pitch_deg = 0.0, -90.0
        self.center_pub.publish(msg)

    def status(self):
        with self.feedback_lock:
            age = None if self.feedback_received is None else max(0, time.monotonic() - self.feedback_received)
            state = dict(self.feedback) if self.feedback is not None else None
        return {
            'ok': True,
            'connected': age is not None and age < 0.5,
            'feedback_age_sec': round(age, 3) if age is not None else None,
            'state': state,
            'last_command': self.core.last_command,
            'control_enabled': self.control_enabled,
            'teleop_enabled': self.teleop_enabled,
            'publish_joint_states': self.publish_joint_states,
            'enable_auxiliary_interfaces': self.enable_auxiliary_interfaces,
            'command_timeout_sec': self.command_timeout_sec,
            'max_rate_deg_s': self.max_rate_deg_s,
            'roll_limit_deg': self.roll_limit_deg,
            'pitch_limit_deg': self.pitch_limit_deg,
            'rate_subscribers': self.rate_pub.get_subscription_count(),
            'center_subscribers': self.center_pub.get_subscription_count(),
            'attitude_subscribers': self.attitude_pub.get_subscription_count(),
            'proportional_rate_subscribers': self.proportional_pub.get_subscription_count(),
            'hold_service_ready': self.device.service_is_ready(),
        }


class ControlHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, node, validator=None):
        super().__init__(address, Handler)
        self.node = node
        self.validator = validator


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt, *args):
        # In particular, never log bearer tokens or query parameters.
        return

    def respond(self, code, body):
        encoded = json.dumps(body, allow_nan=False, separators=(',', ':')).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Length', str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def authorize(self):
        if self.server.validator is None:
            port = self.server.server_port
            local_hosts = {f'{host}:{port}' for host in ('localhost', '127.0.0.1')}
            if port == 80:
                local_hosts.update(('localhost', '127.0.0.1'))
            if self.headers.get('Host', '').lower() not in local_hosts:
                self.respond(403, {'ok': False, 'error': 'Loopback host required'})
                return False
        if not allowed_origin(self.headers, self.client_address[0], self.server.server_port,
                              allow_localhost=self.server.validator is None):
            self.respond(403, {'ok': False, 'error': 'Cross-origin request denied'})
            return False
        if self.server.validator is None:
            return True
        token = bearer_token(self.headers)
        if token is None:
            self.respond(401, {'ok': False, 'error': 'Sign in to the gateway first'})
            return False
        try:
            valid = self.server.validator(token)
        except RuntimeError:
            self.respond(503, {'ok': False, 'error': 'Gateway authentication is unavailable'})
            return False
        if not valid:
            self.respond(401, {'ok': False, 'error': 'Gateway session expired; sign in again'})
            return False
        return True

    def do_GET(self):
        if not self.authorize():
            return
        path = urlsplit(self.path).path
        if path == '/status':
            self.respond(200, self.server.node.status())
            return
        ui = Path(__file__).resolve().parents[1] / 'ui'
        asset = (ui / (path.lstrip('/') or 'index.html')).resolve()
        if (self.server.validator is not None or not asset.is_relative_to(ui)
                or asset.suffix not in ('.html', '.css', '.mjs') or not asset.is_file()):
            self.respond(404, {'ok': False, 'error': 'Not found'})
            return
        data = asset.read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', mimetypes.guess_type(asset.name)[0])
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        if not self.authorize():
            self.close_connection = True
            return
        if self.path != '/command':
            self.close_connection = True
            self.respond(404, {'ok': False, 'error': 'Not found'})
            return
        try:
            if self.headers.get_content_type() != 'application/json':
                raise ValueError('Content-Type must be application/json')
            raw_length = self.headers.get('Content-Length', '')
            if not raw_length.isascii() or not raw_length.isdigit() or not 0 < int(raw_length) <= 2048:
                raise ValueError('Invalid request size')
            action, roll, pitch, client_id, seq, gesture_id, extra = parse_command_request(
                self.rfile.read(int(raw_length)))
        except ValueError as exc:
            self.close_connection = True
            self.respond(400, {'ok': False, 'error': str(exc)})
            return
        error = availability_error(action, self.server.node.status(), roll, pitch, extra)
        if error:
            self.respond(409, {'ok': False, 'error': error})
            return
        try:
            message = self.server.node.core.command(action, roll, pitch, client_id, seq, gesture_id, extra)
        except TimeoutError as exc:
            self.respond(504, {'ok': False, 'error': str(exc)})
            return
        except ValueError as exc:
            self.respond(409, {'ok': False, 'error': str(exc)})
            return
        except Exception:
            self.respond(503, {'ok': False, 'error': 'ROS command could not be published'})
            return
        self.respond(200, {'ok': True, 'message': message + '; check device feedback for execution'})


def main():
    parser = argparse.ArgumentParser(description='Serve the C20D control panel on loopback.')
    parser.add_argument('--params-file', required=True, type=Path,
                        help='ROS parameter YAML used for the c20d_driver node')
    parser.add_argument('--port', default=19291, type=int)
    parser.add_argument('--teleop-enabled', action='store_true')
    parser.add_argument('--auth-url', help='Gateway session validation endpoint for proxied API mode')
    args = parser.parse_args()
    settings = load_settings(args.params_file, args.teleop_enabled)
    rclpy.init(args=[])
    node = ControlNode(settings)
    validator = partial(validate_token, args.auth_url) if args.auth_url else None
    server = ControlHTTPServer(('127.0.0.1', args.port), node, validator)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    node.get_logger().info(f'C20D web control ready on http://127.0.0.1:{server.server_port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Do not issue a nonzero command during shutdown; the driver watchdog is
        # the independent final safeguard if this process is interrupted.
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
