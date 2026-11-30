"""Publish ideal D435i samples using the physical camera's factory parameters.

IR images are grayscale renderings, and depth is ideal MuJoCo geometry.
Neither IR projection nor stereo matching is simulated.
"""

from copy import deepcopy

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                      qos_profile_sensor_data)
from realsense2_camera_msgs.msg import Extrinsics
from sensor_msgs.msg import CameraInfo, Image, Imu

from simulation_bringup.d435i_geometry import align_depth_to_color_fast, depth_to_uint16


def image_array(message):
    """Read an image respecting its row stride and byte order."""
    if message.encoding == '32FC1':
        dtype = np.dtype('>f4' if message.is_bigendian else '<f4')
        shape, strides = (message.height, message.width), (message.step, 4)
    elif message.encoding == 'rgb8':
        dtype = np.dtype('uint8')
        shape = (message.height, message.width, 3)
        strides = (message.step, 3, 1)
    else:
        raise ValueError(f'Unexpected MuJoCo image encoding: {message.encoding}')
    return np.ndarray(shape, dtype=dtype, buffer=message.data, strides=strides)


def make_image(array, header, encoding):
    """Build a little-endian contiguous image."""
    array = np.ascontiguousarray(array)
    message = Image()
    message.header = deepcopy(header)
    message.height, message.width = array.shape[:2]
    message.encoding = encoding
    message.is_bigendian = False
    message.step = array.strides[0]
    message.data = array.tobytes()
    return message


def camera_info(header, size, intrinsics, baseline=0.0):
    """Describe the calibrated pinhole geometry used by the renderer."""
    fx, fy, cx, cy = intrinsics
    info = CameraInfo()
    info.header = deepcopy(header)
    info.width, info.height = size
    info.distortion_model = 'plumb_bob'
    info.d = [0.0] * 5
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, -fx * baseline,
              0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


class D435iBridge(Node):
    """Keep timestamps from the simulator and publish driver-compatible payloads."""

    def __init__(self):
        super().__init__('d435i_bridge', namespace='camera')
        defaults = {
            'min_depth': 0.195, 'max_depth': 10.0, 'depth_scale': 0.001,
            'color_intrinsics': [907.148681640625, 906.122619628906,
                                 662.485290527344, 379.234130859375],
            'depth_intrinsics': [428.038391113281, 428.038391113281,
                                 433.985900878906, 242.831924438477],
            'color_size': [1280, 720], 'depth_size': [848, 480],
            'infra_baseline': 0.0500178709626198,
            'depth_to_color_rotation': [0.999961, 0.00701618, 0.00538706,
                                        -0.00699082, 0.999964, -0.0047118,
                                        -0.00541993, 0.00467396, 0.999974],
            'depth_to_color_translation': [0.0150442309677601,
                                           0.0000580557862122077,
                                           0.0000688227883074433],
            'depth_to_imu_translation': [-0.00552, 0.00510, 0.01174],
            'publish_legacy_head_topics': True,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.params = {key: self.get_parameter(key).value for key in defaults}
        if not 0 < self.params['min_depth'] < self.params['max_depth'] <= 65.535:
            raise ValueError('Depth limits must satisfy 0 < min_depth < max_depth <= 65.535m')
        self.publishers_by_topic = {}
        self.subscriptions_kept = []
        self.imu_count = 0
        for stream in ('color', 'depth', 'infra1', 'infra2', 'aligned_depth_to_color'):
            name = ('image_rect_raw' if stream in ('depth', 'infra1', 'infra2')
                    else 'image_raw')
            self.add_publisher(Image, f'/camera/camera/{stream}/{name}')
            self.add_publisher(CameraInfo, f'/camera/camera/{stream}/camera_info')
        for stream in ('gyro', 'accel'):
            self.add_publisher(Imu, f'/camera/camera/{stream}/sample')
        if self.params['publish_legacy_head_topics']:
            self.add_publisher(Image, '/head_camera/color/image_raw')
            self.add_publisher(Image, '/head_camera/depth/image_raw')
            self.add_publisher(CameraInfo, '/head_camera/color/camera_info')
        self.subscribe(Image, '/camera/_sim/color/rgb', self.on_color)
        self.subscribe(Image, '/camera/_sim/depth_float', self.on_depth)
        self.subscribe(Image, '/camera/_sim/infra1/rgb', self.on_infra1)
        self.subscribe(Image, '/camera/_sim/infra2/rgb', self.on_infra2)
        self.subscribe(Imu, '/camera/_sim/imu', self.on_imu)
        self.extrinsics_publishers = []
        translations = {
            'color': self.params['depth_to_color_translation'],
            'infra1': [0.0, 0.0, 0.0],
            'infra2': [-self.params['infra_baseline'], 0.0, 0.0],
            'gyro': self.params['depth_to_imu_translation'],
            'accel': self.params['depth_to_imu_translation'],
        }
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for target, translation in translations.items():
            pub = self.create_publisher(
                Extrinsics, f'/camera/camera/extrinsics/depth_to_{target}', qos)
            extrinsics = Extrinsics()
            rotation = (self.params['depth_to_color_rotation'] if target == 'color'
                        else np.eye(3).ravel().tolist())
            extrinsics.rotation = np.asarray(rotation).reshape(3, 3).flatten(order='F').tolist()
            extrinsics.translation = list(translation)
            pub.publish(extrinsics)
            self.extrinsics_publishers.append(pub)
        self.get_logger().info(
            'D435i ideal factory-calibrated model; NOT_VALIDATED')

    def add_publisher(self, message_type, topic):
        self.publishers_by_topic[topic] = self.create_publisher(
            message_type, topic,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    def publish(self, topic, message):
        self.publishers_by_topic[topic].publish(message)

    def subscribe(self, message_type, topic, callback):
        self.subscriptions_kept.append(self.create_subscription(
            message_type, topic, callback, qos_profile_sensor_data))

    def publish_info(self, stream, header, baseline=0.0):
        key = 'color' if stream in ('color', 'aligned_depth_to_color') else 'depth'
        info = camera_info(header, self.params[f'{key}_size'],
                           self.params[f'{key}_intrinsics'], baseline)
        self.publish(f'/camera/camera/{stream}/camera_info', info)
        return info

    def on_color(self, message):
        if (message.width, message.height) != tuple(self.params['color_size']):
            self.get_logger().error('Unexpected color dimensions')
            return
        message.header.frame_id = 'camera_color_optical_frame'
        self.publish('/camera/camera/color/image_raw', message)
        info = self.publish_info('color', message.header)
        if self.params['publish_legacy_head_topics']:
            self.publish('/head_camera/color/image_raw', message)
            self.publish('/head_camera/color/camera_info', info)

    def on_infra1(self, message):
        self.on_infra(message, 1)

    def on_infra2(self, message):
        self.on_infra(message, 2)

    def on_infra(self, message, index):
        if (message.width, message.height) != tuple(self.params['depth_size']):
            self.get_logger().error(f'Unexpected infra{index} dimensions')
            return
        rgb = image_array(message).astype(np.uint16)
        # Integer BT.601 luma, deterministic and within uint16 intermediate range.
        gray = ((77 * rgb[:, :, 0] + 150 * rgb[:, :, 1]
                 + 29 * rgb[:, :, 2]) >> 8).astype(np.uint8)
        header = deepcopy(message.header)
        header.frame_id = f'camera_infra{index}_optical_frame'
        self.publish(f'/camera/camera/infra{index}/image_rect_raw',
                     make_image(gray, header, 'mono8'))
        baseline = self.params['infra_baseline'] if index == 2 else 0.0
        self.publish_info(f'infra{index}', header, baseline)

    def on_depth(self, message):
        if (message.width, message.height) != tuple(self.params['depth_size']):
            self.get_logger().error('Unexpected depth dimensions')
            return
        depth = image_array(message)
        header = deepcopy(message.header)
        header.frame_id = 'camera_depth_optical_frame'
        limits = (self.params['min_depth'], self.params['max_depth'])
        raw = depth_to_uint16(depth, *limits, self.params['depth_scale'])
        self.publish('/camera/camera/depth/image_rect_raw', make_image(raw, header, '16UC1'))
        self.publish_info('depth', header)
        kd = camera_info(header, self.params['depth_size'],
                         self.params['depth_intrinsics']).k
        kc = camera_info(header, self.params['color_size'],
                         self.params['color_intrinsics']).k
        aligned = align_depth_to_color_fast(
            depth, kd, kc,
            (self.params['color_size'][1], self.params['color_size'][0]),
            self.params['depth_to_color_translation'],
            self.params['depth_to_color_rotation'], *limits,
            depth_scale=self.params['depth_scale'])
        header.frame_id = 'camera_color_optical_frame'
        output = make_image(aligned, header, '16UC1')
        self.publish('/camera/camera/aligned_depth_to_color/image_raw', output)
        self.publish_info('aligned_depth_to_color', header)
        if self.params['publish_legacy_head_topics']:
            self.publish('/head_camera/depth/image_raw', output)

    def on_imu(self, message):
        # D435i supplies angular velocity + specific force, not a world-frame
        # orientation. Never leak MuJoCo's ground-truth quaternion to consumers.
        message.orientation.x = message.orientation.y = message.orientation.z = 0.0
        message.orientation.w = 0.0
        message.orientation_covariance = [-1.0] + [0.0] * 8
        gyro = deepcopy(message)
        gyro.header.frame_id = 'camera_gyro_optical_frame'
        gyro.linear_acceleration.x = gyro.linear_acceleration.y = gyro.linear_acceleration.z = 0.0
        gyro.linear_acceleration_covariance = [-1.0] + [0.0] * 8
        self.publish('/camera/camera/gyro/sample', gyro)
        self.imu_count += 1
        if self.imu_count % 2 == 0:
            accel = deepcopy(message)
            accel.header.frame_id = 'camera_accel_optical_frame'
            accel.angular_velocity.x = accel.angular_velocity.y = accel.angular_velocity.z = 0.0
            accel.angular_velocity_covariance = [-1.0] + [0.0] * 8
            self.publish('/camera/camera/accel/sample', accel)


def main(args=None):
    """Start the sensor bridge."""
    rclpy.init(args=args)
    node = D435iBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
