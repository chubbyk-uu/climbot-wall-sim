#!/usr/bin/env python3
# Copyright 2026 jerry
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Apply real Brown distortion that Ogre2 cannot render to triggered frames."""

import time

from climbot_gazebo.camera_distortion import (
    apply_relative_exposure,
    load_calibration,
    make_distortion_maps,
    maps_fit_source,
    matrices,
)
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


class CameraDistortionAdapter(Node):
    """Convert Gazebo's wider ideal image into a calibrated distorted image."""

    def __init__(self):
        super().__init__('camera_distortion_adapter')
        self.declare_parameter('camera_config', '')
        self.declare_parameter('render_focal_scale', 0.83)
        self.declare_parameter('exposure_scale', 1.0)
        self.declare_parameter('output_noise_stddev', 0.004)
        self.declare_parameter('output_noise_seed', 73)
        self.declare_parameter('slow_frame_warning_ms', 500.0)
        path = str(self.get_parameter('camera_config').value)
        if not path:
            raise ValueError('camera_config must name the shared calibration YAML')
        self._camera = load_calibration(path)
        self._width = int(self._camera['image']['width_px'])
        self._height = int(self._camera['image']['height_px'])
        self._output_encoding = str(self._camera['image']['encoding'])
        if self._output_encoding != 'mono8':
            raise ValueError('inspection camera output encoding must be mono8')
        noise = float(self.get_parameter('output_noise_stddev').value)
        if not np.isfinite(noise) or not 0.0 < noise <= 0.02:
            raise ValueError('output_noise_stddev must be in (0, 0.02]')
        self._noise_dn = noise * 255.0
        noise_seed = int(self.get_parameter('output_noise_seed').value)
        if not -(2 ** 31) <= noise_seed < 2 ** 31:
            raise ValueError('output_noise_seed must fit a signed 32-bit integer')
        # OpenCV fills a reusable float32 buffer substantially faster than
        # allocating a NumPy normal array for every full-HD exposure.  This
        # process has one image callback thread, so its seeded RNG remains
        # deterministic for an acceptance run.
        cv2.setRNGSeed(noise_seed)
        self._noise = np.empty((self._height, self._width), dtype=np.float32)
        self._noisy_output = np.empty(
            (self._height, self._width), dtype=np.uint8)
        self._slow_frame_warning_s = 1e-3 * float(
            self.get_parameter('slow_frame_warning_ms').value)
        if not np.isfinite(self._slow_frame_warning_s) or self._slow_frame_warning_s <= 0.0:
            raise ValueError('slow_frame_warning_ms must be positive and finite')
        scale = float(self.get_parameter('render_focal_scale').value)
        self._map_x, self._map_y = make_distortion_maps(self._camera, scale)
        if not maps_fit_source(
                self._map_x, self._map_y, self._width, self._height):
            raise ValueError(
                'render_focal_scale does not cover the distorted output')
        self._exposure_scale = float(
            self.get_parameter('exposure_scale').value)
        # Validate at startup, before an inspection task can receive a frame.
        apply_relative_exposure(np.zeros((1, 1), dtype=np.uint8),
                                self._exposure_scale)
        self._bridge = CvBridge()
        self._reported_first_frame = False
        self._frame_count = 0
        # A triggered 1920x1080 frame is task data, not a disposable video
        # preview. Best-effort dropped the 6 MB image while CameraInfo arrived.
        self._qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE)
        self._image_publisher = self.create_publisher(
            Image, '/simulation/inspection_camera/image_raw',
            self._qos)
        self._info_publisher = self.create_publisher(
            CameraInfo, '/simulation/inspection_camera/camera_info',
            self._qos)
        self.create_subscription(
            Image, '/simulation/inspection_camera/ideal_image',
            self._image_callback, self._qos)
        self.get_logger().info(
            'Ready: %dx%d Brown distortion, render focal scale %.3f, '
            'relative exposure %.3f' % (
                self._width, self._height, scale, self._exposure_scale))

    def _camera_info(self, header):
        matrix, distortion = matrices(self._camera)
        message = CameraInfo()
        message.header = header
        message.width = self._width
        message.height = self._height
        message.distortion_model = self._camera['calibration']['distortion_model']
        message.d = distortion.tolist()
        message.k = matrix.reshape(-1).tolist()
        message.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        message.p = [
            matrix[0, 0], matrix[0, 1], matrix[0, 2], 0.0,
            0.0, matrix[1, 1], matrix[1, 2], 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        return message

    def _image_callback(self, message):
        started = time.monotonic()
        if message.width != self._width or message.height != self._height:
            self.get_logger().error(
                'Rejecting ideal image with unexpected dimensions %dx%d' % (
                    message.width, message.height))
            return
        source = self._bridge.imgmsg_to_cv2(message, desired_encoding='passthrough')
        converted = time.monotonic()
        distorted = cv2.remap(
            source, self._map_x, self._map_y, interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT)
        remapped = time.monotonic()
        if distorted.ndim != 3 or distorted.shape[2] != 3:
            self.get_logger().error(
                'Rejecting ideal image that is not a three-channel RGB frame')
            return
        grayscale = cv2.cvtColor(distorted, cv2.COLOR_RGB2GRAY)
        grayscale = apply_relative_exposure(grayscale, self._exposure_scale)
        # Gazebo can return byte-identical cached renders for repeated triggers
        # even when SDF camera noise is configured. Model the industrial
        # sensor's read noise at the final mono8 stage so every exposure has
        # independent, reproducible white noise in the delivered image.
        cv2.randn(self._noise, 0.0, self._noise_dn)
        cv2.add(
            grayscale, self._noise, self._noisy_output,
            dtype=cv2.CV_8U)
        grayscale = self._noisy_output
        processed = time.monotonic()
        output = self._bridge.cv2_to_imgmsg(
            grayscale, encoding=self._output_encoding)
        output.header = message.header
        self._info_publisher.publish(self._camera_info(message.header))
        self._image_publisher.publish(output)
        finished = time.monotonic()
        self._frame_count += 1
        timing = (
            1000.0 * (converted - started),
            1000.0 * (remapped - converted),
            1000.0 * (processed - remapped),
            1000.0 * (finished - processed),
            1000.0 * (finished - started),
        )
        timing_message = (
            'Distortion frame %d timing: bridge %.1f ms, remap %.1f ms, '
            'mono/noise %.1f ms, publish %.1f ms, total %.1f ms' %
            ((self._frame_count,) + timing))
        if finished - started > self._slow_frame_warning_s:
            self.get_logger().warning(timing_message)
        elif self._frame_count % 50 == 0:
            self.get_logger().info(timing_message)
        if not self._reported_first_frame:
            self._reported_first_frame = True
            self.get_logger().info(
                'Published first distorted frame in %.1f ms' % timing[-1])


def main():
    rclpy.init()
    node = CameraDistortionAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except RCLError:
            if rclpy.ok():
                raise
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
