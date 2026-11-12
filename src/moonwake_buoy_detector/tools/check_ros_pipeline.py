#!/usr/bin/env python3
"""Run real C++ listener against small synthetic ROS images. No OpenCV Python needed."""
from pathlib import Path
import subprocess
import tempfile
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from moonwake_buoy_detector.msg import BuoyDetections
from ament_index_python.packages import get_package_prefix


def run_case(ros_node, publisher, outputs, case, extra):
    log_path = Path(tempfile.mkdtemp(prefix='buoy_ros_smoke_'))
    executable = Path(get_package_prefix('moonwake_buoy_detector')) / 'lib' / 'moonwake_buoy_detector' / 'buoy_image_listener'
    command = [str(executable), '--ros-args',
               '-r', '/buoy/image_raw:=/smoke/image_raw', '-r', '/buoy/detections:=/smoke/detections',
               '-p', 'max_age_ms:=400.0', '-p', 'save_video:=false', '-p', 'save_csv:=false',
               '-p', 'output_dir:=' + str(log_path)] + extra
    with (log_path / 'node.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 12
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                rclpy.spin_once(ros_node, timeout_sec=0.1)
            if publisher.get_subscription_count() == 0:
                raise RuntimeError('Listener did not connect; see ' + str(log_path / 'node.log'))
            outputs.clear()
            for _ in range(8):
                image = Image()
                image.header.stamp = ros_node.get_clock().now().to_msg()
                image.header.frame_id = 'synthetic_camera'
                image.width = 80
                image.height = 60
                image.encoding = 'bgr8'
                image.step = image.width * 3
                pixels = bytearray([140, 70, 20] * image.width * image.height)
                if case != 'empty':
                    for y in range(15, 40):
                        for x in range(20, 50):
                            offset = (y * image.width + x) * 3
                            pixels[offset:offset + 3] = bytes([0, 220, 0])
                image.data = bytes(pixels)
                if case == 'old':
                    image.header.stamp.sec -= 5
                if case == 'bad_format':
                    image.encoding = 'unsupported_encoding'
                publisher.publish(image)
                rclpy.spin_once(ros_node, timeout_sec=0.08)
            wait_until = time.monotonic() + 1.5
            while time.monotonic() < wait_until:
                rclpy.spin_once(ros_node, timeout_sec=0.1)
            frames = [message for message in outputs if message.event == 'frame']
            expected = {'target': 'DETECTED', 'empty': 'NO_DETECTION', 'old': 'INPUT_STALE',
                        'bad_format': 'INPUT_ERROR', 'bad_config': 'CONFIG_ERROR'}[case]
            matches = [message for message in frames if message.status == expected]
            assert matches, (case, [(message.event, message.status) for message in outputs], str(log_path))
            for message in matches:
                assert message.header.frame_id == 'synthetic_camera'
                if expected != 'DETECTED':
                    assert not message.candidates, 'Error/empty output reused previous targets'
            if case == 'target':
                assert len(matches[-1].candidates) == 1
                assert matches[-1].candidates[0].x == 20
                assert not matches[-1].candidates[0].bearing_valid
                stale = [message for message in outputs if message.event == 'watchdog' and message.status == 'INPUT_STALE']
                assert stale and not stale[-1].candidates, 'Stopping images must clear targets'
            print('PASS', case, 'logs:', log_path)
        finally:
            if process.poll() is None:
                process.send_signal(2)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
    # Allow discovery to remove the previous subscriber.
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        rclpy.spin_once(ros_node, timeout_sec=0.1)


def main():
    rclpy.init()
    node = rclpy.create_node('buoy_pipeline_smoke')
    outputs = []
    publisher = node.create_publisher(Image, '/smoke/image_raw', qos_profile_sensor_data)
    subscription = node.create_subscription(BuoyDetections, '/smoke/detections', outputs.append, 10)
    try:
        for case in ['target', 'empty', 'old', 'bad_format', 'bad_config']:
            extra = ['-p', 'min_area:=-1.0'] if case == 'bad_config' else []
            run_case(node, publisher, outputs, case, extra)
        print('ALL ROS SYNTHETIC CHECKS PASSED (connectivity only, not competition accuracy)')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
