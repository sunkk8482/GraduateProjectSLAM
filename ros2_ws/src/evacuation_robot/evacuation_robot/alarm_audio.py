"""Detect sustained loud microphone input and publish an alarm event."""

import array
import math
import subprocess
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class AlarmAudio(Node):
    def __init__(self):
        super().__init__('alarm_audio')
        self.declare_parameter('device', 'default')
        self.declare_parameter('rms_threshold', 0.15)
        self.declare_parameter('trigger_seconds', 1.0)
        self.threshold = float(self.get_parameter('rms_threshold').value)
        self.required = max(1, math.ceil(float(self.get_parameter('trigger_seconds').value) * 10))
        if not 0.0 < self.threshold <= 1.0:
            raise ValueError('rms_threshold must be in (0, 1]')
        self.publisher = self.create_publisher(Bool, 'evacuation/alarm', 10)
        self.stop = threading.Event()
        self.process = None
        self.worker = threading.Thread(target=self.capture, daemon=True)
        self.worker.start()

    def capture(self):
        try:
            self.process = subprocess.Popen(
                ['arecord', '-q', '-D', str(self.get_parameter('device').value),
                 '-t', 'raw', '-f', 'S16_LE', '-c', '1', '-r', '16000'],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        except OSError as exc:
            self.get_logger().error('Microphone capture could not start: {}'.format(exc))
            return
        consecutive = 0
        triggered = False
        while not self.stop.is_set():
            data = self.process.stdout.read(3200)  # 100 ms of 16 kHz, 16-bit mono
            if len(data) != 3200:
                if not self.stop.is_set():
                    self.get_logger().error('Microphone capture stopped; check the ALSA device')
                break
            samples = array.array('h', data)
            if sys.byteorder != 'little':
                samples.byteswap()
            rms = math.sqrt(sum(sample * sample for sample in samples) / len(samples)) / 32768.0
            consecutive = consecutive + 1 if rms >= self.threshold else 0
            if consecutive >= self.required and not triggered:
                self.publisher.publish(Bool(data=True))
                self.get_logger().info('Sustained loud sound detected')
                triggered = True
            elif consecutive == 0:
                triggered = False

    def close(self):
        self.stop.set()
        if self.process is not None:
            self.process.terminate()
        self.worker.join(timeout=2.0)
        if self.process is not None:
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process.stdout.close()


def main(args=None):
    rclpy.init(args=args)
    node = AlarmAudio()
    try:
        rclpy.spin(node)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
