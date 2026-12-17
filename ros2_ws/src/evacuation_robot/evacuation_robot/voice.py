"""Play the recorded guidance associated with each mission state."""

from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Voice(Node):
    def __init__(self):
        super().__init__('evacuation_voice')
        self.sounds = Path(get_package_share_directory('evacuation_robot')) / 'sounds'
        self.state = None
        self.process = None
        self.failed = False
        self.create_subscription(String, 'evacuation/state', self.on_state, 10)
        self.create_timer(0.5, self.tick)

    def on_state(self, msg):
        if msg.data == self.state:
            return
        self.state = msg.data
        self.failed = False
        self.stop_playback()
        self.tick()

    def tick(self):
        files = {'alarm_detected': 'first_msg_tts.wav', 'patrolling': 'msg_tts1.wav',
                 'moving_to_exit': 'msg_tts2.wav', 'exit_reached': 'msg_tts3.wav'}
        filename = files.get(self.state)
        if not filename or self.failed or (self.process and self.process.poll() is None):
            return
        if self.process is not None and self.process.returncode != 0:
            self.get_logger().error('Audio playback failed; check the ALSA output device')
            self.failed = True
            return
        if self.process is not None and self.state not in ('patrolling', 'moving_to_exit'):
            return
        try:
            self.process = subprocess.Popen(['aplay', '-q', str(self.sounds / filename)])
        except OSError as exc:
            self.get_logger().error('Audio playback could not start: {}'.format(exc))
            self.failed = True

    def stop_playback(self):
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None


def main(args=None):
    rclpy.init(args=args)
    node = Voice()
    try:
        rclpy.spin(node)
    finally:
        node.stop_playback()
        node.destroy_node()
        rclpy.shutdown()
