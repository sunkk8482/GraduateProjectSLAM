"""Publish evacuation requests from a Raspberry Pi GPIO button."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class GpioButton(Node):
    def __init__(self):
        super().__init__('gpio_button')
        import RPi.GPIO as GPIO
        self.gpio = GPIO
        self.declare_parameter('button_pin', 20)
        self.declare_parameter('debounce_ms', 1000)
        self.pin = int(self.get_parameter('button_pin').value)
        self.publisher = self.create_publisher(Bool, 'evacuation/request', 10)
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(self.pin, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.add_event_detect(self.pin, GPIO.RISING, callback=self.pressed,
                              bouncetime=int(self.get_parameter('debounce_ms').value))

    def pressed(self, _channel):
        self.publisher.publish(Bool(data=True))

    def close(self):
        self.gpio.remove_event_detect(self.pin)
        self.gpio.cleanup(self.pin)


def main(args=None):
    rclpy.init(args=args)
    node = GpioButton()
    try:
        rclpy.spin(node)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
