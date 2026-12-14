"""Exercise the Duckiebot ROS 2 interfaces against the running simulation."""
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from ros_nodes import CAMERA_TOPIC, CMD_VEL, COLORS, LED_SERVICE, WHEEL_TOPICS, led_request


class InterfaceProbe(Node):
    motions = ("left", "right", "forward", "turn", "stop")

    def __init__(self):
        super().__init__("duckie_r1_probe")
        self.led = self.create_client(SetParameters, LED_SERVICE)
        self.wheels = [self.create_publisher(Float32, t, 10) for t in WHEEL_TOPICS]
        self.twist = self.create_publisher(Twist, CMD_VEL, 10)
        self.create_subscription(Image, CAMERA_TOPIC, self.on_image, qos_profile_sensor_data)
        self.frames = 0
        self.received = None
        self.led_results = {}
        self.pending = {}
        self.last_motion = None
        self.capture_enabled = True

    def on_image(self, msg):
        if self.capture_enabled and msg.encoding == "rgb8" and len(msg.data) == msg.step * msg.height:
            if self.frames == 0:
                print(f"R1_CAMERA {CAMERA_TOPIC} {msg.width}x{msg.height} {msg.encoding}", flush=True)
            self.frames += 1
            self.received = [msg.width, msg.height, msg.encoding]

    def tick(self, seconds):
        for color, future in list(self.pending.items()):
            if future.done():
                self.led_results[color] = bool(future.result().results[0].successful)
                del self.pending[color]
        color = COLORS[min(int(seconds), 2)]
        if color not in self.led_results and color not in self.pending and self.led.service_is_ready():
            self.pending[color] = self.led.call_async(led_request(color))
        step = int(seconds - 3) if seconds >= 3 else -1
        if 0 <= step < len(self.motions) and step != self.last_motion:
            topic = WHEEL_TOPICS[step] if step < 2 else CMD_VEL
            print(f"R1_MOTOR {self.motions[step]} {topic}", flush=True)
            self.last_motion = step
        if step in (0, 1):
            for idx, publisher in enumerate(self.wheels):
                publisher.publish(Float32(data=4.0 if idx == step else 0.0))
        elif step >= 2:
            cmd = Twist()
            if step == 2:
                cmd.linear.x = 0.14
            elif step == 3:
                cmd.angular.z = 1.0
            self.twist.publish(cmd)
