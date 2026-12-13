"""External ROS 2 client using the Humble libraries included with Isaac Sim."""

import argparse
import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    led = actions.add_parser("led")
    led.add_argument("color", choices=("red", "green", "blue"))
    speed = actions.add_parser("speed")
    speed.add_argument("v", type=float)
    speed.add_argument("w", type=float)
    speed.add_argument("seconds", type=float, nargs="?", default=1.0)
    wheel = actions.add_parser("wheel")
    wheel.add_argument("side", choices=("left", "right"))
    wheel.add_argument("rate", type=float)
    wheel.add_argument("seconds", type=float, nargs="?", default=1.0)
    actions.add_parser("camera")
    actions.add_parser("joints")
    actions.add_parser("topics")
    args = parser.parse_args()

    rclpy.init(args=[])
    node = rclpy.create_node("duckie_cli")

    def publish_for(topic, kind, message, stop, seconds):
        publisher = node.create_publisher(kind, topic, 10)
        deadline = time.monotonic() + 5
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if publisher.get_subscription_count() == 0:
            raise RuntimeError(f"No subscriber for {topic}")
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            publisher.publish(message)
            time.sleep(0.05)
        for _ in range(3):
            publisher.publish(stop)
            time.sleep(0.05)

    try:
        if args.action == "led":
            client = node.create_client(SetParameters, "/duckie_led_control")
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError("LED service unavailable")
            value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=args.color)
            future = client.call_async(SetParameters.Request(parameters=[Parameter(name="color", value=value)]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done() or not future.result().results[0].successful:
                raise RuntimeError("LED service did not confirm the color")
            print(f"LED service acknowledged {args.color}")
        elif args.action == "speed":
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = args.v, args.w
            publish_for("/duckie/cmd_vel", Twist, cmd, Twist(), args.seconds)
        elif args.action == "wheel":
            publish_for(f"/duckie/wheel_{args.side}_cmd", Float32, Float32(data=args.rate), Float32(), args.seconds)
        elif args.action == "topics":
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.05)
            print(json.dumps(dict(node.get_topic_names_and_types()), indent=2))
            print(json.dumps(dict(node.get_service_names_and_types()), indent=2))
        else:
            messages = []
            if args.action == "camera":
                node.create_subscription(Image, "/duckie/camera/image_raw", messages.append, qos_profile_sensor_data)
            else:
                node.create_subscription(JointState, "/so101/joint_states", messages.append, 10)
            deadline = time.monotonic() + 7
            while not messages and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not messages:
                raise RuntimeError(f"No {args.action} message received")
            message = messages[0]
            if args.action == "camera":
                print(f"{message.width}x{message.height} {message.encoding}, {len(message.data)} bytes, {message.header.frame_id}")
            else:
                print(json.dumps(dict(zip(message.name, message.position)), indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
