"""ROS 2 transport for both robot drivers, vision, and the mission manager."""

import math
from uuid import uuid4

import numpy as np
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float32, String

from controller import IMAGE_HEIGHT, IMAGE_WIDTH, WHEEL_LIMIT, LineFollower
from eval_topics import LEADER_COMMAND
from scene import RADIUS, TRACK

LED_SERVICE = "/duckie_led_control"
CAMERA_TOPIC = "/duckie/camera/image_raw"
CMD_VEL = "/duckie/cmd_vel"
WHEEL_TOPICS = ("/duckie/wheel_left_cmd", "/duckie/wheel_right_cmd")
ARRIVED = "/mission/arrived"
START_LOADING = "/mission/start_loading"
LOADED = "/mission/loaded"
MISSION_FAILED = "/mission/failed"
ARM_COMMAND = "/so101/joint_command"
ARM_STATE = "/so101/joint_states"
COLORS = ("red", "green", "blue")


def led_request(color):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=color)
    return SetParameters.Request(parameters=[Parameter(name="color", value=value)])


class DuckieDriver(Node):
    def __init__(self, set_led, automatic):
        super().__init__("duckiebot_driver")
        self.set_led = set_led
        self.automatic = automatic
        self.seconds = 0.0
        self.targets = np.zeros(2)
        self.last_command = np.full(2, -10.0)
        self.color = "red"
        self.camera = self.create_publisher(Image, CAMERA_TOPIC, qos_profile_sensor_data)
        self.create_subscription(Twist, CMD_VEL, self.on_twist, 10)
        self.create_subscription(Float32, WHEEL_TOPICS[0], lambda msg: self.on_wheel(msg, 0), 10)
        self.create_subscription(Float32, WHEEL_TOPICS[1], lambda msg: self.on_wheel(msg, 1), 10)
        self.create_service(SetParameters, LED_SERVICE, self.on_led)

    def on_twist(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if math.isfinite(v) and math.isfinite(w):
            left, right = (v - TRACK * w / 2) / RADIUS, (v + TRACK * w / 2) / RADIUS
            self.targets[:] = np.clip([left, right], -WHEEL_LIMIT, WHEEL_LIMIT)
            self.last_command[:] = self.seconds
        else:
            self.targets[:] = 0.0

    def on_wheel(self, msg, wheel):
        if not self.automatic:
            self.targets[wheel] = np.clip(msg.data, -WHEEL_LIMIT, WHEEL_LIMIT) if math.isfinite(msg.data) else 0.0
            self.last_command[wheel] = self.seconds

    def wheel_targets(self):
        return np.where(self.seconds - self.last_command <= 0.25, self.targets, 0.0)

    def on_led(self, request, response):
        params = request.parameters
        color = params[0].value.string_value if len(params) == 1 else ""
        valid = (len(params) == 1 and params[0].name == "color"
                 and params[0].value.type == ParameterType.PARAMETER_STRING and color in COLORS)
        if valid:
            self.color = color
            self.set_led(color)
        response.results = [SetParametersResult(successful=valid,
                            reason="" if valid else "Expected one string parameter color: red, green or blue")]
        return response

    def publish_image(self, rgb):
        message = Image(height=IMAGE_HEIGHT, width=IMAGE_WIDTH, encoding="rgb8", step=IMAGE_WIDTH * 3)
        ns = round(self.seconds * 1e9)
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        message.header.frame_id = "duckie_front_camera_optical"
        message.data = rgb.tobytes()
        self.camera.publish(message)


class VisionNode(Node):
    def __init__(self, *, check_dock_stripe=False):
        super().__init__("duckiebot_vision")
        self.model = LineFollower(check_dock_stripe=check_dock_stripe)
        self.count = 0
        self.enabled = True
        self.state = "camera_wait"
        self.observation = None
        self.velocity = (0.0, 0.0)
        self.docked_frames = 0
        self.mission_id = uuid4().hex
        self.commands = self.create_publisher(Twist, CMD_VEL, 10)
        self.arrived = self.create_publisher(String, ARRIVED, 10)
        self.create_subscription(Image, CAMERA_TOPIC, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        if not self.enabled:
            return
        if (msg.encoding, msg.width, msg.height, msg.step) != ("rgb8", IMAGE_WIDTH, IMAGE_HEIGHT, IMAGE_WIDTH * 3):
            return
        if len(msg.data) != msg.step * msg.height:
            return
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self.observation = self.model.observe(rgb)
        v, w, self.state = self.model.command(self.observation)
        self.velocity = (v, w)
        command = Twist()
        command.linear.x, command.angular.z = v, w
        self.commands.publish(command)
        self.count += 1
        if self.state == "docked":
            self.docked_frames += 1
            if self.docked_frames == 8:
                self.arrived.publish(String(data=self.mission_id))


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        self.state = "driving"
        self.mission_id = None
        self.led = self.create_client(SetParameters, LED_SERVICE)
        self.led_future = None
        self.start_loading = self.create_publisher(String, START_LOADING, 10)
        self.create_subscription(String, ARRIVED, self.on_arrived, 10)
        self.create_subscription(String, LOADED, self.on_loaded, 10)
        self.create_subscription(String, MISSION_FAILED, self.on_failed, 10)

    def on_arrived(self, msg):
        if self.state == "driving" and msg.data:
            self.mission_id = msg.data
            self.state = "green_pending"
            self.led_future = self.led.call_async(led_request("green"))

    def on_loaded(self, msg):
        if self.state == "loading" and self.mission_id == msg.data:
            self.state = "blue_pending"
            self.led_future = self.led.call_async(led_request("blue"))

    def on_failed(self, msg):
        if self.state == "loading" and self.mission_id == msg.data:
            self.state = "red_pending"
            self.led_future = self.led.call_async(led_request("red"))

    def tick(self):
        if self.led_future is None or not self.led_future.done():
            return
        future, self.led_future = self.led_future, None
        result = future.result()
        if not result.results or not result.results[0].successful:
            self.state = "failed"
        elif self.state == "green_pending":
            self.state = "loading"
            self.start_loading.publish(String(data=self.mission_id))
        else:
            self.state = "done" if self.state == "blue_pending" else "failed"


class ArmDriver(Node):
    def __init__(self, names, limits, *, teleop=False):
        super().__init__("so101_driver")
        self.names = tuple(names)
        self.limits = np.asarray(limits)
        self.target = None
        self.received_commands = 0
        self.published_states = 0
        self.states = self.create_publisher(JointState, ARM_STATE, 10)
        self.command_topic = LEADER_COMMAND if teleop else ARM_COMMAND
        self.log_prefix = "R4" if teleop else "R3"
        self.create_subscription(JointState, self.command_topic, self.on_command, 10)

    def on_command(self, msg):
        if len(msg.name) != len(self.names) or set(msg.name) != set(self.names) or len(msg.position) != len(self.names):
            return
        values = dict(zip(msg.name, msg.position))
        q = [values[name] for name in self.names]
        if all(map(math.isfinite, q)):
            self.target = np.clip(q, self.limits[:, 0], self.limits[:, 1])
            self.received_commands += 1
            if self.received_commands == 1:
                print(f"{self.log_prefix}_COMMAND_RX {self.command_topic} {len(q)} joints", flush=True)

    def publish_state(self, position, velocity, seconds):
        msg = JointState(name=list(self.names), position=list(map(float, position)), velocity=list(map(float, velocity)))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(round(seconds * 1e9), 1_000_000_000)
        self.states.publish(msg)
        self.published_states += 1
        if self.published_states == 1:
            print(f"{self.log_prefix}_STATE_TX {ARM_STATE} {len(self.names)} joints", flush=True)


class ArmLoader(Node):
    def __init__(self, node_name, names, *, start_immediately):
        super().__init__(node_name)
        self.names = list(names)
        self.seconds = 0.0
        self.started = 0.0
        self.mission_id = "arm-only" if start_immediately else None
        self.phase = "idle"
        self.end_pending = False
        self.commands = self.create_publisher(JointState, ARM_COMMAND, 10)
        self.loaded = self.create_publisher(String, LOADED, 10)
        self.failed = self.create_publisher(String, MISSION_FAILED, 10)
        self.create_subscription(String, START_LOADING, self.on_start, 10)

    def on_start(self, msg):
        if self.mission_id is None and msg.data and self.phase == "idle":
            self.mission_id = msg.data
            self.started = self.seconds

    def send_target(self, positions):
        self.commands.publish(JointState(name=self.names, position=list(positions)))

    def finish(self, success):
        self.end_pending = False
        self.phase = "loaded" if success else "failed"
        (self.loaded if success else self.failed).publish(String(data=self.mission_id))


class ArmWaypoints(ArmLoader):
    def __init__(self, names, waypoints, *, start_immediately=False):
        super().__init__("so101_waypoints", names, start_immediately=start_immediately)
        self.waypoints = waypoints

    def tick(self, seconds):
        self.seconds = seconds
        if self.mission_id is None or self.phase in ("loaded", "failed"):
            return
        elapsed = seconds - self.started
        previous_time, _, previous_position = self.waypoints[0]
        for stop, name, position in self.waypoints[1:]:
            if elapsed < stop:
                u = float(np.clip((elapsed - previous_time) / (stop - previous_time), 0, 1))
                eased = u * u * (3 - 2 * u)
                self.phase = name
                self.send_target(previous_position + eased * (position - previous_position))
                return
            previous_time, previous_position = stop, position
        self.end_pending = True

class ArmAct(ArmLoader):
    def __init__(self, names, client, timeout, *, start_immediately=False):
        super().__init__("so101_act", names, start_immediately=start_immediately)
        self.client = client
        self.timeout = timeout
        self.error = None
        self.action_count = 0
        self.cargo_frames = 0
        self.last_rgb_time = None

    def tick(self, seconds):
        self.seconds = seconds

    def observe(self, rgb, positions, cargo_settled):
        if self.mission_id is None or self.phase in ("loaded", "failed"):
            return
        if self.seconds - self.started >= self.timeout:
            self.fail("ACT timed out before cargo settled in the tray")
            return
        if rgb is None:
            self.phase = "act_waiting_for_wrist"
            if self.seconds - (self.last_rgb_time if self.last_rgb_time is not None else self.started) >= 3.0:
                self.fail("Isaac Sim did not deliver wrist RGB frames for 3 simulated seconds")
            return
        self.last_rgb_time = self.seconds
        self.cargo_frames = self.cargo_frames + 1 if cargo_settled else 0
        if self.cargo_frames >= 8:
            self.finish(True)
            return
        try:
            target = self.client.predict(rgb, positions)
        except (RuntimeError, ValueError, OSError) as exc:
            self.fail(str(exc))
            return
        self.phase = "act_running"
        self.send_target(target)
        self.action_count += 1

    def fail(self, reason):
        self.error = reason
        print("ACT_ERROR", reason, flush=True)
        self.finish(False)
