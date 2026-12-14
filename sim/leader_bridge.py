"""Map an externally published leader JointState to the simulator-only teleop topic."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess
from threading import Thread
import time

import rclpy
from sensor_msgs.msg import JointState

from eval_topics import LEADER_COMMAND


def calibrated_positions(message, source_names, coefficients, limits):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        return None
    raw = dict(zip(message.name, message.position))
    if not all(name in raw for name in source_names):
        return None
    ordered = [raw[name] for name in source_names]
    target = [q * scale + zero for q, (scale, zero) in zip(ordered, coefficients)]
    if all(math.isfinite(q) and lower <= q <= upper for q, (lower, upper) in zip(target, limits)):
        return ordered, target
    return None


def synthetic_calibration(names):
    return {name: dict(source=f"demo_{name}", rad_per_unit=(-1)**i * 2 * math.pi / 4096,
                       zero_rad=-2048 * ((-1)**i * 2 * math.pi / 4096))
            for i, name in enumerate(names)}


def add_synthetic_source(node, topic, ready, source_names, coefficients):
    source = node.create_publisher(JointState, topic, 10)
    started = time.monotonic()

    def simulate_encoders():
        delta = 0.20 * math.sin(1.4 * (time.monotonic() - started))
        target = list(ready)
        target[0] += delta
        target[3] -= 0.5 * delta
        encoders = [(q - zero) / gain for q, (gain, zero) in zip(target, coefficients)]
        source.publish(JointState(name=source_names, position=encoders))

    node.create_timer(0.04, simulate_encoders)


def add_ros_conversion(node, *, topic, names, source_names, coefficients, limits, mode):
    publisher = node.create_publisher(JointState, LEADER_COMMAND, 10)
    last_log = -math.inf

    def convert(message):
        nonlocal last_log
        result = calibrated_positions(message, source_names, coefficients, limits)
        if result is None:
            return
        raw, target = result
        publisher.publish(JointState(name=names, position=target))
        now = time.monotonic()
        if now - last_log >= 1:
            print(f"R4_MAP {mode} | raw={[round(q, 2) for q in raw]} | "
                  f"target_rad={[round(q, 3) for q in target]}", flush=True)
            last_log = now

    if topic is not None:
        node.create_subscription(JointState, topic, convert, 10)
    return convert


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path, nargs="?")
    parser.add_argument("--input-topic", default="/leader/joint_states")
    parser.add_argument("--port", help="Read a local leader directly with the existing LeRobot environment")
    parser.add_argument("--synthetic", action="store_true", help="Send clearly labeled simulated encoder inputs")
    parser.add_argument("--seconds", type=float, help="Stop the demo input after this many wall-clock seconds")
    args = parser.parse_args()
    if args.seconds is not None and not 0 < args.seconds < math.inf:
        parser.error("--seconds must be finite and positive")
    plan = json.loads(Path(__file__).with_name("waypoints.json").read_text(encoding="utf-8"))
    names = plan["joints"]
    if args.synthetic:
        if args.port or args.calibration:
            parser.error("--synthetic does not take a port or a physical calibration file")
        calibration = synthetic_calibration(names)
    elif args.calibration:
        calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
    else:
        parser.error("Supply the physical leader calibration or use --synthetic")
    channels = [calibration[name] for name in names]
    source_names = [entry["source"] for entry in channels]
    try:
        coefficients = [(float(entry["rad_per_unit"]), float(entry["zero_rad"])) for entry in channels]
    except (TypeError, ValueError, KeyError):
        parser.error("Fill in rad_per_unit and zero_rad from the measured leader calibration")
    if (len(set(source_names)) != len(names) or not all(source_names)
            or any(not math.isfinite(scale) or not math.isfinite(zero) or scale == 0
                   for scale, zero in coefficients)):
        parser.error("Provide a distinct leader channel and finite nonzero calibration per joint")
    if args.input_topic == LEADER_COMMAND:
        parser.error("The leader input must differ from the simulator teleop command topic")

    rclpy.init(args=[])
    node = rclpy.create_node("evaluation_leader_bridge")
    mode = "SYNTHETIC" if args.synthetic else "USB" if args.port else "ROS_INPUT"
    print(f"R4_SOURCE {mode} | input={args.port or args.input_topic} | output={LEADER_COMMAND}", flush=True)
    convert = add_ros_conversion(node, topic=None if args.port else args.input_topic, names=names,
                                 source_names=source_names, coefficients=coefficients,
                                 limits=plan["limits_rad"], mode=mode)

    child = None
    try:
        if args.port:
            python = os.getenv("LEROBOT_PYTHON", r"C:\Users\USER\Desktop\rob\.venv\Scripts\python.exe")
            env = {key: value for key, value in os.environ.items() if key not in ("PYTHONHOME", "PYTHONPATH")}
            child = subprocess.Popen([python, "-u", str(Path(__file__).with_name("leader_serial.py")), args.port],
                                     env=env, stdout=subprocess.PIPE, text=True)
            samples = deque(maxlen=1)

            def read_samples():
                for line in child.stdout:
                    samples.append(json.loads(line))

            def forward_sample():
                if samples:
                    payload = samples.popleft()
                    convert(JointState(name=list(payload), position=list(map(float, payload.values()))))
                elif child.poll() is not None:
                    raise RuntimeError(f"LeRobot leader reader exited with code {child.returncode}")

            Thread(target=read_samples, daemon=True).start()
            node.create_timer(0.02, forward_sample)
        elif args.synthetic:
            add_synthetic_source(node, args.input_topic, plan["waypoints"][0]["q_rad"], source_names, coefficients)
        if args.seconds is None:
            rclpy.spin(node)
        else:
            deadline = time.monotonic() + args.seconds
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if child and child.poll() is None:
            child.terminate()
            child.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
