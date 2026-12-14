"""Exercise the ROS 2 leader bridge using a synthetic source and sink."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from sensor_msgs.msg import JointState

from eval_topics import LEADER_COMMAND


def main():
    root = Path(__file__).resolve().parent
    names = json.loads((root / "waypoints.json").read_text())["joints"]
    calibration = {name: {"source": f"raw_{name}", "rad_per_unit": (-1)**idx * 0.1, "zero_rad": 0.02}
                   for idx, name in enumerate(names)}
    expected = [entry["rad_per_unit"] + entry["zero_rad"] for entry in calibration.values()]
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "test-calibration.json"
        path.write_text(json.dumps(calibration), encoding="utf-8")
        with subprocess.Popen([sys.executable, str(root / "leader_bridge.py"), str(path)],
                              creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)) as bridge:
            rclpy.init(args=[])
            probe = rclpy.create_node("evaluation_leader_probe")
            src = probe.create_publisher(JointState, "/leader/joint_states", 10)
            received = []
            probe.create_subscription(JointState, LEADER_COMMAND, received.append, 10)
            try:
                deadline = time.monotonic() + 12
                while (src.get_subscription_count() == 0 or probe.count_publishers(LEADER_COMMAND) == 0) and time.monotonic() < deadline:
                    rclpy.spin_once(probe, timeout_sec=0.1)
                raw_names = [entry["source"] for entry in calibration.values()]
                src.publish(JointState(name=raw_names, position=[100.0] * 6))
                deadline = time.monotonic() + 0.7
                while time.monotonic() < deadline:
                    rclpy.spin_once(probe, timeout_sec=0.05)
                rejected = not received
                deadline = time.monotonic() + 4
                while not received and time.monotonic() < deadline:
                    src.publish(JointState(name=raw_names[::-1], position=[1.0] * 6))
                    rclpy.spin_once(probe, timeout_sec=0.15)
                sample = received[0] if received else None
                valid = bool(sample and sample.name == names and all(
                    math.isclose(a, b, abs_tol=1e-8) for a, b in zip(sample.position, expected, strict=True)))
                result = dict(synthetic=True, physical_leader_verified=False, out_of_limits_rejected=rejected,
                              converted_sample_matches=valid, expected_rad=expected,
                              measured_ros_payload_rad=list(sample.position) if sample else None)
                print(json.dumps(result, indent=2))
                if not (rejected and valid):
                    raise SystemExit(1)
            finally:
                probe.destroy_node()
                rclpy.shutdown()
                bridge.terminate()


if __name__ == "__main__":
    main()
