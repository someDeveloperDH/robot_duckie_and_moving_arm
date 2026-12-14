#!/usr/bin/env python3
"""R3 경로점 따기: 지금 Isaac Sim SO-101 자세(/joint_states)를 YAML 한 줄로 출력

  python3 r3_teach.py
  -> 팔을 원하는 자세로 둔 뒤 터미널에 경로점 이름(예: pre_grasp)을 치고 Enter
  -> r3_waypoints.yaml 에 붙여 넣을 줄이 출력되고 taught_waypoints.yaml 에도 쌓임
  끝내기: q 입력 또는 Ctrl+C

팔을 자세로 옮기는 방법 (R3_가이드.md 4장):
  - R4 leader arm 원격조작으로 맞추기 (가장 편함)
  - ros2 topic pub 으로 관절값을 직접 보내며 조금씩 맞추기
"""
import threading

import isaac_ros_env  # noqa: F401  Isaac Sim 내장 rclpy 경로 설정 (같은 폴더에 둘 것)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


class Teach(Node):
    def __init__(self, topic):
        super().__init__("so101_teach")
        self.q = None
        self.create_subscription(JointState, topic, self.on_state, 10)

    def on_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.q = [pos[j] for j in JOINTS]


def main():
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument("--state-topic", default="/joint_states")
    p.add_argument("--out", default="taught_waypoints.yaml")
    a = p.parse_args()

    rclpy.init()
    node = Teach(a.state_topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print("경로점 이름을 치고 Enter (q 로 종료)")
    try:
        while True:
            name = input("> ").strip()
            if name == "q":
                break
            if not name:
                continue
            if node.q is None:
                print(f"{a.state_topic} 를 아직 못 받음. Isaac Sim 이 Play 상태인지 확인")
                continue
            vals = ", ".join(f"{x:.3f}" for x in node.q)
            line = f"  - {{name: {name}, q: [{vals}]}}"
            print(line)
            with open(a.out, "a") as f:
                f.write(line + "\n")
    except (KeyboardInterrupt, EOFError):
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
