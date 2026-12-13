#!/usr/bin/env python3
"""ros2 명령어(ros2 topic pub/echo)가 없는 Windows용 대체 도구

Isaac Sim 폴더의 python.bat 으로 실행 (Isaac Sim 내장 ROS 2 라이브러리 사용):
  python.bat r3_tools.py echo                     # /joint_states 한 번 출력 (연결 확인)
  python.bat r3_tools.py joint shoulder_pan 0.5   # 관절 하나만 0.5 rad 로
  python.bat r3_tools.py start                    # 경로점 실행 시작 신호 (/mission/load_start)
  python.bat r3_tools.py mode teleop              # /arm_mode 바꾸기 (teleop / waypoint)
  python.bat r3_tools.py wait_loaded              # /mission/loaded 올 때까지 기다림
"""
import sys
import time

import isaac_ros_env  # noqa: F401  Isaac Sim 내장 rclpy 경로 설정 (같은 폴더에 둘 것)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String


def publish_a_few(node, pub, msg, n=5):
    """구독자가 연결될 시간을 주려고 0.2초 간격으로 몇 번 보냄 (ros2 topic pub --once 대신)"""
    time.sleep(0.5)
    for _ in range(n):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.2)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd, args = sys.argv[1], sys.argv[2:]
    rclpy.init()
    node = Node("r3_tools")
    try:
        if cmd == "echo":
            got = []
            node.create_subscription(JointState, "/joint_states", got.append, 10)
            end = time.time() + 5
            while not got and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            if got:
                for n, p in zip(got[0].name, got[0].position):
                    print(f"{n:15s} {p: .4f} rad")
            else:
                print("5초 동안 /joint_states 를 못 받음. Isaac Sim 이 Play 상태인지, Action Graph 가 있는지 확인")
        elif cmd == "joint" and len(args) == 2:
            pub = node.create_publisher(JointState, "/joint_command", 10)
            msg = JointState(name=[args[0]], position=[float(args[1])])
            publish_a_few(node, pub, msg)
            print(f"보냄: {args[0]} = {args[1]} rad")
        elif cmd == "start":
            pub = node.create_publisher(Empty, "/mission/load_start", 10)
            time.sleep(0.5)
            pub.publish(Empty())  # 시작 신호는 한 번만 (경로점 노드가 실행 중 중복은 무시하긴 함)
            rclpy.spin_once(node, timeout_sec=0.5)
            print("보냄: /mission/load_start")
        elif cmd == "mode" and len(args) == 1 and args[0] in ("teleop", "waypoint"):
            pub = node.create_publisher(String, "/arm_mode", 10)
            publish_a_few(node, pub, String(data=args[0]), n=3)
            print(f"보냄: /arm_mode = {args[0]}")
        elif cmd == "wait_loaded":
            got = []
            node.create_subscription(Empty, "/mission/loaded", got.append, 10)
            print("/mission/loaded 기다리는 중 (Ctrl+C 로 종료)")
            while not got:
                rclpy.spin_once(node, timeout_sec=0.1)
            print("받음: /mission/loaded")
        else:
            print(__doc__)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
