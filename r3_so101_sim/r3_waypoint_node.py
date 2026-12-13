#!/usr/bin/env python3
"""R3: SO-101 경로점 Pick-and-Place (ROS 2, Isaac Sim)

Isaac Sim PC에서 실행. Isaac Sim 쪽 Action Graph가
  - /joint_command (sensor_msgs/JointState) 를 구독해 Articulation Controller로 넘기고
  - /joint_states  (sensor_msgs/JointState) 를 퍼블리시해야 함 (R3_가이드.md 2장).

실행:
  python3 r3_waypoint_node.py --waypoints r3_waypoints.yaml            # 시작 신호 기다림
  python3 r3_waypoint_node.py --waypoints r3_waypoints.yaml --autostart  # 바로 1회 실행
시작 신호 (다른 터미널, R6에서는 mission manager가 보냄):
  ros2 topic pub --once /mission/load_start std_msgs/msg/Empty "{}"

동작:
  1) 시작 신호를 받으면 /arm_mode 에 "waypoint" 를 퍼블리시 (R4 원격조작 노드는 이때 명령을 멈춤)
  2) 현재 관절값(/joint_states)에서 출발해 경로점을 차례로 3차 다항식 보간으로 이동
  3) 끝나면 /mission/loaded (std_msgs/Empty) 를 한 번 퍼블리시
  - 실행 중 /arm_mode 가 "teleop" 으로 바뀌면 즉시 중단 (한 번에 한 모드만 명령)
  - 실행 중 시작 신호가 또 오면 무시 (신호 중복 처리)
  - 매 실행마다 명령값·측정값 CSV 로그 저장 (보고서 "관절 명령 로그" 증빙)
"""
import argparse
import csv
import math
import os
import time

try:
    import yaml
except ImportError:
    raise SystemExit("yaml 모듈이 없음: python.bat -m pip install pyyaml 로 설치 후 다시 실행")

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


# ---------------- 궤적 계산 (ROS 없이 시험 가능) ----------------
def cubic(q0, q1, T, t):
    """시작·끝 속도 0인 3차 다항식. q(t) = q0 + (q1-q0)(3s^2 - 2s^3), s = t/T"""
    if T <= 0:
        return list(q1)
    s = min(max(t / T, 0.0), 1.0)
    h = 3 * s * s - 2 * s * s * s
    return [a + (b - a) * h for a, b in zip(q0, q1)]


def segment_time(q0, q1, vmax, tmin):
    """3차 보간의 최대 속도 = 1.5*|dq|/T 이므로 T = 1.5*max|dq|/vmax 로 잡으면 속도 제한을 지킴"""
    dq = max(abs(b - a) for a, b in zip(q0, q1))
    return max(tmin, 1.5 * dq / vmax)


def build_plan(q_start, cfg):
    """[(이름, q0, q1, 이동시간, 정지시간), ...]"""
    vmax = float(cfg.get("max_joint_vel", 0.8))
    tmin = float(cfg.get("min_segment_time", 0.5))
    plan, q_prev = [], list(q_start)
    for wp in cfg["waypoints"]:
        q = [float(x) for x in wp["q"]]
        if len(q) != len(JOINTS):
            raise ValueError(f"경로점 '{wp['name']}' 의 q 는 {len(JOINTS)}개여야 함")
        # duration 은 최소 시간. 그보다 빨라야 속도 제한을 넘으면 자동으로 늘림
        T = segment_time(q_prev, q, vmax, max(tmin, float(wp.get("duration", 0.0))))
        plan.append((wp["name"], q_prev, q, T, float(wp.get("hold", 0.0))))
        q_prev = q
    return plan


def sample_plan(plan, t):
    """경과 시간 t 에서의 (경로점 번호, 이름, 명령값). 끝나면 None"""
    for i, (name, q0, q1, T, hold) in enumerate(plan):
        if t < T:
            return i, name, cubic(q0, q1, T, t)
        t -= T
        if t < hold:
            return i, name, list(q1)
        t -= hold
    return None


def stamp_sec(msg):
    """JointState 헤더 시간(초). Isaac Sim Action Graph 는 Read Simulation Time 을 넣으므로 sim time"""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Settle:
    """경로 계획이 끝난 뒤 팔이 실제로 멈출 때까지 기다림 (sim time 기준).

    지난 window 초 동안 모든 관절의 움직임(최대-최소)이 tol 보다 작으면 '멈춤'.
    중력 처짐 같은 정상상태 오차는 남을 수 있으므로 '목표 도달'이 아니라 '정지'를 봄.
    timeout 초 안에 안 멈추면 실패 -> 완료 신호를 보내지 않음.
    """

    def __init__(self, tol=0.005, window=0.3, timeout=5.0):
        self.tol, self.window, self.timeout = tol, window, timeout
        self.t_start = None
        self.hist = []

    def update(self, t, q):
        """'wait' / 'ok' / 'timeout'"""
        if self.t_start is None:
            self.t_start = t
        self.hist.append((t, list(q)))
        while self.hist and self.hist[0][0] < t - self.window:
            self.hist.pop(0)
        if t - self.t_start >= self.window and self.hist[-1][0] - self.hist[0][0] >= 0.8 * self.window:
            span = max(max(c) - min(c) for c in zip(*(qq for _, qq in self.hist)))
            if span < self.tol:
                return "ok"
        if t - self.t_start > self.timeout:
            return "timeout"
        return "wait"


# ---------------- ROS 2 노드 ----------------
def main():
    p = argparse.ArgumentParser()
    p.add_argument("--waypoints", required=True, help="경로점 YAML")
    p.add_argument("--cmd-topic", default="/joint_command")
    p.add_argument("--state-topic", default="/joint_states")
    p.add_argument("--start-topic", default="/mission/load_start")
    p.add_argument("--done-topic", default="/mission/loaded")
    p.add_argument("--hz", type=float, default=50.0)
    p.add_argument("--autostart", action="store_true", help="시작 신호 없이 바로 1회 실행")
    p.add_argument("--log-dir", default=os.path.expanduser("~/r3_logs"))
    a = p.parse_args()

    import isaac_ros_env  # noqa: F401  Isaac Sim 내장 rclpy 경로 설정 (같은 폴더에 둘 것)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty, String

    with open(a.waypoints) as f:
        cfg = yaml.safe_load(f)

    class WaypointNode(Node):
        def __init__(self):
            super().__init__("so101_waypoint")
            self.pub = self.create_publisher(JointState, a.cmd_topic, 10)
            self.mode_pub = self.create_publisher(String, "/arm_mode", 10)
            self.done_pub = self.create_publisher(Empty, a.done_topic, 10)
            self.create_subscription(JointState, a.state_topic, self.on_state, 10)
            self.create_subscription(Empty, a.start_topic, self.on_start, 10)
            self.create_subscription(String, "/arm_mode", self.on_mode, 10)
            self.create_timer(1.0 / a.hz, self.tick)
            self.q_meas = None
            self.t_sim = None   # /joint_states 헤더의 sim time
            self.use_sim = True
            self.settle = None
            self.plan = None
            self.t0 = None
            self.log = None
            self.pending_autostart = a.autostart
            self.get_logger().info(
                f"대기 중: {a.start_topic} 신호를 기다림 (명령 {a.cmd_topic}, 상태 {a.state_topic})")

        def on_state(self, msg):
            pos = dict(zip(msg.name, msg.position))
            if all(j in pos for j in JOINTS):
                self.q_meas = [pos[j] for j in JOINTS]
                ts = stamp_sec(msg)
                if ts > 0:
                    self.t_sim = ts

        def now(self):
            return self.t_sim if self.use_sim else time.monotonic()

        def on_mode(self, msg):
            if msg.data == "teleop" and self.plan is not None:
                self.finish(aborted=True, why="/arm_mode=teleop")

        def on_start(self, _msg):
            if self.plan is not None:
                self.get_logger().warn("이미 실행 중이라 시작 신호를 무시함")
                return
            self.start()

        def start(self):
            if self.q_meas is None:
                self.get_logger().error(f"{a.state_topic} 를 아직 못 받음. Isaac Sim 이 Play 상태인지 확인")
                return
            self.mode_pub.publish(String(data="waypoint"))
            self.plan = build_plan(self.q_meas, cfg)
            total = sum(T + h for _, _, _, T, h in self.plan)
            os.makedirs(a.log_dir, exist_ok=True)
            path = os.path.join(a.log_dir, time.strftime("run_%Y%m%d_%H%M%S.csv"))
            self.log_file = open(path, "w", newline="")
            self.log = csv.writer(self.log_file)
            self.log.writerow(["t", "waypoint"] + [f"cmd_{j}" for j in JOINTS] + [f"meas_{j}" for j in JOINTS])
            # 궤적 시계 = sim time: 시뮬이 실시간보다 느려도 명령이 앞서 나가지 않음
            self.use_sim = self.t_sim is not None
            if not self.use_sim:
                self.get_logger().warn("/joint_states stamp 가 0 -> 실제 시계 사용 (Read Simulation Time 연결 확인)")
            self.settle = None
            self.t0 = self.now()
            names = " -> ".join(n for n, *_ in self.plan)
            self.get_logger().info(f"시작: {names} (약 {total:.1f}초), 로그 {path}")

        def tick(self):
            if self.pending_autostart and self.q_meas is not None:
                self.pending_autostart = False
                self.start()
            if self.plan is None:
                return
            t = self.now() - self.t0
            if t < -1e-6:
                self.finish(aborted=True, why="sim time 이 거꾸로 감 (Stop/Play?)")
                return
            s = sample_plan(self.plan, t)
            if s is None:
                # 계획 끝 -> 마지막 자세를 계속 명령하며 팔이 실제로 멈출 때까지 대기 후 완료 신호
                q = self.plan[-1][2]
                self.pub.publish(JointState(name=JOINTS, position=q))
                if self.q_meas is None:
                    return
                if self.settle is None:
                    self.settle = Settle()
                self.log.writerow([f"{t:.3f}", "settle"] + [f"{x:.4f}" for x in q]
                                  + [f"{x:.4f}" for x in self.q_meas])
                st = self.settle.update(t, self.q_meas)
                if st == "ok":
                    self.finish(aborted=False)
                elif st == "timeout":
                    self.finish(aborted=True, why=f"{self.settle.timeout}초 안에 팔이 멈추지 않음")
                return
            i, name, q = s
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = JOINTS
            msg.position = q
            self.pub.publish(msg)
            meas = self.q_meas or [math.nan] * len(JOINTS)
            self.log.writerow([f"{t:.3f}", name] + [f"{x:.4f}" for x in q] + [f"{x:.4f}" for x in meas])

        def finish(self, aborted, why=""):
            self.plan = None
            self.settle = None
            if self.log is not None:
                self.log_file.close()
                self.log = None
            if aborted:
                self.get_logger().warn(f"중단: {why}. {a.done_topic} 는 보내지 않음")
            else:
                self.done_pub.publish(Empty())
                self.get_logger().info(f"완료: {a.done_topic} 퍼블리시")

    rclpy.init()
    node = WaypointNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
