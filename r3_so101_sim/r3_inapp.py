"""R3 경로점 노드 - Isaac Sim 안(Script Editor)에서 실행하는 버전

Windows + Isaac Sim 내장 ROS 2 는 외부 python.bat 에서 rclpy 를 못 쓰므로,
Isaac Sim 프로세스 안에서 ROS 2 노드를 돌린다. 토픽은 그대로 ROS 2 로 주고받음:
  /joint_command (발행) -> Action Graph SubscriberJointState -> ArticulationController
  /joint_states  (구독) <- Action Graph PublisherJointState
  /arm_mode, /mission/load_start (구독), /mission/loaded (발행)

사용법:
  1) Window > Script Editor 에서 File > Open 으로 이 파일을 열고 Run (Ctrl+Enter)
     (다시 Run 하면 이전 노드는 자동으로 정리하고 새로 만듦)
  2) Play 상태에서 Script Editor 새 탭(Tab > Add Tab) 에 아래처럼 한 줄씩 쳐서 Run:
       r3.echo()                       # 현재 관절값 출력 (/joint_states 수신 확인)
       r3.joint("shoulder_pan", 0.5)   # 관절 하나 명령 (/joint_command 발행 확인)
       r3.go(0, 0, 0, 0, 0, 1.0)       # 6개 관절 한 번에 명령 (pan, lift, elbow, wflex, roll, grip)
       r3.move(0, 0, 0, 0, 0, 1.0, T=2.0)  # go 와 같지만 T초 동안 3차 보간으로 천천히 이동 (큐브 근처에서 사용)
       r3.seq([q1, q2, ...], T=2.0, hold=0.5)  # 여러 자세를 차례로 부드럽게 (각 q 는 6개 값 리스트)
       r3.jog("shoulder_lift", 0.1)    # 마지막 명령값에서 0.1 rad 만큼만 더 움직이기 (- 도 가능)
       r3.tip()                        # 그리퍼 끝과 큐브의 위치(m) 비교
       r3.teach("pre_grasp")           # 지금 '명령' 자세를 경로점 한 줄로 출력 + taught_waypoints.yaml 에 저장
       r3.start()                      # r3_waypoints.yaml 경로점 실행
       r3.mode("teleop")               # 실행 중단 (/arm_mode)
       r3.reload()                     # r3_waypoints.yaml 다시 읽기 (값 고친 뒤)
       r3.shutdown()                   # 노드 끄기
"""
import builtins
import csv
import math
import os
import sys
import time

# 스크립트·경로점 파일이 있는 폴더 (환경 변수 R3_DIR 이 있으면 그 폴더, 없으면 D:\so101 / E:\so101 중 있는 쪽)
SO101_DIR = os.environ.get("R3_DIR") or next((d for d in (r"D:\so101", r"E:\so101") if os.path.isdir(d)), r"D:\so101")
WAYPOINTS = os.path.join(SO101_DIR, "r3_waypoints.yaml")
LOG_DIR = os.path.join(SO101_DIR, "r3_logs")
TAUGHT = os.path.join(SO101_DIR, "taught_waypoints.yaml")

if SO101_DIR not in sys.path:
    sys.path.insert(0, SO101_DIR)
import importlib

import r3_waypoint_node as wp  # 궤적 계산 함수(build_plan, sample_plan)를 같이 씀
importlib.reload(wp)
import yaml

import omni.kit.app
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

JOINTS = wp.JOINTS

# 이전에 Run 한 노드가 있으면 정리
_old = getattr(builtins, "r3", None)
if _old is not None:
    try:
        _old.shutdown()
    except Exception as e:  # noqa: BLE001
        print("[r3] warning while cleaning old node:", e)

if not rclpy.ok():
    rclpy.init()


class R3InApp(Node):
    def __init__(self):
        super().__init__("so101_waypoint_inapp")
        self.pub = self.create_publisher(JointState, "/joint_command", 10)
        self.mode_pub = self.create_publisher(String, "/arm_mode", 10)
        self.done_pub = self.create_publisher(Empty, "/mission/loaded", 10)
        self.create_subscription(JointState, "/joint_states", self._on_state, 10)
        self.create_subscription(Empty, "/mission/load_start", lambda _m: self.start(), 10)
        self.create_subscription(String, "/arm_mode", self._on_mode, 10)
        self.q_meas = None
        self.t_sim = None     # 마지막 /joint_states 의 sim time (헤더 stamp)
        self.use_sim = True   # 궤적 시계: True = sim time, False = 실제 시계 (stamp 가 0 일 때 대체)
        self.settle = None    # 계획 끝난 뒤 정지 확인 단계 (wp.Settle)
        self.q_cmd = None   # 마지막으로 보낸 6개 관절 명령 (jog/teach 기준)
        self._tip_due = None  # go/jog 후 팔이 멈출 때쯤 tip 자동 출력
        self.plan = None
        self.t0 = None
        self.log = None
        self.log_file = None
        self._quiet = False   # True 면 move(): 로그·/mission/loaded 없이 부드러운 이동만
        self.reload()
        self._sub = self._subscribe_update()
        print("[r3] ready. In Play, run r3.echo() to check")

    # ---- Kit 매 프레임마다 ROS 처리 + 궤적 진행 ----
    def _subscribe_update(self):
        try:  # Kit 107+ 방식
            import carb.eventdispatcher
            return carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE, on_event=self._on_update,
                observer_name="r3_inapp_update")
        except Exception:  # noqa: BLE001  예전 방식
            return omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
                self._on_update, name="r3_inapp_update")

    def _on_update(self, _e):
        try:
            for _ in range(8):  # 쌓인 메시지를 한 프레임에 다 처리 (한 번 호출 = 콜백 1개)
                rclpy.spin_once(self, timeout_sec=0)
            self._tick()
            if self._tip_due is not None and time.monotonic() >= self._tip_due:
                self._tip_due = None
                self.tip()
        except Exception as e:  # noqa: BLE001
            print("[r3] update error:", e)

    # ---- 콜백 ----
    def _on_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.q_meas = [pos[j] for j in JOINTS]
            ts = wp.stamp_sec(msg)
            if ts > 0:
                self.t_sim = ts

    def _on_mode(self, msg):
        if msg.data == "teleop" and self.plan is not None:
            self._finish(aborted=True, why="/arm_mode=teleop")

    # ---- 사용자 명령 ----
    def reload(self):
        with open(WAYPOINTS, encoding="utf-8") as f:
            self.cfg = yaml.safe_load(f)
        print(f"[r3] loaded {len(self.cfg['waypoints'])} waypoints: {WAYPOINTS}")

    def echo(self):
        if self.q_meas is None:
            print("[r3] no /joint_states yet. Is it Playing? Is the Action Graph there?")
            return
        for j, v in zip(JOINTS, self.q_meas):
            print(f"  {j:14s} {v: .4f} rad ({math.degrees(v): .1f} deg)")

    def joint(self, name, value):
        if self.plan is not None:
            print("[r3] ignored: waypoint run in progress")
            return
        if self.q_cmd is None and self.q_meas is not None:
            self.q_cmd = list(self.q_meas)
        if self.q_cmd is not None and name in JOINTS:
            self.q_cmd[JOINTS.index(name)] = float(value)
        self.pub.publish(JointState(name=[name], position=[float(value)]))
        print(f"[r3] /joint_command sent: {name} = {value} rad")

    def go(self, *q):
        if self.plan is not None:
            print("[r3] ignored: waypoint run in progress")
            return
        if len(q) != len(JOINTS):
            print(f"[r3] need {len(JOINTS)} values: {JOINTS}")
            return
        self.q_cmd = [float(x) for x in q]
        self.pub.publish(JointState(name=JOINTS, position=self.q_cmd))
        print("[r3] go:", ", ".join(f"{j}={v:.3f}" for j, v in zip(JOINTS, self.q_cmd)))
        self._tip_due = time.monotonic() + 1.5  # 1.5초 뒤 tip 자동 출력

    def move(self, *q, T=2.0):
        """현재 명령 자세에서 q 까지 T초 동안 3차 보간으로 이동 (경로점 실행과 같은 보간)"""
        if self.plan is not None:
            print("[r3] ignored: run in progress")
            return
        if len(q) != len(JOINTS):
            print(f"[r3] need {len(JOINTS)} values: {JOINTS}")
            return
        start = self.q_cmd or self.q_meas
        if start is None:
            print("[r3] no /joint_states yet")
            return
        cfg = {"max_joint_vel": self.cfg.get("max_joint_vel", 0.8), "min_segment_time": 0.5,
               "waypoints": [{"name": "move", "q": [float(x) for x in q], "duration": float(T)}]}
        self._begin(wp.build_plan(start, cfg), quiet=True)
        print(f"[r3] move ({self.plan[0][3]:.1f} s):", ", ".join(f"{j}={v:.3f}" for j, v in zip(JOINTS, q)))

    def seq(self, poses, T=2.0, hold=0.5):
        """poses 를 차례로 3차 보간 이동 (각 이동 최소 T초, 도착 후 hold초 정지). 로그·/mission/loaded 없음"""
        if self.plan is not None:
            print("[r3] ignored: run in progress")
            return
        start = self.q_cmd or self.q_meas
        if start is None:
            print("[r3] no /joint_states yet")
            return
        wps = []
        for i, q in enumerate(poses):
            if len(q) != len(JOINTS):
                print(f"[r3] pose {i} needs {len(JOINTS)} values")
                return
            wps.append({"name": f"p{i}", "q": [float(x) for x in q], "duration": float(T), "hold": float(hold)})
        cfg = {"max_joint_vel": self.cfg.get("max_joint_vel", 0.8), "min_segment_time": 0.5, "waypoints": wps}
        self._begin(wp.build_plan(start, cfg), quiet=True)
        total = sum(Tt + h for _, _, _, Tt, h in self.plan)
        print(f"[r3] seq: {len(wps)} poses (~{total:.1f} s)")

    def jog(self, name, delta):
        if name not in JOINTS:
            print(f"[r3] unknown joint {name}. use one of {JOINTS}")
            return
        base = self.q_cmd or self.q_meas
        if base is None:
            print("[r3] no /joint_states yet")
            return
        q = list(base)
        q[JOINTS.index(name)] += float(delta)
        self.go(*q)

    def tip(self):
        import omni.usd
        from pxr import Usd, UsdGeom
        stage = omni.usd.get_context().get_stage()
        xc = UsdGeom.XformCache(Usd.TimeCode.Default())
        tip_prim = None
        for p in Usd.PrimRange(stage.GetPrimAtPath("/World/so101_new_calib/Geometry")):
            if p.GetName() == "gripper_frame_link":
                tip_prim = p
                break
        cube = stage.GetPrimAtPath("/World/Cube")
        if tip_prim is None or not cube:
            print("[r3] gripper_frame_link or /World/Cube not found")
            return
        t = xc.GetLocalToWorldTransform(tip_prim).ExtractTranslation()
        c = xc.GetLocalToWorldTransform(cube).ExtractTranslation()
        print(f"[r3] tip  x={t[0]: .3f} y={t[1]: .3f} z={t[2]: .3f}")
        print(f"[r3] cube x={c[0]: .3f} y={c[1]: .3f} z={c[2]: .3f}")
        print(f"[r3] tip-cube dx={t[0]-c[0]: .3f} dy={t[1]-c[1]: .3f} dz={t[2]-c[2]: .3f}")

    def teach(self, name):
        # 명령값을 저장: 같은 값을 다시 명령하면 같은 자세(중력 처짐 포함)가 재현됨
        q = self.q_cmd or self.q_meas
        if q is None:
            print("[r3] no /joint_states yet")
            return
        vals = ", ".join(f"{x:.3f}" for x in q)
        line = f"  - {{name: {name}, q: [{vals}]}}"
        print(line)
        with open(TAUGHT, "a", encoding="utf-8") as f:
            f.write(line + "\n")

    def mode(self, m):
        self.mode_pub.publish(String(data=m))
        self._on_mode(String(data=m))  # 같은 프로세스라 바로 반영
        print(f"[r3] /arm_mode = {m}")

    def start(self):
        if self.plan is not None:
            print("[r3] ignored start: already running")
            return
        if self.q_meas is None:
            print("[r3] no /joint_states yet. Is it Playing?")
            return
        self.mode_pub.publish(String(data="waypoint"))
        self._begin(wp.build_plan(self.q_meas, self.cfg), quiet=False)
        total = sum(T + h for _, _, _, T, h in self.plan)
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR, time.strftime("run_%Y%m%d_%H%M%S.csv"))
        self.log_file = open(path, "w", newline="", encoding="utf-8")
        self.log = csv.writer(self.log_file)
        self.log.writerow(["t", "waypoint"] + [f"cmd_{j}" for j in JOINTS] + [f"meas_{j}" for j in JOINTS])
        clock = "sim time" if self.use_sim else "WALL CLOCK (no sim stamp!)"
        print(f"[r3] start: {' -> '.join(n for n, *_ in self.plan)} (~{total:.1f} s, {clock}), log {path}")

    # ---- 궤적 시계 ----
    def _now(self):
        return self.t_sim if self.use_sim else time.monotonic()

    def _begin(self, plan, quiet):
        """궤적 시작. 시계는 sim time (시뮬이 느려져도 명령이 앞서 나가지 않음)"""
        self.use_sim = self.t_sim is not None
        if not self.use_sim:
            print("[r3] WARNING: /joint_states stamp is 0 -> using wall clock. "
                  "Connect Isaac Read Simulation Time to PublisherJointState timeStamp")
        self._quiet = quiet
        self.settle = None
        self.t0 = self._now()
        self.plan = plan

    def _tick(self):
        if self.plan is None:
            return
        t = self._now() - self.t0
        if t < -1e-6:  # Stop -> Play 로 sim time 이 0 으로 돌아감
            self._finish(aborted=True, why="sim time went backwards (Stop/Play?)")
            return
        s = wp.sample_plan(self.plan, t)
        if s is None:
            # 계획은 끝남 -> 마지막 자세를 계속 명령하며 팔이 실제로 멈출 때까지 대기
            q = self.plan[-1][2]
            self.pub.publish(JointState(name=JOINTS, position=q))
            if self.q_meas is None:
                return
            if self.settle is None:
                self.settle = wp.Settle()
            if self.log is not None:
                self.log.writerow([f"{t:.3f}", "settle"] + [f"{x:.4f}" for x in q]
                                  + [f"{x:.4f}" for x in self.q_meas])
            st = self.settle.update(t, self.q_meas)
            if st == "wait":
                return
            err = ", ".join(f"{j}={m - c:+.3f}" for j, m, c in zip(JOINTS, self.q_meas, q))
            if st == "ok":
                print(f"[r3] settled after {t - self.settle.t_start:.2f} s (meas-cmd: {err})")
                self._finish(aborted=False)
            else:
                self._finish(aborted=True, why=f"arm did not stop within {self.settle.timeout} s (meas-cmd: {err})")
            return
        _i, name, q = s
        self.q_cmd = list(q)
        msg = JointState(name=JOINTS, position=q)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)
        meas = self.q_meas or [math.nan] * len(JOINTS)
        if self.log is not None:
            self.log.writerow([f"{t:.3f}", name] + [f"{x:.4f}" for x in q] + [f"{x:.4f}" for x in meas])

    def _finish(self, aborted, why=""):
        self.plan = None
        self.settle = None
        if self._quiet:
            self._quiet = False
            if aborted:
                print(f"[r3] move aborted: {why}")
            else:
                print("[r3] move done")
                self._tip_due = time.monotonic() + 0.5
            return
        if self.log_file is not None:
            self.log_file.close()
            self.log_file = None
            self.log = None
        if aborted:
            print(f"[r3] aborted: {why}. /mission/loaded NOT sent")
        else:
            self.done_pub.publish(Empty())
            print("[r3] done: /mission/loaded sent")

    def shutdown(self):
        if self.plan is not None:
            self._finish(aborted=True, why="shutdown")
        self._sub = None  # 구독 해제
        self.destroy_node()
        print("[r3] node shut down")


builtins.r3 = R3InApp()
r3 = builtins.r3
