# R3: SO-101 경로점 Pick-and-Place (Isaac Sim 6.0 단독 시험)

Part B-1 R3를 혼자 시험한 장면과 노드입니다. 고정 위치에 있는 2.5 cm 큐브를 경로점 10개로 집어 들고, `shoulder_pan`을 1.0 rad 돌린 자리에 내려놓습니다. 큐브를 순간이동시키지 않고 관절 명령으로만 옮깁니다.

이 폴더는 레포 최상위의 통합 장면(`Duckiebot_SO101.usd`, Isaac Sim 5.1)과 별개입니다. Isaac Sim 버전, 장면 배치, 토픽 이름이 다릅니다(아래 3절).

## 1. 실행 환경

| 항목 | 값 |
|---|---|
| Isaac Sim | 6.0.0-rc.59 (Kit SDK 110.1.1) |
| ROS 2 | Jazzy, Isaac Sim 내장 라이브러리 (별도 ROS 설치 없음), `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0` |
| PC | Windows, NVIDIA GeForce RTX 3060 12 GB |
| 실행 속도 | 이 PC에서 시뮬레이션이 실시간의 약 0.4배로 돎 (sim 28 s = 실제 약 70 s) |

## 2. 파일

```
r3_so101_sim/
  so101_r3.usd            작업 장면 (Ground Plane, 큐브, SO-101 참조, Action Graph)
  SO-ARM100-main/         SO-101 로봇 USD (장면이 상대 경로로 참조, 위치 바꾸지 말 것)
    Simulation/SO101/so101_new_calib.urdf        원본 URDF
    Simulation/SO101/so101_new_calib/            URDF Importer 결과 USD
  r3_inapp.py             실제로 쓴 경로점 노드 (Isaac Sim Script Editor 안에서 실행)
  r3_waypoint_node.py     궤적 함수(build_plan, sample_plan, Settle) + 일반 ROS 2 노드 버전
  r3_waypoints.yaml       최종 경로점 (rad)
  taught_waypoints.yaml   경로점을 찾을 때 r3.teach 로 저장한 자세
  r3_tools.py             ros2 CLI 대신 쓰는 토픽 확인·발행 도구
  r3_teach.py             현재 자세를 YAML 한 줄로 출력
  r3_plot.py              실행 로그 CSV → 명령값/측정값 그래프
  isaac_ros_env.py        python.bat 에서 Isaac Sim 내장 rclpy 경로 설정
  launch/                 run_isaac_ros.bat (Isaac Sim + ROS 2 실행), ros_cmd.bat (ROS 2 설정된 cmd 창)
  r3_logs/                실행 로그 20개 (파일 이름 = 실행 시작 시각)
  images/                 보고서 캡처 (장면, Action Graph, 그래프)
```

SO-101 모델은 [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100)의 `Simulation/SO101/so101_new_calib.urdf`이고, 라이선스는 `SO-ARM100-main/LICENSE`에 있습니다. 각 관절의 0점이 가동 범위 가운데라서 LeRobot의 캘리브레이션 방식과 같습니다.

## 3. ROS 2 인터페이스

| 토픽 | 타입 | 발행 | 구독 | 단위·의미 |
|---|---|---|---|---|
| `/joint_command` | `sensor_msgs/JointState` | `r3_inapp.py` | Action Graph SubscriberJointState → ArticulationController | 관절 6개 목표각, rad |
| `/joint_states` | `sensor_msgs/JointState` | Action Graph PublisherJointState | `r3_inapp.py` | 관절각 rad, 헤더 시간 = sim time |
| `/arm_mode` | `std_msgs/String` | `r3_inapp.py`, `r3_tools.py` | `r3_inapp.py` | `waypoint` / `teleop` |
| `/mission/load_start` | `std_msgs/Empty` | `r3_tools.py` | `r3_inapp.py` | 경로점 실행 시작 |
| `/mission/loaded` | `std_msgs/Empty` | `r3_inapp.py` | 미션 쪽 | 경로점 실행 완료 (팔이 멈춘 뒤 1회) |

- Action Graph: `Tools > Robotics > ROS 2 OmniGraphs > Joint States`로 만든 `/Graph/ROS_JointStates`
- 두 노드의 targetPrim은 `/World/so101_new_calib/Geometry`입니다. Isaac Sim 6.0 임포터가 Articulation Root를 로봇 최상위가 아니라 `Geometry`에 붙이기 때문입니다.
- 실행 중 다시 들어온 시작 신호는 무시합니다. `/arm_mode`가 `teleop`가 되면 실행을 바로 멈춥니다.
- 통합 장면(레포 최상위)은 `/so101/joint_command`, `/so101/joint_states`, `/mission/start_loading`(String)을 씁니다. 이 폴더의 토픽과 다릅니다.

## 4. 관절 표

USD는 관절 제한을 deg로 저장하고, ROS 토픽은 rad를 씁니다. 메시지 안의 관절 순서는 아래 순서와 같고, 실물 LeRobot 관절 이름과도 같습니다.

| 순서 | 관절 | 하한 (rad) | 상한 (rad) | + 방향 |
|---|---|---|---|---|
| 1 | shoulder_pan | -1.920 | 1.920 | 위에서 볼 때 시계 방향 (−Y 쪽) |
| 2 | shoulder_lift | -1.745 | 1.745 | 팔이 앞으로 숙여짐 |
| 3 | elbow_flex | -1.690 | 1.690 | 팔꿈치가 접힘 |
| 4 | wrist_flex | -1.658 | 1.658 | 그리퍼가 아래로 꺾임 |
| 5 | wrist_roll | -2.744 | 2.841 | 경로점에서 0으로 고정 |
| 6 | gripper | -0.175 | 1.745 | 열림 (−0.175 닫힘 ~ 1.745 활짝 열림) |

관절 drive와 물리 설정은 다음과 같습니다.
- 6개 관절 모두 Stiffness 5.0, Damping 0.5 (Property 창 deg 단위), Max Force 10.0. gripper만 Max Force 2.0 N·m
- 물리 120 Hz, solver 반복 횟수: 큐브 16, articulation 32
- 손가락과 큐브에 마찰 1.0 재질 적용

## 5. 실행 방법

1. `launch/run_isaac_ros.bat`을 Isaac Sim 설치 폴더에 복사해서 실행합니다. bat 파일이 놓인 폴더를 Isaac Sim 폴더로 쓰므로, 외장 하드가 `D:`로 잡히든 `E:`로 잡히든 그대로 동작합니다. ROS 2 Jazzy 환경 변수를 설정한 뒤 ROS 2 Bridge를 켠 상태로 Isaac Sim을 엽니다.
2. `so101_r3.usd`를 엽니다. 이때 `SO-ARM100-main` 폴더가 장면 파일 옆에 있어야 합니다. 경로에 한글이 있으면 Isaac Sim 파일 창에서 깨지므로, 이 폴더를 `D:\so101`처럼 영문 경로에 둡니다.
3. Play를 누릅니다.
4. `Window > Script Editor`에서 `r3_inapp.py`를 열고 Run(Ctrl+Enter)합니다.
   - 스크립트 폴더는 기본으로 `D:\so101`(없으면 `E:\so101`)입니다. 다른 곳에 두었다면 Isaac Sim을 실행하기 전에 환경 변수 `R3_DIR`에 그 폴더를 지정합니다.
   - Windows에서는 Isaac Sim 내장 rclpy를 외부 python에서 import할 수 없습니다. 그래서 노드를 Isaac Sim 프로세스 안에서 돌립니다.
5. Script Editor 새 탭에서 다음을 실행합니다.

```python
r3.echo()                      # /joint_states 수신 확인
r3.joint("shoulder_pan", 0.5)  # /joint_command 로 관절 하나 움직이기
r3.start()                     # r3_waypoints.yaml 경로점 실행 → 끝나면 /mission/loaded
r3.mode("teleop")              # 실행 중단
```

실행이 끝나면 `r3_logs/run_<시각>.csv`에 명령값과 측정값이 저장됩니다. 그래프는 `python r3_plot.py r3_logs/run_20261212_183516.csv out.png`로 그립니다.

## 6. 경로점과 보간

| # | 이름 | pan | lift | elbow | wrist_flex | roll | gripper |
|---|---|---|---|---|---|---|---|
| 1 | home | 0.00 | -0.300 | 0.300 | 1.200 | 0 | 1.400 |
| 2 | pre_grasp | 0.00 | -0.300 | 0.420 | 1.410 | 0 | 1.400 |
| 3 | grasp | 0.00 | -0.025 | 0.505 | 1.200 | 0 | 1.400 |
| 4 | close | 0.00 | -0.025 | 0.505 | 1.200 | 0 | -0.175 |
| 5 | lift | 0.00 | -0.300 | 0.420 | 1.410 | 0 | -0.175 |
| 6 | pre_place | 1.00 | -0.300 | 0.420 | 1.410 | 0 | -0.175 |
| 7 | place | 1.00 | -0.025 | 0.505 | 1.200 | 0 | -0.175 |
| 8 | release | 1.00 | -0.025 | 0.505 | 1.200 | 0 | 1.400 |
| 9 | retreat | 1.00 | -0.300 | 0.420 | 1.410 | 0 | 1.400 |
| 10 | home_end | 0.00 | -0.300 | 0.300 | 1.200 | 0 | 1.400 |

- 큐브: `/World/Cube`, 2.5 cm, 0.03 kg, 시작 위치 (0.22, 0.0, 0.0125) m
- 보간: 3차 다항식으로 시작·끝 속도가 0입니다. q(t) = q0 + (q1−q0)(3s² − 2s³), s = t/T
- 이동 시간: T = max(지정 최소시간, 1.5·max|Δq| / 0.8 rad/s)
- 궤적 시계: `/joint_states` 헤더의 sim time을 씁니다. 그래서 시뮬레이션이 느려지거나 멈추면 궤적도 같이 느려지거나 멈춥니다.
- 완료 판정: 마지막 자세를 계속 명령하면서, 0.3 s 동안 모든 관절 움직임이 0.005 rad 미만이 되면 `/mission/loaded`를 한 번 보냅니다. 5 s 안에 멈추지 않으면 실패로 보고 보내지 않습니다.

## 7. 시험 방법과 결과

모든 시험은 Stop → Play로 초기화한 뒤, 큐브를 (0.22, 0, 0.0125)에 두고 같은 초기 자세에서 시작했습니다. 기대 동작은 경로점으로 큐브를 집어 pan 1.0 rad 위치에 놓고, 그리퍼를 연 뒤 큐브가 정지하는 것입니다.

| 시험 ID | 코드 | 큐브 최종 위치 (m) | 결과 | 로그 |
|---|---|---|---|---|
| B-01 | 실제 시계 기준 궤적 | (0.1500, -0.1685, 0.0125) | 성공 | run_20261212_174208.csv |
| B-02 | 〃 | (0.1499, -0.1685, 0.0125) | 성공 | run_20261212_174255.csv |
| B-03 | 〃 | (0.1495, -0.1684, 0.0125) | 성공 | run_20261212_174338.csv |
| B-04 | sim time 궤적 + 정지 확인 | (0.1463, -0.1621, 0.0125) | 성공 | run_20261212_183338.csv |
| B-05 | 〃 | (0.1480, -0.1629, 0.0125) | 성공 | run_20261212_183516.csv |
| B-06 | 〃 | (0.1460, -0.1622, 0.0125) | 성공 | run_20261212_183743.csv |

- 명령 → 측정 지연(sim time 기준): 수정 전 0.46 s → 수정 후 0.14 s. 수정 후에는 끝난 뒤 관절 오차가 0.005 rad 이내입니다 (`images/R3_07`, `images/R3_08`).
- 낙하 조치 전(60 Hz, gripper 1 N·m, pan 회전 2.0 s)에는 3번 중 1번만 성공했습니다. 조치 후에는 3/3 성공했습니다.
- 한계:
  - 큐브를 쥐고 있을 때 wrist_flex가 중력으로 약 0.32 rad 처집니다. 경로점을 처진 자세 그대로 땄기 때문에 결과는 재현됩니다.
  - 회전 중 손가락이 큐브에 살짝 파고들어 보입니다(PhysX 접촉 허용 침투).
