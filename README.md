# Duckiebot과 SO-101의 자동 적재 시뮬레이션

Isaac Sim에서 Duckiebot이 전방 카메라 영상으로 검은 라인을 따라 빨간 정지선에 멈추면, Mission manager가 LED를 초록색으로 켜고 SO-101 적재를 시작합니다. 적재가 끝나면 파란색, 실패하면 빨간색으로 바뀝니다. 실물 SO-101은 ACT 모방학습으로 큐브를 상자에 옮깁니다.

**시연 영상 (1분):** https://drive.google.com/file/d/1nclOdmq8drQUWlHTq85VTK9WRXXiXcAu/view?usp=sharing

### 보고서와 문서

| 찾는 자료 | 문서 |
|---|---|
| 기말 프로젝트 보고서 | 별도 제출 문서 `Robotics_Evaluation/REPORT.md` |
| ACT 데이터 준비·학습 | [ACT 학습 가이드](docs/act/ACT_TRAINING.md) |
| Isaac Sim에서 ACT 모델 사용 | [ACT 모델 실행 가이드](docs/act/ACT_MODELS.md) |
| 시뮬레이터 초기 검증 | [로컬 구성과 주행 결과](docs/experiments/RESULTS.md) |
| ACT 주행·도킹·적재 및 제어 비교 | [통합 시험](docs/experiments/ACT_INTEGRATED_TRIALS.md) · [제어 간격 비교](docs/experiments/ACT_CONTROL_TRIALS.md) |

## 1. 시스템 구성

| 구분 | 내용 |
|---|---|
| 시뮬레이터 | Isaac Sim 5.1.0 (Windows, 기본 경로 `C:\isaacsim`), R3 단독 시험은 Isaac Sim 6.0 |
| ROS 2 | Isaac Sim 내장 ROS 2 Humble, Fast DDS, 기본 `ROS_DOMAIN_ID` 31 (시연 명령은 61) |
| 실행 PC | 【CPU / GPU / RAM】 |
| 실물 팔 | SO-101 leader(`leader_g8`) · follower(`follower_g8`) |
| 실물 실행 장치 | Jetson 【모델명】 |
| 손목 카메라 | 그리퍼 근처 장착, RGB 640×480, 25 Hz (추가 카메라 없음) |

## 2. 인터페이스 표

| 이름 | 타입 | 발행·요청 | 구독·처리 |
|---|---|---|---|
| `/duckie/camera/image_raw` | `sensor_msgs/msg/Image` | Isaac Sim Duckiebot 노드 | 영상 제어 노드, 320×180 RGB8 |
| `/duckie/cmd_vel` | `geometry_msgs/msg/Twist` | 영상 제어 노드 또는 수동 도구 | Duckiebot 노드, m/s·rad/s |
| `/duckie/wheel_left_cmd`, `/duckie/wheel_right_cmd` | `std_msgs/msg/Float32` | 수동 도구 | Duckiebot 노드, 각각 rad/s |
| `/duckie_led_control` | `rcl_interfaces/srv/SetParameters` | Mission manager, 수동 도구 | Duckiebot 노드, 문자열 `color` |
| `/mission/arrived` | `std_msgs/msg/String` | 영상 제어 노드 | Mission manager, 실행 ID |
| `/mission/start_loading` | `std_msgs/msg/String` | Mission manager | 경로점 노드, 실행 ID |
| `/so101/joint_command` | `sensor_msgs/msg/JointState` | 경로점 노드 | SO-101 노드, 관절명과 각도 rad |
| `/so101/joint_states` | `sensor_msgs/msg/JointState` | SO-101 노드 | 관측 도구, 각도 rad 및 속도 rad/s |
| `/mission/loaded`, `/mission/failed` | `std_msgs/msg/String` | 경로점 노드 | Mission manager, 실행 ID |
| `/leader/joint_states` | `sensor_msgs/msg/JointState` | 리더 암 노드(USB 연결 시 `leader_bridge.py --port`가 직접 읽음) | `leader_bridge.py`, 원시 값 0~4095 |
| `/evaluation/so101/leader_command` | `sensor_msgs/msg/JointState` | `leader_bridge.py` | SO-101 노드(`teleop` 모드에서만 구독), 보정식으로 바꾼 rad |

### 미션 신호 중복 수신·재실행 방지

Isaac Sim의 물리 및 렌더링 출력은 내장 ROS 2 Bridge를 로드한 프로세스에서 `rclpy`로 DDS에 연결합니다. 각 역할은 별도 ROS 2 노드입니다. Mission manager는 도착 ID를 한 번 저장한 뒤 일치하는 완료 신호만 처리합니다. 실패 시 빨간 LED로 돌아가며, 다음 실행에서 장면과 제어 상태를 새로 초기화합니다. 같은 실행 ID의 신호를 다시 받거나, 현재 상태(대기·적재 중·완료·실패)와 맞지 않는 신호는 무시합니다.

## 3. 디렉터리 구조

```
robot_duckie_and_moving_arm/
├─ sim/                    # 시연·평가에 쓰는 실행 폴더 (run.cmd, 장면, 노드)
│  ├─ run.cmd, prepare-scenes.ps1
│  ├─ scene.py, simulate.py, ros_nodes.py, controller.py, track_camera.py
│  ├─ arm_scene.py, plan_arm.py, grasp_probe.py, waypoints*.json
│  ├─ leader_serial.py, leader_bridge.py, check_leader.py, leader-calibration.template.json
│  ├─ act_client.py, act_worker.py
│  └─ so101/               # SO-101 URDF·메시
├─ r3_so101_sim/           # R3 단독 시험 (Isaac Sim 6.0) 장면·노드·기록
├─ act_train/              # ACT 학습 스크립트, 결과(runs/)
├─ docs/act/, docs/experiments/   # ACT 가이드, 실험 기록·증거
├─ train-act.cmd, training.yaml, act-hub.yaml
└─ README.md
```

### 주요 파일 (루트)

| 위치 | 내용 |
|---|---|
| `run.cmd` | Isaac Sim 실행 |
| `train-act.cmd`, `training.yaml` | ACT 실행 명령과 데이터셋·초기 모델 선택 |
| `act_train/` | 학습 스크립트와 새 학습 결과(`runs/`) |
| `datasets/`, `models/act/` | 시연 데이터와 시뮬레이터에서 선택할 ACT 체크포인트 |
| `results/` | 실행별 결과 요약, 로그, 카메라 영상 |
| `so101/` | SO-101 URDF 및 메시 |

## 4. Isaac Sim 장면 준비

Windows에서 Isaac Sim 5.1.0을 준비합니다. 기본 설치 경로는 C:\isaacsim입니다. 먼저 PowerShell에서 README가 있는 저장소 루트로 이동한 뒤 다음을 실행합니다.

```powershell
Set-Location .\sim
powershell -NoProfile -ExecutionPolicy Bypass -File .\prepare-scenes.ps1
$env:ROS_DOMAIN_ID = '61'
```

각 GUI 명령으로 창을 열고 화면 녹화를 시작한 뒤 **▶ Play**를 누릅니다. 다음 시험 전에 이전 Isaac Sim 창을 닫습니다.

SO-101 경로점 Pick-and-Place를 따로 시험한 장면, 노드, 시험 기록(B-01~06)은 [`r3_so101_sim/`](r3_so101_sim/README.md)에 있습니다. 이 장면은 통합 장면과 Isaac Sim 버전, 배치, 토픽 이름이 다릅니다.

### 모델과 제어

- Duckiebot은 USD 기본 도형으로 만든 자체 모델입니다. 반경 0.034 m, 윤거 0.134 m이고, 좌우 바퀴 목표 속도는 `(v ∓ Lω/2) / r`입니다. 최대 각속도는 12 rad/s입니다. 0.25초 동안 명령이 없으면 목표 속도를 0으로 내립니다. 0.49 kg 차체와 각 0.052 kg 바퀴에 마찰과 회전 구동 설정을 적용했습니다. 앞쪽에는 마찰을 낮춘 구형 받침을 뒀습니다.
- 전방 카메라를 아래로 38° 기울였습니다. 검은 라인은 폭 3.8 cm, 중심선을 따라 약 2.25 m입니다. 왼쪽 아래 출발점에서 빨간 정지선까지는 약 2.06 m입니다. 곡선은 도킹 구역 직전에 수평으로 이어집니다. `controller.py`는 아래쪽 관심영역에서 어두운 픽셀의 중앙값으로 조향합니다. 좌회전은 양수 각속도, 우회전은 음수 각속도입니다. 빨간 띠가 75행에 닿으면 감속하고 148행부터 정지합니다. 라인을 놓치면 전진 속도를 0으로 내립니다. Ground truth는 CSV와 도킹 오차 판정에 사용합니다.
- SO-101은 TheRobotStudio의 `so101_new_calib.urdf`와 공식 메시를 가져왔습니다. `waypoints.json`에 관절 순서와 제한, 시작·접근·파지·상승·이송·하강·해제·후퇴의 고정 경로점이 있습니다. 각 구간을 3차 보간합니다. 큐브는 동적 강체이며, 두 손가락의 접촉 패드와 마찰력으로 잡는 구성입니다.
- 평가 장면(`sim/scene.py`)의 도킹 목표는 월드 좌표 `(2.98, 0) m`, yaw 0°입니다. 빨간 정지선은 `x=3.21 m`, 큐브 받침대는 그 오른쪽, SO-101은 도킹 구역 아래쪽에 배치했습니다. 독립 시험 범위는 종방향 ±45 mm, 횡방향 ±35 mm, yaw ±6°입니다. 통합 시험은 여기에 큐브가 적재함 안에서 정지했는지도 판정합니다. 적재함 중심은 차축 뒤 40 mm입니다.

## 5. Part A: Duckiebot 실행

프로젝트 폴더를 PowerShell에서 열고 실행합니다. 기본 설치 경로는 `C:\isaacsim`입니다. Isaac Sim 5.1.0의 내장 ROS 2 Humble과 Fast DDS를 사용하며 기본 도메인은 31입니다. 실행기는 이 프로세스에 D3D12와 로컬 UDP를 설정하고 런타임 캐시를 `%TEMP%\Duckiebot-IsaacSim-510`에 저장합니다.

```powershell
.\run.cmd view
.\run.cmd view --wrist-view
.\run.cmd mission --gui
.\run.cmd drive --gui --wait-for-play
.\run.cmd mission --start A-02
.\run.cmd drive --start A-04 --seconds 5
.\run.cmd arm --seconds 16
```

`view`는 두 로봇을 위에서 내려다보는 창을 열고 ▶를 기다립니다. ▶를 누르면 Duckiebot이 주행하고, 도킹 후에도 창에서 장면을 볼 수 있습니다. 새 주행을 시작하려면 `view`를 다시 실행합니다. `mission`은 통합 실행, `drive`는 주행·도킹 단독, `arm`은 Duckiebot을 도킹 기준 위치에 둔 팔 단독 실행입니다. `manual`은 영상 제어기와 자동 적재를 끄고 ROS 2 수동 명령을 받습니다. USD를 직접 열어 둘러볼 수도 있습니다. 자동 제어는 `run.cmd`에서 시작합니다. `run.cmd build`는 프로젝트의 USD를 다시 생성합니다.

`--wrist-view`는 SO-101의 `WristCamera` 시점을 선택합니다. 움직이는 동안 보려면 `run.cmd arm --gui --wrist-view`를 사용합니다. 손목 카메라는 고정 그리퍼의 보라색 브래킷에 달려 집게 끝 앞의 작업 공간을 향합니다. 적재 제어는 기존 경로점을 사용합니다.

`--wait-for-play`는 `drive --gui` 등 실행 모드에서도 ▶를 기다리게 합니다. 자동 카메라 모드는 우선 Isaac Sim 카메라 RGB를 기다립니다. 1초의 시뮬레이션 시간이 지나도 프레임이 없으면 같은 전방 카메라 위치와 렌즈로 USD 바닥·주행선·정지선을 렌더링한 보조 RGB 영상을 사용합니다. 주행 노드는 두 소스 모두 같은 `/duckie/camera/image_raw` 토픽으로 받습니다. `--camera-source isaac`은 기본 카메라만, `--camera-source software`는 보조 렌더링만 사용합니다. 보조 영상은 바닥 표식 검사에 필요한 면을 렌더링합니다.

```powershell
# 첫 번째 PowerShell
.\run.cmd manual --gui --seconds 90

# 같은 폴더의 두 번째 PowerShell
.\run.cmd client topics
.\run.cmd client camera
.\run.cmd client joints
.\run.cmd client led red
.\run.cmd client led green
.\run.cmd client led blue
.\run.cmd client wheel left 3 1
.\run.cmd client wheel right 3 1
.\run.cmd client speed 0.15 0 1
.\run.cmd client speed 0 0.7 1
.\run.cmd client speed 0 0 1
```

### R1 · Duckiebot 모델과 ROS 2 인터페이스

```powershell
.\run.cmd r1 --gui --wait-for-play --camera-source software --seconds 8
```

LED 서비스의 빨강·초록·파랑 응답, 좌우 바퀴 독립 제어, 전진·회전·정지, RGB 카메라 토픽 수신을 보여줍니다.

### R2 · 라인 추종과 도킹

```powershell
.\run.cmd drive --gui --wait-for-play --start A-01 --camera-source software --seconds 20
```

R1과 R2를 같은 창에서 이어 찍으려면 아래 명령을 사용합니다. 첫 8초에 R1을 수행하고 기준 출발 자세로 복귀한 뒤 R2를 시작합니다.

```powershell
.\run.cmd drive --gui --wait-for-play --r1-first --start A-01 --camera-source software --seconds 30
```

## 6. Part B-1: SO-101 시뮬레이션 실행

### R3 · SO-101 경로점 Pick-and-Place

```powershell
$env:PYTHONIOENCODING = 'utf-8'
.\run.cmd arm --gui --wait-for-play --scene .\Duckiebot_SO101_GraspGrip.usd --plan .\waypoints-arm-success.json --cube-yaw 45 --grip-drive firm --camera-source software --seconds 18 --grasp-probe
```

터미널의 준비·접근·파지·들어올리기·이동·놓기, 3차 보간 로그와 ROS 2 명령·실측 상태 메시지를 화면과 함께 촬영합니다. 큐브가 안착하면 R3_RESULT LOADED가 출력됩니다.

### R4 · 실물 리더 암 원격조작

첫 PowerShell에서 다음을 실행합니다.

```powershell
.\run.cmd teleop --gui --wait-for-play --wait-for-leader 45 --camera-source software --seconds 60
```

두 번째 PowerShell에서도 sim 폴더로 이동하고 같은 ROS_DOMAIN_ID를 지정합니다. 실측 보정값을 넣은 leader-calibration.json과 실제 USB 리더 포트를 사용합니다. COM3은 예시입니다.

```powershell
$env:ROS_DOMAIN_ID = '61'
[System.IO.Ports.SerialPort]::GetPortNames()
.\run.cmd leader .\leader-calibration.json --port COM3
```

USB 연결에는 pyserial과 리더 버스 드라이버가 설치된 LeRobot Python이 필요합니다. 필요하면 LEROBOT_PYTHON에 실행 파일을 지정합니다. /leader/joint_states를 발행하는 별도 ROS 2 노드가 있다면 --port COM3을 생략합니다. 보정값의 파일 구조는 sim/leader-calibration.template.json을 참고합니다.

장비 없이 화면과 로그를 리허설하려면 아래 명령을 사용합니다. SYNTHETIC 표시가 있는 실행은 장비 연결 검증과 구분합니다.

```powershell
.\run.cmd teleop --gui --wait-for-play --wait-for-leader 10 --r4-rehearsal --camera-source software --seconds 20
```

### 모드 전환

`run.cmd arm`(경로점)과 `run.cmd teleop`(리더 암)은 실행 모드로 나뉩니다. SO-101 노드는 경로점 모드에서는 `/so101/joint_command`만, teleop 모드에서는 `/evaluation/so101/leader_command`만 구독하므로(`ros_nodes.py`) 두 명령이 동시에 팔을 움직이지 않습니다. 모드를 바꿀 때는 이전 Isaac Sim 창을 닫고 새 모드로 다시 실행합니다.

## 7. Part B-2: 실물 SO-101 ACT

### 보정·녹화 (Jetson, LeRobot)

【실제 사용한 명령으로 확인 필요 — 포트와 옵션은 예시】

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=【포트】 --robot.id=follower_g8
lerobot-calibrate --teleop.type=so101_leader --teleop.port=【포트】 --teleop.id=leader_g8
lerobot-record --robot.type=so101_follower --robot.port=【포트】 --robot.id=follower_g8 \
  --teleop.type=so101_leader --teleop.port=【포트】 --teleop.id=leader_g8 \
  --dataset.repo_id=【이름】 --dataset.num_episodes=【수】 --dataset.single_task="빨간 큐브를 상자에 넣기"
```

### 데이터셋

| 데이터 | 에피소드 | 프레임 | 시연 특성 |
|---|---:|---:|---|
| data1 | 20 | 7,325 | 일반적인 접근·파지·적재 |
| data2 | 10 | 3,508 | 위에서 접근해 파지 |
| data3 | 10 | 4,078 | 여러 각도에서 접근해 파지 |

큐브 위치별 에피소드 수: 【기록이 있으면 기입】

### 학습

data1으로 새 ACT를 50,000 스텝 학습한 뒤 data2(20,000 스텝), data3(20,000 스텝) 순서로 미세조정했습니다. 배치 16, 학습률 3×10⁻⁵, 시드 1000, `chunk_size`·`n_action_steps` 100. 학습 장치: 【GPU / Colab】. 자세한 명령은 [ACT 학습 가이드](docs/act/ACT_TRAINING.md)에 있습니다.

### 실물 실행

```bash
lerobot-record --robot.type=so101_follower --robot.port=【포트】 --robot.id=follower_g8 \
  --policy.path=【data3_10_act_ft_data2_10_act_ft_data1_10_act/020000/pretrained_model 경로】 \
  --dataset.repo_id=【eval 이름】 --dataset.num_episodes=1 --dataset.episode_time_s=【제한 시간】
```

### 데이터셋·모델 다운로드 (시뮬레이션에서 재현)

[실물 시연 데이터셋](https://huggingface.co/datasets/kiliky/so101-demo-data)과 [최종 ACT 체크포인트](https://huggingface.co/kiliky/so101-act-final)는 공개되어 있습니다. `uv`를 설치한 뒤 이 프로젝트 폴더에서 PowerShell을 열고 실행합니다. Hugging Face 로그인 없이 다운로드할 수 있습니다.

```powershell
uv run --no-project --python 3.13 --with "huggingface_hub==2.7.0" python .\act_train\fetch_hub.py
.\train-act.cmd --config .\act-hub.yaml --prepare-only
.\run.cmd view --act-model data3_10_act_ft_data2_10_act_ft_data1_10_act-020000
```

다운로드 스크립트는 업로드 당시 커밋을 기준으로 세 압축본을 `datasets/`에, 체크포인트 전체를 `models/act/`에 저장합니다. 동일한 로컬 파일은 재사용하며, 내용이 다른 파일이 있으면 중단합니다. `--prepare-only`는 필요한 압축을 풀고 데이터 형식을 검증한 뒤 `datasets/hub_demo_all`에 40개 기록 에피소드(14,911프레임)를 병합합니다. Isaac Sim 창에서 **Play**를 누르면 다운로드한 모델로 실행합니다.

병합 데이터로 최종 모델을 **추가 학습**하려면 아래 명령을 사용합니다. 새 학습 결과는 별도 실행 폴더에 저장됩니다.

```powershell
.\train-act.cmd --config .\act-hub.yaml --steps 20000 --model-name so101-act-hub-finetune
```

## 8. 통합 미션 실행

실행 순서: Isaac Sim 장면 실행 → (같은 프로세스에서) Duckiebot·SO-101·영상 제어·경로점·Mission manager 노드 시작 → ▶ Play → 주행·도킹 → 초록 LED → 적재 → 파란 LED(실패 시 빨강).

### R6 · 주행과 경로점 적재 통합 미션

```powershell
.\run.cmd view --scene .\Duckiebot_SO101_GraspGrip.usd --plan .\waypoints-level-transfer.json --cube-yaw 45 --grip-drive firm --dock-visual-check --camera-source software --seconds 38 --grasp-probe
```

Play 한 번으로 출발, 라인 추종과 도킹, 초록 LED와 도착 신호, 경로점 적재, 완료 신호와 파란 LED까지 진행합니다.

## 9. 시험 방법

시험 ID는 최종 보고서 시험 기록표와 같습니다.

| 시험 ID | 초기 조건 | 기대 동작 |
|---|---|---|
| A-01 | 기준 출발 (1.20, −0.46) m, 37.5° | 곡선·직선 주행 후 정지선 도킹 |
| A-02 | 기준 대비 x +0.05 m, 횡 +0.018 m, −5° | 센터 복귀 후 도킹 |
| A-03 | 기준 대비 x +0.12 m, 횡 −0.019 m, +6° | 센터 복귀 후 도킹 |
| A-04 | 횡 +0.46 m (라인 밖) | 라인 미검출로 전진 없이 정지 |
| A-06 | R1 8 s 후 기준 자세로 초기화 | R1에 이어 도킹 |
| B-01~06 | R3 단독 장면, Stop→Play 초기화 | 큐브를 집어 적재 위치에 놓음 (`r3_so101_sim/`) |
| B-I01~I09 | 통합 장면, 팔 단독 (`run.cmd arm`) | 큐브를 적재함에 놓음 |
| I-01~I-09 | 통합 장면, A-01 출발 (`run.cmd view`) | 출발부터 파란 LED까지 자동 진행 |

도킹 허용 범위: 종방향 ±45 mm, 횡방향 ±35 mm, yaw ±6°. 실행별 `results` 하위 폴더에 상태 전이, 도킹 오차, 시간, 영상 수신 수, 바퀴·관절·큐브 위치를 저장합니다. `--output`으로 실행 결과의 새 폴더를 지정할 수 있습니다.

### ACT 평가 절차

- 큐브 학습 위치 6곳(①~⑥)과 새 위치 2곳(Ⓐ, Ⓑ)에서 총 10회, 상자는 고정 위치
- 매 시도 같은 시작 자세에서 시작, 정책 실행 중 사람이 손대면 실패
- 성공: 큐브가 상자 안에 놓이고 그리퍼가 큐브에서 떨어진 상태
- 제한 시간: 【 】 s

## 10. 팀원 및 역할

| 팀원 | 역할 | 기여도 |
|---|---|---:|
| 박동혁 | Part A 구현(scene.py, controller.py, ros_nodes.py 등), 데이터셋 설계·수집, ACT 학습, 실물 평가 | 34% |
| 김도헌 | Isaac Sim 통합 실험(R6 파지·이송 수정, 평가 장면), ACT 시뮬레이션 연동, Jetson 운영, 보고서 | 33% |
| 조윤주 | Part B-1(arm_scene.py, plan_arm.py, waypoints, SO-101 URDF), R3 단독 시험(`r3_so101_sim/`), R4 실험 구현, 발표 준비 | 33% |

## AI 도구 활용

**사용 모델** GPT-6.2 Sol Medium

- 코드 점검
- 데이터 평가
- 평가 데이터 분석 및 활용
- 일정 계획
- 문서 작성 보조

## 출처

- [TheRobotStudio 공식 SO-101 시뮬레이션 모델](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Simulation/SO101). `so101/`에 URDF, STL, 라이선스를 함께 저장했습니다.
- [Isaac Sim 5.1 Python 실행 환경](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/manual_standalone_python.html)
- [Isaac Sim 5.1 URDF importer](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/importer_exporter/import_urdf.html)
