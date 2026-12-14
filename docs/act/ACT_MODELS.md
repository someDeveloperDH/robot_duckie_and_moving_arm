# Isaac Sim에서 SO-101 ACT 모델 교체하기

## 학습과 체크포인트

프로젝트의 `train-act.cmd`에서 ACT를 학습하면 마지막 체크포인트가 `models\act`에 등록됩니다. 데이터 준비, 데이터셋 병합, 추가 학습 방법은 [ACT 학습 가이드](ACT_TRAINING.md)에 있습니다. 이전 학습의 마지막 체크포인트도 `models\act`에서 선택할 수 있습니다.

| 학습에 사용한 데이터 | `--act-model`에 전달할 이름 |
| --- | --- |
| `data1_10` | `data1_10_act-050000` |
| `data2_20` | `data2_20_act-030000` |
| `data3_10` | `data3_10_act-020000` |

다른 체크포인트를 직접 등록하려면 `pretrained_model` 폴더 전체를 `models\act` 아래에 원하는 이름으로 복사합니다. 시뮬레이터는 `config.json`, `model.safetensors`, 두 `policy_*processor.json`과 각 프로세서에 연결된 정규화 통계 파일을 사용합니다. 학습에 사용한 데이터셋은 `train_config.json`에서 확인할 수 있습니다.

## 실행

PowerShell에서 `Duckiebot_arm_IsaacSim` 폴더를 연 다음 실행합니다.

```powershell
# 연결 가능한 모델 이름 확인
.\run.cmd --list-act-models

# Duckiebot 주행 → 도착 → ACT 적재 시도. Isaac Sim 창에서 Play를 누릅니다.
.\run.cmd view --act-model data1_10_act-050000

# 같은 모델로 도킹 후 빨간 정지선이 손목 영상에 보이지 않는 조건을 비교합니다.
.\run.cmd view --act-model data1_10_act-050000 --hide-stop-line-after-dock

# 손목 카메라의 수평 화각을 약 119°로 넓혀 비교합니다.
.\run.cmd view --act-model pretrained_model --hide-stop-line-after-dock --act-wrist-focal-mm 7

# Duckiebot을 도킹 위치에 두고 다른 체크포인트로 팔만 실행합니다.
.\run.cmd arm --gui --wrist-view --act-model data2_20_act-030000

# 과제용 경로점 방식
.\run.cmd view
```

추론은 프로젝트의 `.venv\Scripts\python.exe`에서 실행됩니다. `train-act.cmd --prepare-only`가 이 환경을 준비합니다. 이미 LeRobot이 설치된 다른 환경을 쓰려면 `--act-python "C:\경로\Scripts\python.exe"`를 추가하세요. 기본 추론 장치는 CUDA이며 `--act-device cpu`로 바꿀 수 있습니다.

## 그리퍼 바로 아래에서 시작하는 ACT 통합 시연

```powershell
.\run-act-demo.cmd
```

먼저 [README의 재현 절차](../../README.md#act-재현용-데이터와-모델-받기)로 최종 모델을 다운로드합니다. Isaac Sim 창에서 **Play**를 누릅니다. 큐브는 기존 작업대에서 시작 자세의 그리퍼 끝 바로 아래에 놓입니다. 팔의 시작 자세와 ACT 제어 설정은 기본값을 사용합니다.

## 현재 기본 통합 실행

프로젝트 폴더에서 `.\run.cmd view --act-model pretrained_model`을 실행하고 Isaac Sim에서 Play를 누릅니다. 현재 `local/data2_20` 체크포인트를 이 이름으로 실행하면 기본 통합 설정을 사용합니다.

- 한 변 25 mm 큐브의 중심은 바닥에서 213 mm 높이에 둡니다. 팔과 적재함은 24번 시험의 배치로 실행 세션에서 정렬합니다.
- ACT는 25 Hz에서 겹치는 예측을 계수 0.01로 평균합니다. 팔 목표 변화 제한은 2°/틱이고 그리퍼 개방 제한은 0.35°/틱입니다. 손목 모듈의 장착 위치에서 큐브와 적재함이 보이도록 광학축을 맞춥니다.
- 마지막 하강만 위치를 보조합니다. 큐브 중심 높이와 수평 위치에 들어오면 팔을 잠시 멈추고 그리퍼를 닫습니다. 이 조합은 파지 위치까지 검증한 설정이며, 물리 적재 성공은 확인되지 않았습니다.
- 이전 장면에서 25 mm 큐브로 비교하려면 `--act-baseline`을 붙입니다. `--act-chunk-steps` 같은 실험 옵션을 직접 지정해도 기본 통합 설정 대신 지정한 조건이 적용됩니다. 적재 제한은 기본 20초입니다.

## 입력, 명령, 결과

ACT 실행은 기본값으로 `Duckiebot_SO101_ACT_Grasp.usd`를 엽니다. 평가에서 물리적 적재에 성공한 장면의 충돌 형상과 손가락 패드·받침대, 큐브 시작 각도 45°, 그리퍼 강성 55·감쇠 0.45·최대 구동력 1.5를 적용합니다. 이송 경로점은 ACT 명령에 적용하지 않습니다. 원래 장면과 구동 설정으로 비교하려면 `--act-legacy-grasp`를 추가합니다. 실행 요약에서 장면 이름과 실제 그리퍼 구동 설정을 확인할 수 있습니다.

- 위 세 체크포인트는 `observation.images.wrist` 640×480 RGB와 SO-101 관절값 6개를 받습니다. 시뮬레이션은 학습 데이터와 같은 25 Hz 간격으로 관측을 전달합니다. 모델에 저장된 전처리와 후처리 파일을 함께 불러옵니다. 일반 ACT 체크포인트는 기본적으로 최대 100개 명령(25 Hz에서 4초)을 적용한 뒤 최신 관측으로 다시 추론합니다. 이전 0.2초 설정과 비교하려면 `--act-chunk-steps 5`를 사용합니다. 관절 목표와 현재 측정값의 차이는 팔 관절 5°, 그리퍼 8° 이내로 제한합니다.
- `--act-camera auto`는 Isaac Sim 카메라 RGB를 먼저 읽고, 처음 0.5초 동안 RGB가 들어오지 않으면 같은 손목 자세에서 Warp로 USD 장면을 렌더링합니다. `--act-camera isaac` 또는 `--act-camera warp`로 경로를 지정할 수 있습니다. Warp 영상에는 USD 형상과 기본 재질 색이 반영됩니다. 학습에 사용한 실제 카메라의 색과 조명은 시뮬레이션과 다를 수 있습니다.
- 관절 순서는 `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`입니다. 기본 변환은 앞 5개 관절의 도 단위와 그리퍼의 0–100 개방값을 Isaac Sim의 라디안으로 맞춥니다. 실물 관절 영점이나 방향이 다르면 해당 모델의 `config.json` 옆에 `sim_act.json`을 넣고, 이 순서대로 `radians_per_model_unit`과 `zero_rad` 배열에 각각 6개 값으로 보정할 수 있습니다. 변환식은 `sim_rad = model_value * radians_per_model_unit + zero_rad`입니다. 기본 그리퍼 변환은 USD 관절 한계를 기준으로 합니다.
- `local/data2_20` 체크포인트는 학습 에피소드 3의 첫 관측 관절값으로 시작합니다. 이 자세는 기존 실물-시뮬레이터 관절 매핑으로 변환되며 관절 한계 안에 있습니다. 손목 카메라의 위치와 방향은 USD에 저장된 그리퍼 장착 자세를 사용합니다. 도킹 후 큐브와 적재함의 전체 경계가 이 카메라의 화면에 들어오면 추론을 시작합니다. 첫 입력 영상은 `camera-wrist-act-start.png`, 사용한 자세와 추론 시작 시각은 `summary.json`에 기록됩니다. 등록된 학습 시작 자세가 없는 모델은 기존 준비 자세를 사용합니다.
- 통합 실행은 Duckiebot 도킹 신호가 들어오면 시작합니다. 큐브가 적재함에서 안정적으로 멈추면 성공으로 기록됩니다. 도착 후 제한 시간은 기본 20초이며 `--act-timeout`으로 바꿀 수 있습니다. 전체 실행 제한 시간은 `--seconds`로 변경합니다.
- `--hide-stop-line-after-dock`은 정지선을 보고 도킹하는 과정이 끝난 뒤, 팔에 관측을 전달하기 전에 Isaac Sim 장면에서 정지선을 숨깁니다. 해당 실행의 `summary.json`에 `stop_line_hidden_at_s`가 기록됩니다.
- `--act-wrist-focal-mm`은 ACT 실행의 손목 초점거리를 바꿉니다. 기본 14.5mm의 수평 화각은 약 79°이며, 7mm에서는 약 119°입니다. `summary.json`의 `cube_in_wrist_frustum_frames`는 큐브 중심이 카메라의 기하학적 시야 안에 있던 관측 수입니다. 가림 여부는 저장한 영상으로 확인할 수 있습니다.
- 제어 비교 시 팔 관절의 한 틱 목표 변화 제한은 --act-arm-step-deg로 설정합니다. 기본값은 2°입니다. --act-temporal-ensemble 0.01을 지정하면 25 Hz의 각 틱에서 ACT를 다시 계산하고 같은 시점에 대해 겹치는 예측을 평균합니다.
- 실행별 `results` 폴더의 `summary.json`에서 `act_model`, `wrist_source`, `wrist_rgb_frames`, `act_commands`, `cargo_settled_inside_tray`, `act_error`를 확인할 수 있습니다. 손목 영상은 `camera-wrist-first.png`, 추론 로그는 `act-worker.log`에 저장됩니다.

과제 그림에서 시뮬레이션 B-1은 경로점 제어이고 실물 B-2는 ACT입니다. 위 ACT 옵션은 별도의 시뮬레이션 실험용입니다. 체크포인트가 정상적으로 추론해도 적재 성공률은 실물과 시뮬레이션의 카메라 자세, 작업대 배치, 물체 크기, 관절 보정에 따라 달라집니다.
