# SO-101 ACT 학습

`Duckiebot_arm_IsaacSim` 폴더의 PowerShell에서 실행합니다. 처음 실행할 때 `uv`가 프로젝트의 `.venv`에 Python 3.13과 학습에 필요한 LeRobot, CUDA용 PyTorch를 준비합니다. 학습에는 CUDA를 사용할 수 있는 NVIDIA GPU가 필요합니다. Isaac Sim은 `run.cmd`에서 자체 Python으로 실행합니다.

## 데이터 확인 및 준비

```powershell
.\train-act.cmd --list-datasets
.\train-act.cmd --prepare-only
```

`training.yaml`의 `act.dataset`이 학습에 사용할 데이터를 선택합니다. `datasets`에는 LeRobot v3.0 폴더와 `.tar.gz` 원본이 있습니다. 같은 이름의 폴더가 있으면 폴더를 읽고, 압축 파일만 있으면 처음 사용할 때 `datasets`에 풉니다. `--prepare-only`로 학습을 시작하기 전에 선택한 데이터의 검증과 압축 해제 또는 병합을 완료할 수 있습니다.

| 실물 시연 데이터 | 동일한 내용의 압축 파일 | 에피소드 | 프레임 |
| --- | --- | ---: | ---: |
| `data1_20` | `data1_10.tar.gz` | 20 | 7,325 |
| `data2_10` | `data2_20.tar.gz` | 10 | 3,508 |
| `data3_10` | `data3_10.tar.gz` | 10 | 4,078 |

각 행의 폴더와 압축 파일은 같은 데이터입니다. 병합 설정에는 각 행에서 이름 하나만 선택합니다. 데이터는 25 Hz 손목 카메라 RGB(640×480)와 SO-101 관절 위치 여섯 개로 구성됩니다. `observation.state`와 `action` 모두 `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper` 순서입니다. 팔 관절은 도 단위이고 그리퍼는 0–100 범위입니다.

다른 데이터셋을 추가할 때도 LeRobot 폴더 또는 `<이름>.tar.gz` 파일을 `datasets`에 넣고 확장자를 제외한 이름을 설정에 적습니다. `dataset_dir`와 `init_from`의 상대 경로는 YAML 파일의 위치를 기준으로 해석합니다. 다른 설정을 사용하려면 `--config`에 YAML 경로를 전달합니다.

## 학습 방식 선택

기본 설정은 `data3_10`으로 추가 학습합니다. `init_from`이 가리키는 곳은 모델 가중치와 전처리·후처리 파일이 들어 있는 `pretrained_model` 복사본입니다. 기존 가중치에서 시작해 새 최적화 상태와 선택한 데이터의 정규화 통계로 학습합니다.

```yaml
dataset_dir: datasets
act:
  dataset: data3_10
  init_from: models/act/data2_10_act_ft_data1_10_act-020000
```

새 ACT 모델을 학습하거나 여러 데이터를 함께 사용하려면 `training.yaml`을 다음과 같이 설정합니다. 한 데이터만 사용하려면 `dataset: data3_10`처럼 이름을 직접 지정합니다.

```yaml
dataset_dir: datasets
act:
  dataset: [data1_20, data2_10, data3_10]
  name: data_all
```

병합한 데이터는 이 예에서 `datasets\data_all`에 생성됩니다. 에피소드의 출처와 인덱스 범위는 `merged_from.json`에 기록됩니다. 같은 구성은 다시 사용할 수 있습니다. 데이터를 추가하거나 순서를 바꾸면 새 `name`을 지정합니다. 병합과 추가 학습을 함께 쓰려면 같은 `act` 설정에 `init_from`을 추가합니다.

## 학습하고 Isaac Sim에서 실행

```powershell
.\train-act.cmd --steps 20000 --output-dir act_train/runs/data3_10_my_run --model-name data3_10-finetuned
.\run.cmd --list-act-models
.\run.cmd view --act-model data3_10-finetuned
```

Isaac Sim 창에서 Play를 누르면 Duckiebot이 도킹한 뒤 ACT가 적재를 시도합니다. 팔만 실행하거나 손목 카메라와 제어 설정을 바꾸려면 [ACT 모델 실행 가이드](ACT_MODELS.md)를 참고합니다.

기본 학습값은 20,000 스텝, 배치 크기 16, 데이터 로더 워커 4개입니다. 배치 크기와 워커 수는 각각 `--batch-size`와 `--num-workers`로 조정할 수 있습니다. 체크포인트는 1,000 스텝 간격과 마지막 스텝에 저장됩니다. 기본 실행 폴더는 `act_train\runs` 아래에 데이터셋 이름과 추가 학습에 사용한 모델 이름을 바탕으로 생성됩니다. 이전 실행 폴더가 있으면 새 `--output-dir`를 지정합니다.

마지막 체크포인트의 `pretrained_model` 폴더는 `models\act`에 등록되고 실행 폴더 옆에 `<실행 이름>_model.tar.gz`로 보관됩니다. 기본 모델 이름은 실행 폴더 이름입니다. `--no-publish`와 `--no-archive`로 각 결과물 생성을 생략할 수 있습니다.

## 기존 체크포인트 비교

ACT 모델 6개의 저장된 체크포인트 160개를 `data3_10`의 고정 구간 40개에서 재평가했습니다. 그래프는 각 구간에서 예측한 다음 100스텝의 관절 명령을 시연 데이터와 비교한 정규화 평균 절대 오차(MAE)를 보여 줍니다. 평가에는 일부 모델이 학습에 사용한 데이터가 포함됩니다. [체크포인트 재평가 그래프](../act_loss_curves.png)
