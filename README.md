# TextRatSLAM2

텍스트 기반 SLAM(**TextSLAM**)과 생체모방 SLAM 백엔드(**OpenRatSLAM2**)를 **PaddleOCR** 텍스트 검출로 연결하는 통합 시스템.

실내 복도 환경의 간판/표지 텍스트를 시각 특징으로 사용하여, 카메라 궤적을 추정하고 이를 Pose Cell Network + Experience Map 기반의 위상 지도로 변환한다.

---

## 1. 시스템 구조

```
AIndoorLoop 데이터셋 (입력 이미지)
   │
   ▼
PaddleOCR (paddleocr_ros)          텍스트 검출
   │  /paddleocr/detections (JSON)
   ▼
TextSLAM (외부 라이브러리 + 본 repo의 patch)   텍스트 특징 기반 카메라 추정
   │  camera pose (OpenCV camera frame)
   ▼
textslam_ros (textslam_node.cpp)   ★ bridge — 본 연구의 핵심 정정 파일
   │  /odom (vtrans, vrot)
   │  /view_template (vt_id, relative_rad)
   ▼
ratslam (OpenRatSLAM2)             ratslam_pc (Pose Cell) → ratslam_em (Experience Map)
   │
   ▼
/ExperienceMap/RobotPose           최종 출력 궤적
```

## 2. 디렉토리 구성

| 폴더 | 내용 | 원본 |
|---|---|---|
| `ratslam/` | OpenRatSLAM2 백엔드 (Pose Cell + Experience Map 노드) | OpenRatSLAM 기반, GPL v3 |
| `ratslam_topological_msgs/` | ratslam 의 ROS2 메시지 정의 (ViewTemplate 등) | |
| `textslam_ros/` | **TextSLAM ↔ RatSLAM bridge (본 연구 핵심)** | 자체 작성 |
| `paddleocr_ros/` | PaddleOCR 텍스트 검출 ROS2 노드 | 자체 작성 |
| `textslam_patches/` | TextSLAM 라이브러리 수정 파일 (아래 3절 참고) | SJTU-ViSYS/TextSLAM 의 patch |
| `docs/` | 프로젝트 상태, 실험 보고서, 결과 plot | |

## 3. TextSLAM 라이브러리 설치 (외부 + patch)

TextSLAM 본체는 외부 저장소이므로 본 repo 에 포함하지 않는다. 아래처럼 원본을 받고, `textslam_patches/` 의 수정 파일로 덮어쓴다.

```bash
git clone https://github.com/SJTU-ViSYS/TextSLAM.git
cd TextSLAM
# 본 repo 의 patch 적용 (Eigen empty-matrix guard 등)
cp <TextRatSLAM2>/textslam_patches/frame.cc       src/frame.cc
cp <TextRatSLAM2>/textslam_patches/Sim3Solver.cc  src/Sim3Solver.cc
```

수정 내용:
- `frame.cc` — SetPose / mRwc(camera→world) 관련 정정
- `Sim3Solver.cc` — 빈 행렬(empty matrix) 접근 시 Eigen assertion 으로 인한 crash 방지 guard (identity fallback)

## 4. 데이터셋 / 모델 (repo 미포함)

용량 문제로 GitHub 에 올리지 않는다. 아래 위치에서 별도 준비:

| 항목 | 원래 위치 | 크기 | 비고 |
|---|---|---|---|
| AIndoorLoop 데이터셋 | `textSLAM_outdoor_datasets/A_Indoor/2_AIndoorLoop/Seq_06` | 63G (A_Indoor 전체) | GT + 입력 이미지. 실험은 Seq_06 사용 |
| 입력 rosbag | `textratslam2/data/recorded_bags/seq06_full_gt_bag` | 3.9G | bag play 입력 |
| PaddleOCR 모델 | `paddleocr_models/` + `paddleocr_ros/models/` | 약 250M | OCR 추론 가중치 |
| 실험 결과 (Phase 13~28) | `textratslam2/data/phase*/` | 47M | 각 phase 산출물 |
| 결과 rosbag | `textratslam2/data/recorded_bags/phase*` | 약 200M | phase 별 출력 bag |

→ TextSLAM 데이터셋(AIndoorLoop)은 SJTU-ViSYS TextSLAM 프로젝트 페이지에서 받을 수 있다.

## 5. clone 후 셋업 / 빌드 / 실행

> ⚠️ **이 repo 는 clone 후 바로 `colcon build` 가 되지 않는다.** 아래 절차를 순서대로 따라야 한다. 이유: (a) 패키지가 최상위에 있어 워크스페이스 `src/` 로 옮겨야 함, (b) TextSLAM 본체가 미포함이고 CMakeLists 가 절대경로를 참조함, (c) config 절대경로, (d) 외부 데이터셋/모델 필요.

### 5-1. 시스템 의존성 설치

```bash
# ROS2 Humble + Rolling 두 배포판, 그리고:
sudo apt install libopencv-dev libeigen3-dev libceres-dev \
    libboost-serialization-dev libirrlicht-dev libgl1-mesa-dev \
    ros-humble-cv-bridge ros-humble-image-transport nlohmann-json3-dev
pip install paddleocr paddlepaddle    # PaddleOCR 추론
```

### 5-2. TextSLAM 본체 받고 patch 적용

```bash
git clone https://github.com/SJTU-ViSYS/TextSLAM.git ~/TextSLAM
cp <이 repo>/textslam_patches/frame.cc       ~/TextSLAM/src/frame.cc
cp <이 repo>/textslam_patches/Sim3Solver.cc  ~/TextSLAM/src/Sim3Solver.cc
```

→ TextSLAM 을 `~/TextSLAM` 이 아닌 다른 경로에 두면, `textslam_ros/CMakeLists.txt` 의
`set(TEXTSLAM_ROOT "/home/asmr/TextSLAM")` 를 본인 경로로 수정해야 한다.

### 5-3. 워크스페이스 구조로 배치

```bash
# Humble 워크스페이스 (textslam_ros + paddleocr_ros + topological_msgs)
mkdir -p ~/textratslam_ws/src
cp -r <이 repo>/textslam_ros            ~/textratslam_ws/src/
cp -r <이 repo>/paddleocr_ros           ~/textratslam_ws/src/
cp -r <이 repo>/ratslam_topological_msgs ~/textratslam_ws/src/topological_msgs

# Rolling 워크스페이스 (ratslam)
mkdir -p ~/rolling_ws_1/src
cp -r <이 repo>/ratslam                  ~/rolling_ws_1/src/
cp -r <이 repo>/ratslam_topological_msgs ~/rolling_ws_1/src/topological_msgs
```

### 5-4. 절대경로 수정 (다른 환경일 때 필수)

config yaml 의 `textslam_yaml_path` 가 **사용자명 + 워크스페이스 이름 + install 구조까지** 박힌 절대경로다.
예: `/home/asmr/textratslam_ws/install/textslam_ros/share/textslam_ros/config/textslam_aindoor_textslam.yaml`

따라서 `/home/asmr` → `$HOME` 치환만으로는 부족하고, **워크스페이스 이름(`textratslam_ws`)까지 본인 환경에 맞춰야** 한다.

```bash
# 본인 워크스페이스가 ~/textratslam_ws 이고 사용자명만 다르면:
sed -i "s#/home/asmr/textratslam_ws#$HOME/textratslam_ws#g" \
    ~/textratslam_ws/src/textslam_ros/config/textslam_aindoor_Seq_*.yaml

# 워크스페이스 이름이 다르면 그 이름까지 치환. 빠진 경로 없는지 최종 확인:
grep -rn "/home/asmr" ~/textratslam_ws/src/textslam_ros/config/
```

> 참고: `textslam_yaml_path` 는 `install/share/...` 를 가리키므로, **5-5 빌드 후**에 그 파일이 생성된다 (src/config → install/share 복사). 경로만 본인 환경에 맞으면 정상 동작한다.
> TextSLAM 설정 파일 내부의 `Exp.read_path` 는 `/tmp/unused/` 더미값이라 수정 불필요 (이미지는 ROS topic 으로 받음).

### 5-5. 빌드

```bash
# Rolling: ratslam
source /opt/ros/rolling/setup.bash
cd ~/rolling_ws_1 && colcon build --packages-select topological_msgs ratslam

# Humble: textslam_ros + paddleocr_ros
source /opt/ros/humble/setup.bash
cd ~/textratslam_ws && colcon build --packages-select topological_msgs textslam_ros paddleocr_ros
```

### 5-6. 데이터 준비 (4절 참고)

AIndoorLoop 데이터셋 + 입력 rosbag(`seq06_full_gt_bag`) + PaddleOCR 모델을 4절의 위치에 배치.

### 5-7. 실행

```bash
source ~/rolling_ws_1/install/setup.bash
source ~/textratslam_ws/install/setup.bash

# launch (seq:=Seq_06 필수 — 기본값 Seq_01 이면 crash)
ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_06

# 입력 bag 재생 (rate 0.05 가 baseline)
ros2 bag play <경로>/seq06_full_gt_bag --rate 0.05
```

→ 정상이면 `/ExperienceMap/RobotPose` 토픽으로 궤적이 출력된다. 현재 코드 상태로 Phase 25 결과(PARTIAL)가 재현된다.

## 6. ⚠️ 주의사항

### 6-1. 절대경로 hardcode
`textslam_ros/config/textslam_aindoor_Seq_*.yaml` 와 node parameter 에 `/home/asmr/...` 절대경로가 박혀 있다. **다른 환경에서 쓰려면 경로를 본인 환경에 맞게 수정 후 `colcon build` 재실행** 해야 한다.

```bash
grep -rl "/home/asmr/" textslam_ros/config/
# → 본인 경로로 일괄 치환
```

### 6-2. 수정 가능 / 금지 영역 (연구 제약)
- ✅ 수정 가능: `textslam_ros/src/textslam_node.cpp` (bridge), `ratslam/config/aindoor_ratslam.yaml` (parameter)
- ❌ 수정 금지: OpenRatSLAM2 노드 코드(.cpp/.h), PaddleOCR 추론 엔진, TextSLAM 알고리즘 (guard 외)

### 6-3. launch 시 `seq:=Seq_06` 필수
기본값이 `Seq_01` 이라 생략하면 잘못된 데이터셋 yaml 로 실행되어 crash 한다.

### 6-4. 워크스페이스 격리
`ratslam` 은 ROS2 Rolling, `textslam_ros`/`paddleocr_ros` 는 Humble 기반. 빌드/실행 시 환경 source 충돌 주의.

---

## 7. 현재 진행 상황 (2026-05-28)

### 목표
RobotPose 궤적이 GT 와 비슷한 형태(닫힌 루프, X≈3.15m, Y≈2.55m, X/Y≈1.235)로 나오게 하는 것.

### 진행 요약 (Phase 13~28)

| Phase | 시도 | 결과 |
|---|---|---|
| 17 | full GT baseline | 직선 (X/Y 0.040) |
| 22 | Sim3 + frame 수정 | crash 0 안정 baseline, X/Y 0.171 |
| 24 | 메커니즘 진단 | linear.x 만 사용, yaw 1/32 손실 발견 |
| **25** | **frame convention 수정** | **★PARTIAL — 최초 곡선 발현, X/Y 0.566, yaw -260°** |
| 26 | view_template 진단 | vt 매치는 활발, graph correction 약함 |
| 27 | pc_vt_inject_energy 0.5→1.0 | FAIL — X 23.8m 폭주 |
| 28 | pc_cell_x_size 0.10→0.25 | FAIL — X 58m 폭주, Tracking LOST |

### 현재 가장 좋은 결과 = Phase 25 (PARTIAL)
- X range 4.92m (GT 3.15) — 가까움
- Y range 8.68m (GT 2.55) — **3.4배 부풀림 (미해결 핵심 문제)**
- X/Y 0.566, Yaw -260° (곡선 발현)

상세 분석: [docs/PROJECT_STATUS_2026-05-28.md](docs/PROJECT_STATUS_2026-05-28.md), [docs/phase25_REPORT.md](docs/phase25_REPORT.md), [docs/phase26_REPORT.md](docs/phase26_REPORT.md)

### 핵심 발견
1. bridge 출력(/odom)은 GT 수준 정합 (ATE 0.067m) — 문제는 OpenRatSLAM2 내부
2. frame convention 수정이 돌파구 — yaw 발현 13배 증가
3. yaml parameter 를 키우면 궤적 폭주 — default 값이 가장 안정

---

## 8. 라이센스

- `ratslam/` (OpenRatSLAM2): **GNU GPL v3** (`ratslam/LICENSE` 참고)
- TextSLAM: 원본 [SJTU-ViSYS/TextSLAM](https://github.com/SJTU-ViSYS/TextSLAM) 라이센스 따름
- `textslam_ros/`, `paddleocr_ros/`: 자체 작성
