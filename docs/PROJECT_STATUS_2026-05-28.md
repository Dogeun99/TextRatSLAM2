# TextRatSLAM2 프로젝트 상태 요약

작성일: 2026-05-28
목적: 폴더 이전 + 지금까지 작업 + 현재 상황 정리

---

# 1부: 옮겨야 할 폴더 목록

## 1-1. 필수 폴더 (프로젝트 직접 구성, 반드시 함께 이동)

| # | 경로 | 크기 | 역할 |
|---|---|---|---|
| 1 | `/home/asmr/rolling_ws_1` | 3.9G | OpenRatSLAM2 백엔드 (ratslam_pc, ratslam_em 노드) |
| 2 | `/home/asmr/textratslam_ws` | 621M | textslam_ros bridge (★핵심 정정 파일 textslam_node.cpp) |
| 3 | `/home/asmr/TextSLAM` | 367M | TextSLAM 라이브러리 (P7+13+22 guard 적용) |
| 4 | `/home/asmr/paddleocr_ros` | 2.6G | PaddleOCR 텍스트 검출 bridge |
| 5 | `/home/asmr/paddleocr_models` | 150M | PaddleOCR 추론 모델 (paddleocr_ros 가 사용) |

## 1-2. 데이터 폴더

| # | 경로 | 크기 | 역할 |
|---|---|---|---|
| 6 | `/home/asmr/Desktop/textratslam2` | 4.3G | 모든 실험 결과 (Phase 13~28, recorded bag) |
| 7 | `/home/asmr/Desktop/textSLAM_outdoor_datasets` | 93G | GT 데이터셋 + 입력 이미지 (A_Indoor 63G, 4_Outdoor 31G) |

→ 실제 사용 중인 건 `A_Indoor/2_AIndoorLoop/Seq_06`. 4_Outdoor 는 본 실험과 무관할 수 있으니 용량 부담 시 별도 판단.

## 1-3. 관련 가능성 있으나 불확실 (직접 확인 필요)

| 경로 | 크기 | 메모 |
|---|---|---|
| `/home/asmr/rolling_ws_1_copy` | 3.9G | rolling_ws_1 백업본으로 추정 |
| `/home/asmr/First_Succuess` | 10G | 이전 성공 결과 백업으로 추정 |
| `/home/asmr/neuroslam`, `neuroslam1` | 각 2.4G | 다른 bio-inspired SLAM 실험으로 추정 |

→ 이 폴더들은 본 프로젝트 실행에 직접 필요하지 않을 가능성이 큼. 내용 확인 후 결정 권장.

---

## ⚠️ 1-4. 폴더 이전 시 가장 중요한 주의사항

**config yaml 과 node parameter 가 절대경로 `/home/asmr/...` 를 hardcode 하고 있음.**

확인된 hardcoded 경로:
- `textratslam_ws/.../config/textslam_aindoor_Seq_01~08.yaml` — 모든 시퀀스 yaml
- `textslam_yaml_path: "/home/asmr/textratslam_ws/install/..."` — node 설정

**결론: 폴더를 다른 경로로 옮기면 실행이 깨집니다.**

안전한 이전 방법 2가지:
1. **같은 `/home/asmr/` 구조를 유지** (예: 다른 디스크에 mount 하되 경로는 동일) → 수정 불필요
2. **경로를 바꿔야 하면**, 옮긴 뒤 아래를 일괄 치환:
   ```bash
   grep -rl "/home/asmr/" <새경로>/textratslam_ws/src/textslam_ros/config/
   # → sed 로 새 경로로 치환 후 colcon build 재실행
   ```

이전 후에는 반드시 `colcon build` 다시 실행 (install 폴더의 절대경로 갱신 필요).

---

# 2부: 지금까지 한 작업 요약

## 2-1. 프로젝트 목표

텍스트 기반 SLAM(TextSLAM) + 생체모방 SLAM 백엔드(OpenRatSLAM2) 를 PaddleOCR 텍스트 검출로 연결.
**최종 목표: RobotPose trajectory 가 GT 와 비슷한 형태(닫힌 루프, X≈3.15m, Y≈2.55m, X/Y≈1.235)로 나오게 하기.**

## 2-2. 데이터 파이프라인

```
AIndoorLoop Seq_06 (입력 이미지)
   ↓
PaddleOCR (텍스트 검출) → /paddleocr/detections (JSON)
   ↓
TextSLAM (텍스트 특징 기반 tracking) → camera pose
   ↓
textslam_node.cpp (bridge, ★우리가 정정하는 핵심 파일)
   - /odom 발행 (vtrans, vrot)
   - /view_template 발행 (vt_id, relative_rad)
   ↓
ratslam_pc (PoseCell Network) → ratslam_em (Experience Map)
   ↓
/ExperienceMap/RobotPose ← 최종 출력
```

## 2-3. Phase 13~28 진행 표

| Phase | 시도 내용 | 결과 | 의미 |
|---|---|---|---|
| 13~16 | 초기 측정 / loop 수정 | 직선 | yaw 미발현 |
| 17 | full GT baseline | 직선 (X/Y 0.040) | baseline |
| 18 | 회전 진단 | (진단) | |
| 19 | vtrans 수정 | crash 31% | Eigen empty matrix |
| 20 | relative_rad 정정 | crash 31% | 일부 데이터 |
| 21 | crash 진단 | (진단) | |
| 22 | Sim3 + frame 수정 | crash 0, X/Y 0.171, yaw +19° | 안정 baseline 확보 |
| 23 | vtrans ×1.8073 | X/Y 0.081 | 잘못된 방향, revert |
| 24 | 메커니즘 진단 | (진단) | linear.x 만, yaw 1/32 손실 발견 |
| **25** | **frame convention 수정** | **PARTIAL, X/Y 0.566, yaw -260°** | **★최초 곡선 발현 (breakthrough)** |
| 26 | view_template 진단 | (정정 0건) | vt 매치 활발, graph correction 약함 |
| 27 | pc_vt_inject_energy 0.5→1.0 | FAIL, X 23.8m 폭주 | 가설 폐기 |
| 28 | pc_cell_x_size 0.10→0.25 | FAIL, X 58m 폭주, Tracking LOST | 가설 폐기 |

## 2-4. 결정적으로 알아낸 사실

1. **/odom (bridge 출력) 은 GT 수준 정합** — ATE 0.067m (P25). 문제는 OpenRatSLAM2 내부.
2. **Frame convention 수정이 핵심 돌파구** — vtrans/vrot 축 정정만으로 yaw 19° → 260° (13배 발현).
3. **vt 매치 자체는 잘 작동** — fp_match 287회, 재방문 전환 27%, 시작점 회귀 5%.
4. **PoseCell → ExperienceMap 의 graph correction 이 약함** — Y range 가 GT 의 3.4배로 부풀려짐.
5. **yaml parameter 를 키우면 trajectory 폭주** — pc_vt_inject_energy, pc_cell_x_size 둘 다 키웠더니 X 가 5~12배 폭주. default 값이 가장 안정.

---

# 3부: 현재 상황

## 3-1. 가장 좋은 결과 = Phase 25

- 위치: `Desktop/textratslam2/data/phase25_fixframe_seq06/`
- X range 4.92m (GT 3.15, 차이 1.77 — 가까움)
- Y range 8.68m (GT 2.55, 차이 6.13 — 3.4배 부풀림)
- X/Y 0.566 (GT 1.235)
- Yaw -260° (곡선 발현)
- 판정: PARTIAL (4 기준 중 3 통과, Y range 만 실패)

## 3-2. 현재 코드 / 설정 상태

| 파일 | 상태 |
|---|---|
| `textslam_node.cpp` | P20 (relative_rad) + P25 (frame fix) 정정 적용 |
| `aindoor_ratslam.yaml` | 모든 parameter baseline 복귀 (pc_vt_inject_energy 0.5, pc_cell_x_size 0.10) |
| OpenRatSLAM2 코드 | 미수정 (절대 안 건드림) |
| TextSLAM 라이브러리 | P7+13+22 guard 만 |
| paddleocr_ros | 미수정 |

→ **지금 상태로 다시 실행하면 Phase 25 결과(PARTIAL)를 재현 가능.**

## 3-3. 미해결 핵심 문제

**Y range 가 GT 의 3.4배로 부풀려지는 것.** X 는 GT 에 가까운데 Y 만 큼.
- 단순 scale 문제 아님 (scale 이면 X 도 같이 커져야 함)
- PoseCell → ExperienceMap 단계에서 한 방향(Y) 으로 drift 누적되는 것으로 추정

## 3-4. 다음에 시도할 후보 (아직 미실행)

| 가설 | 내용 | 시도 위치 | 위험 |
|---|---|---|---|
| B | yaw 한 방향 누적 drift | textslam_node 의 vrot sign/scale | 낮음 |
| C | vt_id 0 (텍스트 없는 frame, 24%) 이 혼란 유발 | textslam_node 에서 vt_id 0 skip | 중간 |
| D | exp_delta_pc_threshold 줄임 (0.5→0.25) | yaml | 중간 |
| E | P25 그대로 다른 Seq 측정 (일반화 검증) | launch seq:=Seq_XX | 낮음 |

## 3-5. 제약 사항 (반드시 지킴)

- OpenRatSLAM2 노드 코드(.cpp/.h) 절대 미수정 — yaml parameter 로만 조절
- PaddleOCR 추론 엔진 미수정
- TextSLAM 알고리즘 미수정 (guard 만)
- 수정 가능한 곳: `textslam_node.cpp` (bridge) + `aindoor_ratslam.yaml` (parameter)

---

# 4부: 빠른 재개 방법 (폴더 이전 후)

```bash
# 1. 환경 source
source /opt/ros/humble/setup.bash
source <경로>/textratslam_ws/install/setup.bash
source <경로>/rolling_ws_1/install/setup.bash

# 2. build (경로 바뀌었으면 필수)
cd <경로>/textratslam_ws && colcon build --packages-select textslam_ros

# 3. launch (seq:=Seq_06 필수! 기본값은 Seq_01)
ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_06

# 4. bag play (rate 0.05 가 baseline)
ros2 bag play <경로>/Desktop/textratslam2/data/recorded_bags/seq06_full_gt_bag --rate 0.05
```

상세 산출물 정리: `Desktop/textratslam2/data/SANCHULMUL_SUMMARY.md`
