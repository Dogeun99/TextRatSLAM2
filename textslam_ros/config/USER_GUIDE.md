# Phase 3-C-pre 시각적 검증 환경 — 사용자 가이드

## 1. 사전 준비 — 3개 터미널

각 터미널에서 동일하게 source:
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash
```

(paddleocr_ros 도 통합 launch 에 포함되므로 자동 실행됨 — 별도 source 불필요)

## 2. 실행 절차

### 터미널 1 — 통합 노드 (4 nodes + 2 GUI)

**D435i Corridor (기본, 시작부)**:
```bash
ros2 launch textslam_ros corridor_d435i_full.launch.py
```

**D435i Corridor 후반부 (300초 offset)**:
별도 터미널에서 bag 실행 시 `--start-offset 300` 사용.

**다른 데이터셋 (image_topic override)**:
```bash
# gnu_data1 또는 gnu_data2 (학교 데이터, CompressedImage)
# 주의: 해상도가 D435i 와 다르면 별도 textslam yaml 필요.
ros2 launch textslam_ros corridor_d435i_full.launch.py \
  image_topic:=/camera/image/compressed use_compressed:=true

# KAIST Urban30 (참고용, K3 stuck 확정 — SLAM 초기화 안 됨)
ros2 launch textslam_ros corridor_d435i_full.launch.py \
  image_topic:=/camera/image/compressed use_compressed:=true
```

4 노드 시작 + 2 GUI 창 표시:
- openRatSLAM Experience Map (Irrlicht 창)
- openRatSLAM Pose Cell Network (Irrlicht 창)

터미널 1 에 다음 로그 (Phase 3-C-pre 로깅):
- `Subscribed to ...` (구독 시작)
- `TextSLAM instantiated successfully`
- **`OCR detected N text(s): "..."`** (1초 throttle, 인식된 텍스트 가시화)
- **`Published ViewTemplate #N vt_id=X ...`** (KF 마다, throttle 없음)
- **`Published Odometry #N pos=(x, y, z)`** (1초 throttle, 위치 가시화)
- `Stats: ...` (5초 마다 누적 카운트)

### 터미널 2 — RViz 시각화

```bash
rviz2 -d /home/asmr/textratslam_ws/install/textslam_ros/share/textslam_ros/config/rviz/corridor_d435i.rviz
```

RViz 표시:
- 카메라 영상 (D435i color stream)
- ExperienceMap Markers (ratslam 노드/엣지)
- Robot Pose (ratslam, 빨간 화살표)
- TextSLAM Odom (Phase 3-B-3-γ, 초록 화살표 + 누적 trajectory)
- Fixed Frame: `odom` (textslam_node 발행)

### 터미널 3 — bag replay

**D435i corridor 시작부**:
```bash
ros2 bag play /home/asmr/Desktop/gnu_datasets/gnu_data3/ \
  --topics /camera/camera/color/image_raw
```

**D435i corridor 후반부 (5분 시점부터)**:
```bash
ros2 bag play /home/asmr/Desktop/gnu_datasets/gnu_data3/ \
  --topics /camera/camera/color/image_raw --start-offset 300
```

**gnu_data1 school**:
```bash
ros2 bag play /home/asmr/Desktop/gnu_datasets/gnu_data1/rosbag_school_data1/ \
  --topics /camera/image/compressed
```

bag 진행률은 자체적으로 표시됨.

## 3. 평가 기준

### 터미널 1 (가장 중요한 가시화)
- **OCR 텍스트**: 한글/영문/숫자 어느 것이 인식되는지, 잡음 비율
- **ViewTemplate #1, #2, ...**: sequential 발행 (ratslam_pc assertion 통과 증거)
- **Odometry #N pos=(...)**: trajectory 좌표 변화
- **Stats**:
  - `state=2` (OK) 유지 시간
  - `kfs` 누적 증가율
  - `pub_vt` / `pub_odom` 카운트
  - `match_a` vs `match_b` 비율 (양방향 sync 효과)

### openRatSLAM Experience Map 창
- 로봇 마커 이동
- map node (점) 점차 추가
- map edge (선) 연결

### openRatSLAM Pose Cell Network 창
- 활성 cell (주황색 구) 의 3D 격자 내 이동
- 빨간 누적 motion vector

### RViz
- 카메라 영상 (D435i color)
- ExperienceMap MarkerArray 시각화
- RatSLAM RobotPose 화살표
- TextSLAM Odom 누적 (초록 화살표 trail, Keep=1000)

## 4. 데이터셋 적합성 (Phase 3-C-pre 검증 결과)

| 데이터셋 | image 토픽 | use_compressed | 적용 상태 |
|---|---|---|---|
| D435i corridor (gnu_data3) | /camera/camera/color/image_raw | false | **OK 도달 (~10s), KF 생성, ratslam end-to-end 동작** |
| KAIST Urban30 | /camera/image/compressed | true | K3 stuck (NOT_INITIALIZED, 도메인 부정합) |
| gnu_data1 school | /camera/image/compressed | true | **해상도 불일치** — 별도 textslam yaml 필요 |
| gnu_data2 | /camera/image/compressed | true | 미검증 (해상도 issue 가능성) |

## 5. 문제 해결

### ratslam GUI 창이 안 뜸
```bash
echo $DISPLAY
# 빈 값이면: export DISPLAY=:0 (또는 :1)
```

### `Width==Set->Width` assertion 으로 textslam_node 가 죽음
데이터셋의 카메라 해상도와 textslam yaml 의 width/height 불일치. 데이터셋별 textslam yaml 작성 필요. D435i 외 데이터셋은 별도 yaml 작성 권장.

### OCR 텍스트가 잡음만 ("Z", "3" 등 짧은 토큰)
정상 — 큰 텍스트가 보이면 더 의미 있는 단어가 인식됨 (예: "청량리", "광운대", "신도림", "공학과", "준비실").

### state=2 OK 진입이 안 됨
- TextSLAM 의 motion+text 기반 초기화에 충분한 데이터 부족
- 시퀀스 시작부에 텍스트가 적거나 motion 이 부족
- 가능 해결: bag 다른 시점 시도 (`--start-offset N`)

### ViewTemplate #1 이후 정지
- TextSLAM 이 LOST 진입 (state=3)
- 조건부 발행 정상 동작 — ratslam 데이터 오염 방지
- 다음 OK 진입까지 대기

## 6. 본 통합 contribution 시각적 입증 체크리스트

✅ TextSLAM frontend (Visual + Semantic Text) → ROS2 토픽 → OpenRatSLAM2 backend (Pose Cell + Experience Map) end-to-end 동작.

확인 가능한 증거:
1. 터미널 1 의 `Published ViewTemplate #N` 발행 이벤트
2. 터미널 1 의 `Published Odometry #N` 발행 이벤트
3. openRatSLAM 두 GUI 창 활성화
4. RViz 의 ExperienceMap 마커 + RobotPose
5. 모든 노드 segfault/abort 없이 종료

## 7. Phase 3-C 정량 평가 — 5 시점 검증

### 데이터셋 정체성 (D435i Corridor = gnu_data3)

- **저장 위치**: `/home/asmr/Desktop/gnu_datasets/gnu_data3/corridor_raw_10min_0.db3`
- **환경**: 경상국립대학교 건물 복도 (controlled indoor)
- **부착물**: 사용자가 1호선 지하철역 이름 프린트물을 복도에 임의 부착
- **이동**: 임의 왕복 (random back-and-forth)
- **시퀀스 길이**: 664.4초 (~11분), D435i RGB 30Hz

### 5 시점 검증 (각 offset, 75초 bag + 90초 launch)

```bash
for OFFSET in 0 120 240 360 480; do
  ros2 bag play /home/asmr/Desktop/gnu_datasets/gnu_data3/ \
    --topics /camera/camera/color/image_raw --start-offset $OFFSET
done
```

### 평가 기준
- OK 유지 시간 (state=2 비율)
- KF 누적 (kfs)
- ViewTemplate 발행 수 (pub_vt)
- OCR 인식 텍스트 카테고리 (1호선 역 이름 / 학교 표지 / 숫자 / 잡음)
- **vt_id 중복 여부** (loop closure 시도 직접 증거)

### Loop closure 시도 — 핵심 검증 항목

D435i Corridor 가 왕복 환경이므로 같은 위치 재방문 시 같은 1호선 역 이름이 인식되어야 함.

- **패턴 1 (LC-1, 이상적)**: 같은 vt_id 가 여러 번 발행됨 → 본 통합의 loop closure 완전 동작
- **패턴 2 (LC-2, Phase 3-C 검증 확정)**: 매번 새 vt_id 발행 + 같은 OCR 텍스트 반복 → TextSLAM 의 loopClosing 이 ratslam 으로 전달 안 됨. 본 연구 코드의 추가 매핑 필요 (Phase 3-D 또는 future work).
- **패턴 3 (LC-3)**: 같은 OCR 텍스트 반복 없음 → 90초 분량 부족

Phase 3-C 결과: **패턴 2 (LC-2) 확정**. 같은 텍스트 (예: "종로3가" 4회, "동대문" 7회) 가 반복 인식되었으나 매 KF 마다 새 vt_id 발행. TextSLAM 의 KeyFramesInMap() 가 단조 증가만 하므로 polling 으로 loop closure 감지 불가.

## 8. Phase 3-D-2-indoor-A — AIndoorLoop 8 시퀀스 사용자 직접 검증

### 데이터셋 정체성
- TextSLAM-Dataset *Indoor sequences for loop test* (8 sequences, Seq_01~Seq_08)
- Intel RS-D455 (D435i 와 동일 calibration: fx=384.396, fy=382.825, cx=315.635, cy=249.182)
- 원본 60fps → 본 통합 30fps downsampling (`--frame_skip 2`)
- TextSLAM 저자가 *printed texts* 부착 + loop test 의도로 촬영

### 8 시퀀스 정량 (30fps downsampled bag 생성 완료)

| 시퀀스 | 원본 frames | 30fps frames | gt.txt lines |
|--------|------------|-------------|-------------|
| Seq_01 | 4131 | 2066 | 53783 |
| Seq_02 | 4014 | 2007 | 53783 |
| Seq_03 | 4490 | 2245 | 53783 |
| Seq_04 | 6263 | 3132 | 29584 |
| Seq_05 | 4618 | 2309 | 21390 |
| Seq_06 | 4457 | 2229 | 22022 |
| Seq_07 | 4783 | 2392 | 22022 |
| Seq_08 | 4864 | 2432 | 25711 |

### 사용자 직접 실행 (3 터미널)

#### Terminal 1 — Launch (시퀀스 선택)
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash

# Seq_01 ~ Seq_08 중 선택
ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_03
```

#### Terminal 2 — Bag Play (Terminal 1 의 시퀀스와 동일)
```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/asmr/Desktop/textSLAM_outdoor_datasets/A_Indoor/Seq_03_bag
```

#### Terminal 3 — RViz (선택)
```bash
source /opt/ros/humble/setup.bash
rviz2 -d /home/asmr/textratslam_ws/install/textslam_ros/share/textslam_ros/config/rviz/corridor_d435i.rviz
```

### 평가 기준 (사용자 직접 관찰)

1. **터미널 OCR 인식** (Terminal 1):
   - `OCR detected N text(s): "..."` 라인 (1초 throttle)
   - 평균 20+ texts/frame 기대 (간판/상호/표지)

2. **textslam_node 동작** (Terminal 1):
   - `Stats:` 라인 — state 진행 (1→2→3 진동), track/kfs/pub_vt/pub_odom 증가
   - abort/abnormal 0

3. **RatSLAM Experience Map GUI** (Irrlicht 윈도우):
   - 위상 지도 노드/엣지 생성
   - Pose cell activity bubble 이동

4. **RViz**:
   - textslam_node odometry trail (초록 화살표 trajectory)

5. **Loop closure 시도**:
   - `Loop closure detected` 라인 — 현재 single-frame fingerprint 한계로 0건 가능성

### 시퀀스별 추천 검증 순서

1. **Seq_01** (TextSLAM 저자 default reference) — base case
2. **Seq_03** (Phase 3-D-1-indoor sanity 우수) — OCR 풍부도 확인
3. **Seq_05, Seq_06** (짧은 trajectory) — 빠른 검증
4. **Seq_04** (가장 큰 시퀀스 6263 frames) — stress test

### Paper 1 의 Results 섹션을 위한 사진/녹화 권장
- Experience Map 의 완료 시점 (Irrlicht 윈도우)
- Pose Cell Network 의 활동 패턴
- RViz trajectory

---

## 9. Phase 3-D-2-indoor-A-FIX-3 — 종합 정정 + 5 시도 매트릭스

### 9-1. 정정 적용 (본 Phase)

| 영역 | 정정 |
|---|---|
| **신규 노드** | `frame_id_republisher_node.py` — `/ExperienceMap/RobotPose` 와 `/ExperienceMap/MapMarker` 의 frame_id="" 를 "odom" 으로 채워 `*_fixed` 로 republish |
| **launch** | `textslam_aindoor_full.launch.py` 에 frame_id_republisher Node 추가 |
| **bridge robustness** | `textslam_node.cpp publishOdometry` 에 outlier rejection (jump_speed > max_reasonable_speed_) 추가. 최종 threshold = 50 m/s (관대) |
| **rviz** | `aindoor.rviz` 의 MapMarker / RobotPose topic 을 `*_fixed` 로 정정 |
| **알고리즘 핵심** | sync / vt_id 매핑 / fingerprint / per-frame republish: **0 수정** |

### 9-2. 5 시도 매트릭스 결과 (Seq_03, 82.8s bag)

| 시도 | bag rate | sync_slop | fps | track | LOST% | pub_vt | kfs | outlier | Success |
|------|---------|-----------|-----|-------|-------|--------|-----|---------|---------|
| (a) | 1.0 | 1.0 | 30 | 172 | 94.2% | 5 | 12 | 5 | ❌ |
| (b) | 0.5 | 1.0 | 30 | 365 | 98.6% | 3 | 26 | 2 | ❌ |
| (c) | 1.0 | 0.3 | 30 | 149 | 94.0% | 8 | 12 | 1 | ❌ |
| (d) | 1.0 | 0.3 | 60 | 170 | 91.2% | 4 | 7 | 8 | ❌ |
| (e) | 1.0 | 0.3 | 30 (outlier=50m/s) | 159 | 95.0% | 8 | 11 | 0 | ❌ |

Success criteria (LOST<50% & pub_vt>60) **모든 시도 미달**.

### 9-3. 사용자 직접 실행 (최선 조합 = 시도 (e))

Terminal 1 (launch + frame_id_republisher 포함):
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash
ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_03
```

Terminal 2 (bag play):
```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/asmr/Desktop/textSLAM_outdoor_datasets/A_Indoor/Seq_03_bag --rate 1.0
```

Terminal 3 (RViz):
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash
rviz2 -d /home/asmr/textratslam_ws/install/textslam_ros/share/textslam_ros/config/rviz/aindoor.rviz
```

### 9-4. 평가 기준 + 본 Phase 의 *진실*

- ✅ frame_id_republisher → MapMarker_fixed / RobotPose_fixed 발행 정상 (RViz drop 해결)
- ✅ Pose Cell Network 활동
- ✅ RViz Camera display
- ⚠️ Experience Map trajectory: 노드 수 5-17 개 (Success 목표 30+ 미달)
- ⚠️ TextSLAM tracking LOST 91-99% — *AIndoorLoop + TextSLAM 알고리즘 본질적 한계* (Ceres SuiteSparseQR 반복 실패)
- ⚠️ 경로의 *전체적인 틀* — 5-17 node 로는 *paper figure 가능* 수준 미달

### 9-5. Paper 1 의 *honest limitation* 명시 권장

본 통합의 TextSLAM 단일 카메라 SLAM 의 본질적 한계:
- AIndoorLoop 의 빠른 motion + 다양한 light condition 에서 Ceres SuiteSparseQR 가 `R = nullptr` 빈번 발생 → tracking LOST 91-99%
- Bridge 영역 (outlier rejection, sync_slop, bag rate, fps) 정정으로는 5-15% 개선 한계
- **알고리즘 영역 (TextSLAM tracking robustness) 개선은 향후 작업**


## 13. Phase 9-RATE-FIX 단계 1 — bag rate 0.1 시도 사실

### 본 연구 정합 architecture (사용자 명시 절대 기준)

```
/home/asmr/Desktop/textSLAM_outdoor_datasets/A_Indoor 데이터셋
        ↓
paddleocr (텍스트 검출) — bag 의 사전 녹화 detection 사용
        ↓
TextSLAM → odom + view_template 생성
        ↓
OpenRatSLAM2 (odom + view_template 사용 노드 외 나머지)
  ├─ ratslam_pc (Pose Cell Network)
  └─ ratslam_em (Experience Map)
        ↓
SLAM 결과
```

### 적용 정정 (누적, 본 Phase 추가 0)
- Phase 4-VT: publishViewTemplateIfKeyframe caller side last_kf_count_ 조건부
- Phase 5-FP: fuzzy_threshold 0.3
- Phase 6: textslam_node pose magnitude check (th=500 m)
- Phase 7-RESUME: TextSLAM optimizer.cc Covariance::Options DENSE_SVD
- Phase 9: **bag play --rate parameter 만** (코드 0건)

### 단계 1 결과 (rate 0.1, ~14분)
- img_cb: 249 / bag 2245 = **Drop 88.9% ❌**
- Last pose: 462.96 m ❌
- kfs: 14 ✅, vt_id unique: 2 ✅
- **fp_match: 3 ✅** (Loop closure 검출!)
- MapMarker: 42, MapMarker_fixed: 84
- SuiteSparseQR R=nullptr: 0 ✅
- track is lost: 173 ❌

→ **시나리오 (C) FAIL** (3/6 passed). 본 Phase 종료.

### 시각 평가 (사용자 직접)

Terminal 1 (launch):
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash
ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_03
```

Terminal 2 (bag play, rate 0.1 시도):
```bash
source /opt/ros/humble/setup.bash
ros2 bag play /home/asmr/Desktop/textSLAM_outdoor_datasets/A_Indoor/Seq_03_bag --rate 0.1
```

Terminal 3 (RViz):
```bash
source /opt/ros/humble/setup.bash
source /home/asmr/rolling_ws_1/install/setup.bash
source /home/asmr/textratslam_ws/install/setup.bash
rviz2 -d /home/asmr/textratslam_ws/install/textslam_ros/share/textslam_ros/config/rviz/aindoor.rviz
```

### 단계 1 미달 원인 분석
- bag rate 0.1 (10배 느림) 으로는 textslam_node 처리 속도 정합 부족
- 처리 시간 dur 600-2000ms = 매 frame 0.6-2초 처리
- bag rate 0.1 = bag image 3 fps 정도 들어옴 → 여전히 backlog → drop 88.9%
- bag rate 더 줄임 (0.05 등) 권장, 단 본 Phase 시나리오 (C) 로 자동 진입 0건

### 다음 단계 옵션 (사용자 결정 대기)
- (a) bag rate 0.05 시도 (rate 더 줄임, ~30분 예상)
- (b) bag rate 0.02 시도 (rate 더 줄임, ~70분 예상)
- (c) textslam_node 의 queue size 늘림 (현재 30 → 100+)
- (d) 다른 방향
