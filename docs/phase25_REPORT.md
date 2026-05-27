# Phase 25-FIX-FRAME 보고서 (Seq_06)

날짜: 2026-05-27
영역: textratslam_ws / textslam_node.cpp (단일 파일 정정)
사전 결정 stop 조건: SUCCESS → 8 시퀀스, **PARTIAL → Phase 26-SCALE-FINE 1회 한도**, FAIL → P22 baseline

---

## 1. 가설 (Hypothesis)

Phase 24-DIAG 결과로부터 도출된 단일 근본 원인:
- 입력 `linear.x` 는 OpenCV 카메라 frame의 X (right) 축이지만, OpenRatSLAM2의 `main_pc::on_odo` 는 ROS robot frame의 X (forward) 축으로 가정.
- 입력 `angular.z` 는 OpenCV 카메라 frame의 Z (forward) 축이지만, ratslam yaw 는 ROS Z (up) 축 회전을 가정.
- → vrot 총 +615° 입력 대비 RobotPose 총 +19° 만 발현 (1/32 손실).

가설: OpenCV 카메라 → ROS robot frame 변환만 정정하면 vrot/vtrans 가 PoseCellNetwork 의 θ/x 격자에 올바르게 적분되어 곡선 trajectory 발현.

## 2. 정정 영역 (Code change)

파일: `textslam_node.cpp` (lines 604-624)
함수: odom publish 직전 (vtrans/vrot 계산)

```cpp
// === Phase 25-FIX-FRAME BEGIN ===
// OpenCV camera (X right, Y down, Z forward) → ROS robot (X forward, Z up yaw)
//   → delta_body.z() = camera forward (= ROS X forward 정합)
//   → -aa.axis().y() = camera Y down 축 회전 (= ROS Z up yaw, sign 반전)
double vtrans = delta_body.z() / dt;                 // OpenCV Z = forward (= ROS X)
double yaw_delta = -aa.angle() * aa.axis().y();      // OpenCV Y down → ROS Z up yaw
double vrot = yaw_delta / dt;
odom.twist.twist.linear.x = vtrans;
odom.twist.twist.angular.z = vrot;
// === Phase 25-FIX-FRAME END ===
```

P22 영역과의 단일 차이:
- P22: `vtrans = delta_body.x() / dt`, `vrot = aa.angle() * aa.axis().z() / dt`
- P25: `vtrans = delta_body.z() / dt`, `vrot = -aa.angle() * aa.axis().y() / dt`

이외 변경 없음 (Phase 20 relative_rad, Phase 22 sim3 guard, Phase 23 revert 모두 유지).

## 3. 실행 (Execution)

- 빌드: `colcon build --packages-select textslam_ros` (textratslam_ws만, 다른 ws 영향 없음)
- 환경: rolling_ws_1 + textratslam_ws 동일 셸 source (rtabmap_ws 금지 영역 미접촉)
- bag play: rate=0.05 (baseline 동결)
- 데이터: Seq_06 AIndoorLoop

## 4. 실측 결과 (Measurement)

### 4-1. 생존 / Tracking

| 항목 | 값 |
|---|---|
| alive | ✅ |
| crash count | 0 ✅ |
| Tracking state | 2 (OK) |
| Frame 처리 | 4403 / 4457 (98.8%) |
| Track loss | 0 |

### 4-2. /odom (TextSLAM → RatSLAM)

- 메시지 수: **4341**
- ATE Sim3 RMSE (vs GT): **0.067 m** (P22: 0.160 m, **58% 개선**)

### 4-3. /ExperienceMap/RobotPose

- 메시지 수: **337**
- X range: **4.916 m** (GT 3.15, Δ = 1.77 m ✅ < 2.0)
- Y range: **8.680 m** (GT 2.55, Δ = 6.13 m ❌ > 2.0)
- X/Y 비율: **0.566** (GT 1.235, 0.5 ~ 2.0 영역 ✅)
- Loop ratio (end/start 거리 / total): 0.511
- Total distance: 18.75 m
- **Total yaw change: -259.9°** (P22 +19°, **13× 개선** ✅)
- Yaw range (max-min): 266.5°

## 5. 4 영역 자동 판정

| 영역 | 기준 | 값 | 통과 |
|---|---|---|---|
| 1. crash | 0 | 0 | ✅ |
| 2. X/Y 비율 | 0.5 ~ 2.0 | 0.566 | ✅ |
| 3. yaw_meaningful | total > 90° | 259.9° | ✅ |
| 4. range 정합 | X,Y Δ < 2.0 m | X Δ 1.77, Y Δ 6.13 | ❌ (Y만 실패) |

**3/4 통과 → 결정: PARTIAL**

## 6. 사전 결정 stop 매핑

Phase 25 prompt 명시:
> PARTIAL (곡선 다만 영역 GT 와 다름, X/Y 0.5~2.0 다만 영역 큼) → 1차 scale 조정 1번 시도 (Phase 26-SCALE-FINE), 그 결과로 8 시퀀스 또는 P22 baseline

→ **다음 Phase 26-SCALE-FINE: 1회 시도 한도** (사용자 응답 대기, 자동 진행 금지)

## 7. P17 → P22 → P25 진화표

| Phase | crash | X/Y | Yaw total | 의미 |
|---|---|---|---|---|
| P17 fullgt | 0 | 0.040 | ~0° | 직선 (yaw 미발현) |
| P20 relrad | 31% crash | 1.75 | n/a | Eigen empty matrix 사고 |
| P22 sim3+frame | 0 ✅ | 0.171 | +19° | 안정 직선 |
| P23 ×1.8073 | 0 | 0.081 | n/a | 잘못된 방향 (revert) |
| **P25 frame-fix** | **0 ✅** | **0.566** | **−259.9°** | **곡선 ✅ + Y range 큼** |

## 8. 가설 검증 (Hypothesis status)

**Frame convention 가설 CONFIRMED.**
- 단일 영역 정정 (vtrans 축 X→Z, vrot 축 Z→−Y) 만으로:
  - yaw 19° → 259.9° (13× 발현)
  - X/Y 0.171 → 0.566 (직선 → 곡선)
  - Odom ATE 0.160m → 0.067m (58% 개선)
- 25 phase 중 첫 trajectory shape breakthrough.

## 9. 남은 문제 (PARTIAL 원인)

- Y range 8.68 m (GT 2.55 m 의 3.4×).
- X range 정합 (Δ 1.77 m) 인데 Y만 큼 → **vrot 자체 scale 또는 yaw 누적 방향 영역** 가능성.
- 단순 PoseCell θ 격자 wrap 효과로 Y가 더 길게 발현된 영역으로 추측 (검증은 Phase 26 영역).

## 10. 보호 영역 검증

| 항목 | 결과 |
|---|---|
| aindoor_ratslam.yaml md5 | `1bfd3025346c16f3f18c1d952e38a48a` ✅ (frozen) |
| OpenRatSLAM2 src mtime | Apr 8 (변경 0) ✅ |
| paddleocr_ros 변경 | 0 ✅ |
| Phase 20 relative_rad 영역 | line 737-756 보존 ✅ |
| Phase 23 ×1.8073 코드 | 제거 (revert 코멘트만) ✅ |
| Phase 25 fix 영역 | line 604-624 적용 ✅ |
| TextSLAM lib 정정 | P7+13+22 만 (이외 0) ✅ |
| rtabmap_ws source 영역 | 미접촉 (rolling_ws_1 cross-source 금지 영역 준수) ✅ |

## 11. 산출물

```
/home/asmr/Desktop/textratslam2/data/phase25_fixframe_seq06/
├── decision.txt              (PARTIAL 영역 결정)
├── robotpose.tum             (337 poses)
├── robotpose_ts_aligned.tum  (timestamp aligned)
├── odom.tum                  (4341 odom)
├── launch.log                (textslam + ratslam)
├── bag_play.log              (rate=0.05)
├── record.log                (rosbag record)
├── gt_comparison.png/pdf     (2×3 panel, P17/P22/P25 진화)
└── REPORT.md                 (본 문서)

/home/asmr/Desktop/textratslam2/data/recorded_bags/
└── phase25_fixframe_seq06_recorded_bag/
```

## 12. 다음 Phase 영역 (사전 결정, 사용자 응답 대기)

**Phase 26-SCALE-FINE (1회 시도 한도)**
- 목적: Y range 8.68 m → 2.55 m (3.4× 축소)
- 영역 가설: vrot scale 또는 yaw 누적 방향 영역
- 시도 영역 후보 (택 1, 사용자 결정):
  - (가) vrot × (1/3.4) ≈ 0.294 (Y 축소 목적)
  - (나) vrot × (2.55/8.68) = 0.294 (수학 동일)
  - (다) yaw_delta sign 검토 (현재 −aa.axis().y(), +로 시도)
- 결과 분기 (PARTIAL 시 추가 시도 X, 사전 결정 fix):
  - SUCCESS → 8 시퀀스 확장
  - 그 외 → P22 baseline 영역 (paper main)

**자동 다음 Phase 진행 절대 금지. 사용자 응답 대기.**

## 13. 결론 (직접 답변)

질문: "현재 진행 프로젝트 GT값과 비슷하게 성공시킬 수 있어? 아니면 불가능해?"

**답: 가능성 영역 진입.**
- 25 phase 동안 trajectory shape 영역에서 첫 의미있는 breakthrough.
- Frame convention 가설이 단일 영역 정정으로 yaw 13× 발현 확인.
- X 정합 ✅, X/Y 비율 GT 영역 ✅, yaw curve ✅ 도달.
- Y range 만 3.4× 큼 → 1회 추가 scale 조정 영역 (Phase 26).
- Phase 26 결과로 영역 결정:
  - SUCCESS → 8 시퀀스 확장 후 paper 영역
  - 그 외 → P22 stable baseline 으로 paper 영역 (PoseCell 입력 frame 이슈 분석 논문)

**불가능하지 않음. 1회 추가 시도 후 결정.**
