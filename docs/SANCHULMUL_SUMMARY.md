# textratslam2 산출물 종합 정리

작성: 2026-05-28
대상: Phase 13 ~ Phase 27 의 모든 결과 디렉토리 + recorded bag
위치: `/home/asmr/Desktop/textratslam2/data/`

---

## 1. 한 줄 요약

15 개 phase 중 **trajectory shape 측면에서 의미 있는 결과는 P25 (PARTIAL)** 하나뿐. 나머지는 직선/실패/진단용. P27 (1.0) 은 trajectory 폭주 + crash 로 가설(pc_vt_inject_energy 증가) 폐기됨.

---

## 2. 전체 Phase 결과 표

| Phase | 종류 | 결과 | crash | RobotPose | X range | Y range | X/Y | Yaw total | 의미 |
|---|---|---|---|---|---|---|---|---|---|
| P13 | 초기 측정 | (legacy) | - | - | - | - | - | - | 초기 시도 |
| P14 | 데이터셋 평가 | (eval only) | - | - | - | - | - | - | 평가 자료 |
| P15 | fixloop | 직선 | 0 | - | - | - | 작음 | ≈0 | 직선 (yaw 미발현) |
| P16 | fixloop2 | 직선 | 0 | - | - | - | 작음 | ≈0 | 직선 (yaw 미발현) |
| P17 | fullgt baseline | 직선 | 0 | 2068 | - | - | 0.040 | ≈0° | baseline 직선 |
| P18 | diagrot | (진단) | - | - | - | - | - | - | 회전 진단 |
| P19 | fixvtrans | 실패 | 31% | - | - | - | - | - | Eigen empty matrix crash |
| P20 | relrad 정정 | 실패 | 31% | 238 (부분) | - | - | 1.75 | - | crash 발생, 일부 데이터 |
| P21 | diagcrash | (진단) | - | - | - | - | - | - | crash 원인 분석 |
| P22 | sim3+frame | **안정 baseline** | 0 | 863 | - | - | 0.171 | +19° | 안정 직선, paper baseline 후보 |
| P23 | inputformat ×1.8073 | 잘못된 방향 | 0 | 1622 | - | - | 0.081 | - | scale UP 했더니 더 직선 (revert) |
| P24 | diagmech | (진단) | - | - | - | - | - | - | 핵심 진단: linear.x 만, Y/Z=0, yaw 1/32 손실 |
| **P25** | **fixframe (breakthrough)** | **PARTIAL** | **0** | **337** | **4.92m** | **8.68m** | **0.566** | **-260°** | **최초 곡선 발현, frame fix 가설 확정** |
| P26 | diagvt (진단만) | (정정 0건) | - | - | - | - | - | - | vt 매치 활발, graph correction 약함 진단 |
| P27 | vtinject 1.0 시도 | **FAIL** | 부분 crash | 153 | 23.8m ❌ | 8.4m ❌ | 2.836 ❌ | -88° ❌ | trajectory 폭주, 가설 폐기 |

---

## 3. 의미 있는 baseline 3 개

### 🥇 P25 — 25 phase 중 유일한 곡선 trajectory
- 위치: `phase25_fixframe_seq06/`
- 핵심: OpenCV camera frame → ROS robot frame 변환 (`vtrans = delta_body.z`, `vrot = -aa.axis().y()`)
- 산출물: `decision.txt`, `REPORT.md`, `gt_comparison.png`, `robotpose.tum`, `odom.tum`
- bag: `recorded_bags/phase25_fixframe_seq06_recorded_bag/` (9.3 MiB)
- **현재 코드 상태**: textslam_node.cpp 에 P20+P25 정정 적용됨, yaml 0.5

### 🥈 P22 — 안정 직선 baseline (비교용)
- 위치: `phase22_sim3frame_seq06/`
- 핵심: Sim3Solver 에 empty matrix guard 추가 (crash 해결)
- 의미: trajectory shape 는 직선이지만 25 phase 중 처음으로 crash 0
- bag: `recorded_bags/phase22_sim3frame_seq06_recorded_bag/` (35 MiB)

### 🥉 P26 — 진단 보고서
- 위치: `phase26_diagvt_seq06/`
- 핵심: view_template 분석 (fp_match=287, vt 매치 활발, graph correction 약함)
- 산출물: `REPORT.md` (13 섹션), `vt_timeline/`, `vt_revisit/`, `code_verbatim/`
- 의미: 정정 0건 진단 자료, 다음 단계 결정 근거

---

## 4. 폐기/보존 추천

### 폐기해도 무방 (paper 영역에 안 쓰일 가능성 큼)
| Phase | 이유 | 디스크 절약 |
|---|---|---|
| P13 (legacy) | 초기 시도, P17 이후 의미 없음 | 미미 |
| P14 (eval) | 평가 자료, P22 이후 무관 | 미미 |
| P15, P16 | 직선 결과, P17 보다 약함 | 17 MiB (bag) |
| P19 | crash 31%, P22 가 해결 | 9 MiB |
| P20 | crash 31%, P22 가 해결 | 4 MiB |
| P23 | 잘못된 방향 (revert) | **92 MiB** |
| P27 (1.0) | trajectory 폭주, 가설 폐기 | 2.5 MiB |

**총 절약 가능: 약 125 MiB**

### 반드시 보존
| Phase | 이유 |
|---|---|
| P17 | 초기 baseline (직선, paper 비교 영역) |
| P18, P21, P24, P26 | 진단 자료 (paper 분석 영역 가능) |
| **P22** | 안정 baseline, paper main 후보 |
| **P25** | breakthrough (paper main 후보) |

### 입력 bag (절대 보존)
- `recorded_bags/seq06_full_gt_bag/` — **3.9 GB**, AIndoorLoop Seq_06 원본

---

## 5. 현재 코드 / 설정 상태 (2026-05-28 기준)

| 파일 | 상태 |
|---|---|
| `textslam_node.cpp` | P20 (relative_rad) + P25 (frame fix) 정정 적용 |
| `aindoor_ratslam.yaml` | pc_vt_inject_energy = **0.5** (P25 baseline 복귀) |
| OpenRatSLAM2 src | 미수정 (Apr 8 mtime) |
| TextSLAM lib | P7+13+22 guard 만 적용 |
| paddleocr_ros | 미수정 (Apr 22 mtime) |

→ **현재 상태로 다시 실행하면 P25 결과 (PARTIAL) 재현 가능**.

---

## 6. 25 phase 동안 학습한 결정적 사실

1. **bridge 출력 (/odom) 은 GT 품질** — Odom ATE 0.067m (P25). 문제는 OpenRatSLAM2 내부.
2. **Frame convention 가설 CONFIRMED** — vtrans/vrot 축 정정만으로 yaw 19° → 260° (13× 발현).
3. **vt 매치 자체는 충분히 작동** — fp_match 287, 재방문 전환 27%, 시작점 회귀 5%.
4. **PoseCell → ExperienceMap 의 graph correction 효과가 약함** — Y range 가 GT 의 3.4× 부풀려짐.
5. **pc_vt_inject_energy 증가 (0.5 → 1.0) 는 잘못된 방향** — trajectory X 폭주 + crash. 가설 폐기.

---

## 7. 다음 단계 후보 (사용자 결정)

### (가) P25 baseline 으로 paper 작성 시작
- 현재 코드 상태가 그대로 P25 재현 가능
- paper main = P25, baseline 비교 = P17 / P22
- 한계 명시: Y range 3.4× 부풀림, 곡선 발현 첫 사례

### (나) 다른 parameter 시도 (P27 이후 후보)
- `exp_delta_pc_threshold`: 0.5 → 0.25 (노드 간격 좁힘, graph 밀도 증가)
- `pc_dim_xy`: 20 → 40 (활성영역 2.0m → 4.0m, wrap 효과 감소)
- `pc_cell_x_size`: 0.10 → 0.20 (격자 크기 증가)
- 위험: P27 처럼 또 crash + 폭주 가능성

### (다) 다른 Seq 측정 (P25 코드 그대로)
- Seq_01 ~ Seq_08 중 다른 sequence 에서 P25 결과 일반화 검증
- launch 명령: `ros2 launch textslam_ros textslam_aindoor_full.launch.py seq:=Seq_XX`

---

## 8. 파일 트리 (요약)

```
/home/asmr/Desktop/textratslam2/data/
├── SANCHULMUL_SUMMARY.md         ← 본 문서
├── legacy_phase9_10_12/          ← 폐기 후보
├── phase13_results/              ← 폐기 후보
├── phase14_5_dataset/            ← 평가 자료
├── phase14_eval/                 ← 평가 자료
├── phase15_fixloop_seq06/        ← 폐기 후보
├── phase16_fixloop2_seq06/       ← 폐기 후보
├── phase17_fullgt_seq06/         ← 보존 (baseline)
├── phase18_diagrot_seq06/        ← 보존 (진단)
├── phase19_fixvtrans_seq06/      ← 폐기 후보
├── phase20_relrad_seq06/         ← 폐기 후보
├── phase21_diagcrash/            ← 보존 (진단)
├── phase22_sim3frame_seq06/      ← 🥈 보존 (안정 baseline)
├── phase23_inputformat_seq06/    ← 폐기 후보
├── phase24_diagmech/             ← 보존 (진단)
├── phase25_fixframe_seq06/       ← 🥇 보존 (breakthrough)
├── phase26_diagvt_seq06/         ← 🥉 보존 (진단 보고서)
├── phase27_vtinject_1p0_seq06/   ← 폐기 후보 (가설 폐기)
└── recorded_bags/
    ├── seq06_full_gt_bag/        ← 입력 (3.9 GB, 절대 보존)
    └── (phase별 bag 11 개)
```
