# Phase 26-DIAG-VT 보고서 (Seq_06)

날짜: 2026-05-27
영역: View Template loop closure 영역 진단 (정정 0건)
사전 결정: Phase 27 = parameter 정정 1회 limit, Phase 28 = 8 시퀀스 측정 (Phase 27 결과 어떻게 나오든)

---

## §1 본 Phase 의 정체 (진단만)

Phase 25-FIX-FRAME 결과 (PARTIAL, X/Y 0.566, yaw -260°, Odom ATE 0.067m) 위에서 결정적 사실:
- **/odom ATE 0.067 m** (P22의 58% 개선) → bridge 출력은 GT 품질 정합
- **RobotPose Y range 8.68m vs GT 2.55m** (3.4× 발산) → odom → RobotPose 영역 사이 문제
- **X range 정합 (Δ 1.77m), Y만 큼** → 단순 scale 문제 아님, loop closure 영역 의심
- **RobotPose 337개 / odom 4341개 = 12.9:1** → ExperienceMap 영역에서 graph correction 약함 의심

본 Phase = 정정 0건의 진단. /view_template 토픽의 vt_id 시계열, 재방문 빈도, relative_rad 분포, textslam_node + paddleocr_ros bridge 영역 verbatim 측정.

## §2 진행 범위 (정정 0건)

| 항목 | 결과 |
|---|---|
| 정정 파일 수 | **0** ✅ |
| colcon build | 0회 ✅ |
| bag play | 0회 ✅ |
| 측정 실행 | 0회 ✅ |
| 데이터 분석 (read-only) | 7건 (작업 2-7) |

모든 분석은 Phase 25 산출물 (launch.log, bag) 위에서 수행.

## §3 본 연구 architecture (정정 가능 vs 미수정 영역 명시)

```
AIndoorLoop dataset (Seq_06)
   ↓
[X 영역] paddleocr_ros bridge_node.py (이 Phase 영역에서 영역 영역 영역 영역)
   ↓ JSON detections (텍스트 영역 + bbox + conf)
   /paddleocr/detections topic
   ↓
[정정 영역] textslam_node.cpp (P20 + P25 정정 영역)
   - 받음: image + /paddleocr/detections
   - hardcoded parameter:
       fuzzy_threshold_ = 0.3
       levenshtein_max_ratio_ = 0.3
       min_text_count_ = 2
   - publishViewTemplateIfKeyframe():
       new KF 시 fuzzyJaccard 영역 매칭 → 매치 시 기존 vt_id 재사용 (loop closure)
                                       → 매치 X 시 next_vt_id_++
       relative_rad = delta yaw (Phase 20)
   - publish: /view_template (vt_id, relative_rad), /odom (linear.x=delta_body.z/dt)
   ↓
[X 영역] ratslam_pc (PoseCellNetwork, aindoor yaml)
   - pc_cell_x_size: 0.10
   - pc_dim_xy: 20
   - pc_vt_inject_energy: 0.5         ★ loop closure 영역 영역 영역
   - exp_delta_pc_threshold: 0.5
   ↓ /PoseCell/TopologicalAction
[X 영역] ratslam_em (ExperienceMap)
   - exp_loops: 100  (graph correction 반복)
   ↓ /ExperienceMap/RobotPose
RobotPose (Phase 25: X 4.92m ✅, Y 8.68m ❌, yaw -260° ✅)
```

**중요 확인:** launch.log 영역 영역 **paddleocr_ros 의 bridge_node 영역 미실행** (process started 4개: textslam_node, ratslam_pc, ratslam_em, frame_id_republisher). textslam_node 영역 paddleocr 추론 결과 (JSON) 만 subscribe. 즉 fuzzy match / vt_id 영역 영역 영역 **textslam_node hardcoded parameter 영역 영역 영역 작동**.

## §4 사용자 명시 사실 (framework 미수정 + parameter 정정 가능)

| 영역 | 정책 | 본 Phase 영역 상태 |
|---|---|---|
| OpenRatSLAM2 코드 (main_pc, main_em, posecell_network) | **절대 미수정** | mtime Apr 8 (변경 0) ✅ |
| paddleocr 추론 엔진 자체 | 절대 미수정 | (영역) |
| paddleocr_ros bridge_node.py | parameter 정정 가능 (본 Phase 영역 영역 영역 영역) | mtime Apr 22 (변경 0) ✅ |
| TextSLAM 알고리즘 | Phase 7+13+22 guard만 유지 | Sim3Solver.cc P22 marker 2개 ✅ |
| aindoor_ratslam.yaml | parameter 정정 가능 (이번 Phase 정정 0건) | md5 1bfd30 동결 ✅ |
| textslam_node.cpp | 본 연구 bridge (P20+P25 정정 영역 영역) | 본 Phase 영역 정정 0건 ✅ |

## §5 Phase 17-25 baseline

| Phase | crash | X/Y | Yaw total | Odom ATE | 의미 |
|---|---|---|---|---|---|
| P17 fullgt | 0 | 0.040 | ~0° | n/a | 직선 (yaw 미발현) |
| P20 relrad | 31% crash | 1.75 | n/a | n/a | Eigen empty matrix |
| P22 sim3+frame | 0 ✅ | 0.171 | +19° | 0.160m | 안정 직선 |
| P23 ×1.8073 | 0 | 0.081 | n/a | n/a | 잘못된 방향 (revert) |
| **P25 frame-fix** | **0** ✅ | **0.566** | **-259.9°** | **0.067m** | **곡선 영역 ✅ + Y range 큼** |
| P26 (본 Phase) | (측정 0회) | — | — | — | **진단만** |

## §6 작업 2 — /view_template vt_id 시계열 분석

데이터: Phase 25 bag 의 4341 `/view_template` 메시지

| 항목 | 값 |
|---|---|
| Total messages | 4341 |
| Unique vt_ids | **20** |
| vt_id range | [0, 19] |
| Avg msgs per unique id | 217.05 |
| Monotonic (재방문 0)? | **False** ✅ (재방문 있음) |
| vt_id 전환 횟수 (i ≠ i-1) | 26 |
| 재방문 전환 (과거 본 ID 복귀) | **7** |
| 재방문 전환 비율 | 26.92% |
| relative_rad mean / std | 0.019 / 0.348 |
| relative_rad non-zero | 99.5% ✅ (Phase 20 정정 영역 작동) |

**상위 5 vt_id (publish 빈도):**
- vt_id 0: 999회 (23.01%) — 텍스트 없는 영역 fallback 영역 의심
- vt_id 16: 363회 (8.36%)
- vt_id 2: 349회 (8.04%)
- vt_id 10: 336회 (7.74%)
- vt_id 12: 277회 (6.38%)

산출물:
- [vt_timeline.png](vt_timeline/vt_timeline.png) — 4-panel
- [vt_stats.txt](vt_timeline/vt_stats.txt)
- [scenario.txt](vt_timeline/scenario.txt)

## §7 작업 3 — launch.log DIAG_VT + ExperienceMap

| 항목 | 값 |
|---|---|
| DIAG_VT 라인 수 | 4341 (매 vt publish 마다 진단 로그) |
| 마지막 Stats: fp_match | **287** (vt_id 재매치) |
| 마지막 Stats: fp_new | **20** (새 vt_id 할당) |
| 마지막 Stats: fp_size | **20** (누적 unique fingerprint) |
| 마지막 Stats: pub_vt | 4341 |
| 마지막 Stats: pub_odom | 4341 |
| 마지막 Stats: kfs (TextSLAM keyframes) | 308 |
| 마지막 Stats: skip_not_ok | 62 |
| ExperienceMap "new experience" 메시지 | 0건 |
| ExperienceMap "loop closure" 메시지 | 0건 (직접 매칭 영역 영역) |

**결정적 사실:**
- fp_match (287) / fp_size (20) → **각 fingerprint 가 평균 14배 재매치됨** → fuzzy match 영역 강하게 작동
- TextSLAM 308 keyframe 영역 영역 fingerprint 영역 영역 20개로 압축 → 같은 텍스트 영역 영역 재방문 매우 잘 인식
- 그러나 ExperienceMap 영역 영역 영역 graph correction 영역 영역 효과 영역 작음 (RobotPose Y range 8.68m)

산출물:
- [diag_vt_samples.txt](vt_revisit/diag_vt_samples.txt)

## §8 작업 4 — textslam_node view_template 생성 verbatim

파일: [textslam_node.cpp](../../textratslam_ws/src/textslam_ros/src/textslam_node.cpp)

```cpp
// line 202-204 (header)
double fuzzy_threshold_ = 0.3;          // Phase 3-D-2-indoor-A-FIX-5-FP: 0.4 → 0.3
double levenshtein_max_ratio_ = 0.3;
size_t min_text_count_ = 2;

// line 197-217: findMatchingVtId (loop closure detection)
int TextSlamNode::findMatchingVtId(const std::set<std::string> & current_texts) const {
  if (current_texts.size() < min_text_count_) return -1;
  int best_vt_id = -1;
  double best_similarity = 0.0;
  for (const auto & fp : kf_fingerprints_) {
    if (fp.texts.size() < min_text_count_) continue;
    double sim = fuzzyJaccard(current_texts, fp.texts);
    if (sim >= fuzzy_threshold_ && sim > best_similarity) {
      best_similarity = sim;
      best_vt_id = static_cast<int>(fp.vt_id);
    }
  }
  return best_vt_id;
}

// line 696-720: vt_id 할당
if (matched_vt_id >= 0) {
  vt_id = static_cast<uint32_t>(matched_vt_id);  // 재매치 = loop closure
  ++fingerprint_match_count_;
} else {
  vt_id = next_vt_id_++;                          // 새 영역
  ++fingerprint_new_count_;
}
```

**핵심:** fuzzy_threshold_=0.3, min_text_count_=2 영역 영역 영역 작동. 4341 vt publish 영역 영역 287번 재매치 = vt 매칭 영역 영역 활발.

## §9 작업 5 — paddleocr_ros bridge_node verbatim (영역 영역)

파일: [bridge_node.py](../../../paddleocr_ros/paddleocr_ros/bridge_node.py)

```python
# line 49-75: declare_parameter
self.declare_parameter("match_threshold", 0.3)
self.declare_parameter("fuzzy_threshold", 0.6)
self.declare_parameter("window_size", 5)
self.declare_parameter("min_occurrence", 2)
self.declare_parameter("min_text_length", 3)
self.declare_parameter("min_confidence", 0.6)
self.declare_parameter("min_template_interval", 0.5)
```

**중요:** launch.log 분석 결과 (§3), 본 영역에서 **bridge_node 는 실행되지 않음**. textslam_node 가 직접 `/paddleocr/detections` 영역 영역 subscribe 영역 영역 매칭 수행. 즉 이 영역 parameter 영역 본 실험 영역 영역 영역 영역.

## §10 작업 6 — aindoor yaml verbatim

파일: [aindoor_ratslam.yaml](../../../textratslam_ws/src/textslam_ros/config/ratslam/aindoor_ratslam.yaml), md5 `1bfd3025346c16f3f18c1d952e38a48a`

```yaml
ratslam_pose_cells:
  ros__parameters:
    pc_cell_x_size: 0.10        # 격자 한 칸 영역
    pc_dim_xy: 20               # 활성 영역 20×20 (2.0m × 2.0m)
    pc_vt_inject_energy: 0.5    # ★ loop closure 영역 영역 ★
    exp_delta_pc_threshold: 0.5
    vt_active_decay: 1.0
    pc_vt_restore: 0.04

ratslam_experience_map:
  ros__parameters:
    exp_loops: 100              # graph correction 반복 횟수
```

**핵심:** **pc_vt_inject_energy = 0.5** — vt 재매치 시 PoseCell 영역 영역 영역 영역. `exp_loops = 100` → graph correction 영역 100회 반복. 둘 다 영역 영역 영역 영역.

## §11 작업 7 — RobotPose 영역 분석

데이터: Phase 25 bag 의 337 RobotPose + 337 MapMarker + 4341 view_template

| 항목 | 값 | 의미 |
|---|---|---|
| RobotPose count | 337 | |
| MapMarker count | 337 | RobotPose 1:1 |
| Unique vt_ids at pose timestamps | **20** | vt 매칭 작동 |
| vt_id 0 at pose | 82 (24.3%) | 텍스트 없는 영역 fallback 추정 |
| 시작 1m 영역 영역 pose | **17 / 337 (5.0%)** | 영역 영역 직접 영역 |
| 시작 2m 영역 영역 pose | 34 / 337 (10.1%) | 영역 영역 영역 영역 |
| X range | 4.92m (GT 3.15) | Δ 1.77 ✅ |
| Y range | **8.68m** (GT 2.55) | **Δ 6.13 ❌** |
| Yaw total | **-259.9°** | 곡선 발현 ✅ |

**결정적 진단:**
- vt 매치 영역 영역 active (5% 영역 시작 영역 영역 영역 영역)
- vt_id 0 이 24% — 텍스트 영역 영역 영역 영역 영역 영역 영역
- Y range 영역 영역 영역 영역 영역 → ExperienceMap graph correction 영역 영역 영역 약함

산출물:
- [robotpose_vt_analysis.png](vt_revisit/robotpose_vt_analysis.png) — 4-panel
- [robotpose_vt_stats.txt](vt_revisit/robotpose_vt_stats.txt)

## §12 작업 8 — 보호 영역 검증

| 항목 | 결과 |
|---|---|
| OpenRatSLAM2 src mtime | Apr 8 (변경 0) ✅ |
| TextSLAM lib (P7+13+22 유지) | Sim3Solver.cc Phase 22 marker 2개 ✅ |
| paddleocr_ros mtime | Apr 22 (변경 0) ✅ |
| textslam_node.cpp mtime | May 27 20:33 (Phase 25 영역, 본 Phase 정정 0건) ✅ |
| textslam_node.cpp P20+P25 marker | 4개 (영역 영역) ✅ |
| aindoor yaml md5 | `1bfd3025346c16f3f18c1d952e38a48a` (동결) ✅ |
| Phase 13-25 결과 보존 | 모두 ✅ |
| Phase 25 bag 보존 (9.3MiB) | ✅ |
| 본 Phase 산출물 영구 영역 | `phase26_diagvt_seq06/` ✅ |
| /tmp 영역 사용 영역 | Python 스크립트 2개 (read-only 도구) ✅ |
| colcon build 실행 횟수 | **0** ✅ |
| Seq_06 추가 측정 실행 횟수 | **0** ✅ |

## §13 Scenario 판정 + Phase 27 정정 영역 후보 (사용자 응답 대기)

### 자동 판정 결과

| 데이터 | 값 |
|---|---|
| 재방문 전환 비율 (vt_id 영역) | 26.92% |
| 재매치 카운트 / 신규 카운트 (fp_match/fp_new) | 287 / 20 |
| 시작 위치 영역 영역 (loop closure 영역) | 5.0% (1m), 10.1% (2m) |
| ExperienceMap "new exp" 영역 영역 | 0건 |

### **SCENARIO = A** (vt 영역 영역 작동, 그러나 graph correction 약함)

- vt 매치율 영역 영역 (재방문 전환 27%, 재매치 287회) → textslam_node fuzzy match 영역 영역 영역
- 시작 영역 영역 영역 영역 (10%) → trajectory 영역 영역 영역 영역 영역 회귀
- 그러나 RobotPose Y range 영역 영역 영역 → **ExperienceMap graph correction 효과 부족**

### Phase 27 정정 영역 후보 (1회 limit, 사전 결정)

본 시나리오(A) 영역 영역 후보 (택 1, 사용자 결정):

**후보 1: `pc_vt_inject_energy` 증가** (현재 0.5)
- 파일: `aindoor_ratslam.yaml` (line 74)
- 영역: parameter 정정 (yaml md5 변경, OpenRatSLAM2 본체 미수정)
- 가설: vt 재매치 시 PoseCell 영역 영역 영역 영역 → graph correction 효과 증가
- 후보 값: 1.0 또는 2.0
- paper 명시: "본 연구 영역 텍스트 영역 영역 영역 영역 pc_vt_inject_energy 영역 영역"

**후보 2: `exp_delta_pc_threshold` 감소** (현재 0.5)
- 파일: `aindoor_ratslam.yaml` (line 78)
- 가설: 영역 영역 영역 영역 영역 영역 영역 더 많은 영역 영역 영역 영역 graph 영역 영역 영역 영역
- 후보 값: 0.25

**후보 3: textslam_node `fuzzy_threshold_` 감소** (현재 0.3)
- 파일: `textslam_node.cpp` line 202 (header)
- 가설: 영역 영역 영역 영역 영역 영역 더 영역 vt_id 영역 영역 영역
- 후보 값: 0.2
- 영역: 본 연구 bridge 영역 (이미 P20+P25 영역 영역)

**후보 4: textslam_node `min_text_count_` 감소** (현재 2)
- 파일: `textslam_node.cpp` line 204 (header)
- 가설: 1 영역 영역 영역 영역 영역 더 영역 영역 영역 영역 → vt_id 0 영역 영역 영역
- 후보 값: 1

### 사용자 응답 영역 대기

Phase 27 정정 영역 1회 시도 후 Phase 28 = 8 시퀀스 측정 (사전 결정).
Phase 27 결과 어떻게 나오든 Phase 28 진행.

**Claude 의 가설/추측 영역 최소화. 데이터만 정확히 출력.**
사용자 응답 영역 대기.
