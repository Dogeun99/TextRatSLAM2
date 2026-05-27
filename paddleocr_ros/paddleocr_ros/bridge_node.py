#!/usr/bin/env python3
"""ROS2 bridge: PaddleOCR detections -> RatSLAM ViewTemplate.

이 노드는 paddleocr_ros와 OpenRatSLAM2를 연결하는 브릿지이다.
두 패키지는 독립적이며, ROS2 토픽으로만 통신한다.

------------------------------------------------------------
데이터 흐름 (disable_odom=true, 기본):

  /camera/image/compressed ---> [이 노드] ---> /view_template (매 프레임)
  /paddleocr/detections ------> [이 노드]      (내부 상태 갱신)

  main_vo가 /odom을 직접 발행하므로 이 노드는 odom을 건드리지 않음.
------------------------------------------------------------

장소 인식 방식:
  1) 텍스트 필터링: 빈 문자열, 짧은 텍스트, 저신뢰도, 번호판 패턴 제거
  2) 텍스트 정규화: strip + UPPER (대소문자 통일)
  3) 슬라이딩 윈도우: 최근 N프레임의 텍스트를 합집합으로 누적하여
     "장소 지문(place fingerprint)"을 생성. 단일 프레임의 OCR drift 흡수.
  4) Jaccard similarity로 기존 template과 비교하여 loop closure 판정.
  5) 매칭 시 template 보강: 새로 보인 텍스트를 기존 template에 합침.

프레임 동기화:
  OCR 추론이 느려서 일부 프레임을 건너뛸 수 있다.
  매 이미지 프레임마다 ViewTemplate을 발행하되, OCR 결과가 없는 프레임에서는
  이전 current_id를 재발행하여 main_pc가 멈추지 않도록 한다.
"""

import json
import re
from collections import Counter, deque
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from topological_msgs.msg import ViewTemplate


class BridgeNode(Node):

    def __init__(self):
        super().__init__("paddleocr_ratslam_bridge")

        # -- 파라미터 선언 --
        self.declare_parameter("topic_root", "")
        self.declare_parameter("match_threshold", 0.3)
        # 텍스트 간 정규화 편집거리 유사도(_text_similarity)가 이 값 이상이면
        # "같은 텍스트"로 취급한다. OCR이 간판을 프레임마다 조금 다르게 읽을 때
        # ("자율주행자동차" vs "자울주행자동차") 같은 장소로 인식시키는 용도.
        # 데이터셋 특성(언어·OCR 품질)에 따라 0.5~0.75 범위에서 튜닝.
        self.declare_parameter("fuzzy_threshold", 0.6)
        self.declare_parameter("image_topic", "/camera/image/compressed")
        # ocr_node와 동일한 계약: true=CompressedImage, false=sensor_msgs/Image.
        # bag 재생(KAIST) → true, D435i 직접 촬영 → false
        self.declare_parameter("use_compressed", True)
        self.declare_parameter("disable_odom", True)
        # 슬라이딩 윈도우: 최근 N프레임의 텍스트를 합산하여 안정적 fingerprint 생성
        self.declare_parameter("window_size", 5)
        # 빈도 기반 fingerprint 필터: 윈도우 내 min_occurrence번 이상 등장한
        # 텍스트만 fingerprint에 포함 (스쳐지나간 1회성 노이즈 제거 + fingerprint
        # 크기 축소로 Jaccard 분모 안정화)
        self.declare_parameter("min_occurrence", 2)
        # 텍스트 필터링 파라미터
        self.declare_parameter("min_text_length", 3)
        self.declare_parameter("min_confidence", 0.6)
        # rate limit
        self.declare_parameter("min_template_interval", 0.5)
        # 하위 호환용 odom 파라미터 (disable_odom=false일 때만 사용)
        self.declare_parameter("vtrans_scale", 1.0)
        self.declare_parameter("vrot_scale", 1.0)
        self.declare_parameter("input_frame", "camera")
        self.declare_parameter("input_odom_topic", "/vio/odom")

        topic_root = self.get_parameter("topic_root").value
        self.match_threshold = self.get_parameter("match_threshold").value
        self.fuzzy_threshold = float(
            self.get_parameter("fuzzy_threshold").value
        )
        self.window_size = int(self.get_parameter("window_size").value)
        self.min_occurrence = int(
            self.get_parameter("min_occurrence").value
        )
        self.min_text_length = int(
            self.get_parameter("min_text_length").value
        )
        self.min_confidence = float(
            self.get_parameter("min_confidence").value
        )
        self.min_template_interval = float(
            self.get_parameter("min_template_interval").value
        )
        image_topic = self.get_parameter("image_topic").value

        raw_compressed = self.get_parameter("use_compressed").value
        if isinstance(raw_compressed, str):
            use_compressed = raw_compressed.lower() in ("true", "1", "yes")
        else:
            use_compressed = bool(raw_compressed)

        raw_disable = self.get_parameter("disable_odom").value
        if isinstance(raw_disable, str):
            disable_odom = raw_disable.lower() in ("true", "1", "yes")
        else:
            disable_odom = bool(raw_disable)

        # -- 번호판 정규식 (한국 번호판 패턴) --
        self._plate_pattern = re.compile(
            r"^\d{2,5}[\s가-힣:.\-]*\d{3,5}$|^\d{3,5}$"
        )

        # -- 텍스트 기반 장소 템플릿 DB --
        # 각 항목: (frozenset_of_texts, template_id)
        self._templates: list[tuple[frozenset, int]] = []
        self._next_id = 0
        self._last_template_id = 0
        self._last_new_template_time = 0.0

        # -- 슬라이딩 윈도우 --
        self._window: deque[frozenset] = deque(maxlen=self.window_size)

        # -- Subscribers --
        self.detection_sub = self.create_subscription(
            String, "/paddleocr/detections", self.detection_callback, 10
        )
        # image_topic의 메시지 타입은 use_compressed로 결정한다. 이걸 ocr_node와
        # 일치시키지 않으면 bridge_node가 이미지 콜백을 한 번도 받지 못해
        # /view_template이 발행되지 않는다.
        if use_compressed:
            self.image_sub = self.create_subscription(
                CompressedImage, image_topic, self.image_callback, 10
            )
        else:
            self.image_sub = self.create_subscription(
                Image, image_topic, self.image_callback, 10
            )

        # -- Publisher: ViewTemplate (main_pc가 구독) --
        self.vt_pub = self.create_publisher(
            ViewTemplate, topic_root + "/view_template", 10
        )

        # -- Odom 변환 (disable_odom=false일 때만 활성) --
        if not disable_odom:
            self.vtrans_scale = self.get_parameter("vtrans_scale").value
            self.vrot_scale = self.get_parameter("vrot_scale").value
            self.input_frame = self.get_parameter("input_frame").value
            input_odom_topic = self.get_parameter("input_odom_topic").value
            self.odom_sub = self.create_subscription(
                Odometry, input_odom_topic, self.odom_callback, 10
            )
            self.odom_pub = self.create_publisher(
                Odometry, topic_root + "/odom", 10
            )
        else:
            self.odom_sub = None
            self.odom_pub = None

        self.get_logger().info(
            f"BridgeNode ready: "
            f"image={image_topic} "
            f"({'CompressedImage' if use_compressed else 'Image'}), "
            f"match_thresh={self.match_threshold}, "
            f"fuzzy_thresh={self.fuzzy_threshold}, "
            f"window={self.window_size}, "
            f"min_occurrence={self.min_occurrence}, "
            f"min_text_len={self.min_text_length}, "
            f"min_conf={self.min_confidence}, "
            f"min_interval={self.min_template_interval}s, "
            f"odom={'disabled' if disable_odom else 'enabled'}, "
            f"publish_to={topic_root}/view_template"
        )

    # ===============================================================
    # Image -> ViewTemplate (매 프레임 발행) — 수정 없음
    # ===============================================================

    def image_callback(self, msg):
        """매 이미지 프레임마다 ViewTemplate을 발행.

        msg는 use_compressed 파라미터에 따라 CompressedImage 또는 Image.
        둘 다 header.stamp만 사용하므로 타입 구분 불필요.

        OCR 결과가 갱신되었으면 새 ID, 아직이면 이전 ID를 재발행.
        header.stamp은 bag 이미지의 원본 timestamp을 그대로 전달.
        """
        vt_msg = ViewTemplate()
        vt_msg.header.stamp = msg.header.stamp
        vt_msg.current_id = self._last_template_id
        vt_msg.relative_rad = 0.0
        self.vt_pub.publish(vt_msg)

    # ===============================================================
    # 텍스트 필터링 · 정규화
    # ===============================================================

    def _is_valid_text(self, text: str, conf: float) -> bool:
        """OCR 검출 결과에서 유효한 간판 텍스트만 통과시킨다."""
        text = text.strip()
        if len(text) < self.min_text_length:
            return False
        if conf < self.min_confidence:
            return False
        if self._plate_pattern.match(text):
            return False
        return True

    @staticmethod
    def _normalize_text(text: str) -> str:
        """대소문자 통일 + 양쪽 공백 제거."""
        return text.strip().upper()

    # ===============================================================
    # OCR detections -> 슬라이딩 윈도우 -> 내부 템플릿 상태 갱신
    # ===============================================================

    def detection_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().error(f"JSON parse error: {e}")
            return

        detections = data.get("detections", [])

        # 유효 텍스트 추출 (필터링 + 정규화)
        frame_texts = frozenset(
            self._normalize_text(d["text"])
            for d in detections
            if self._is_valid_text(
                d.get("text", ""), d.get("conf", 0.0)
            )
        )

        # 슬라이딩 윈도우에 현재 프레임 추가 (빈 집합이어도 추가하여 윈도우 이동)
        self._window.append(frame_texts)

        # ── 빈도 기반 fingerprint 필터 ──
        # 단순 합집합을 쓰면 fingerprint가 10~15개로 부풀고 Jaccard 분모가 커져
        # 실제 장소와 매칭이 실패한다. min_occurrence번 이상 반복 등장한
        # 텍스트만 지문으로 채택하여 1회성 노이즈를 제거하고 지문 크기를 축소.
        text_counts: Counter = Counter()
        for frame in self._window:
            for text in frame:
                text_counts[text] += 1

        # ── 퍼지 카운팅 ──
        # OCR 드리프트("자율주행자동차" vs "자울주행자동차")를 같은 텍스트로
        # 합산한다. 대표 텍스트는 더 긴 쪽으로 유지(긴 쪽이 정답일 확률이 높음).
        counted_texts: list[tuple[str, int]] = []
        for text, count in text_counts.items():
            merged = False
            for i, (rep, rep_count) in enumerate(counted_texts):
                if self._text_similarity(text, rep) >= self.fuzzy_threshold:
                    chosen = text if len(text) > len(rep) else rep
                    counted_texts[i] = (chosen, rep_count + count)
                    merged = True
                    break
            if not merged:
                counted_texts.append((text, count))

        fingerprint = frozenset(
            rep for rep, count in counted_texts
            if count >= self.min_occurrence
        )

        # min_occurrence 필터 후 비어있으면 이전 ID 유지 (새 template 생성 금지)
        if not fingerprint:
            return

        template_id = self._match_or_create(fingerprint)
        self._last_template_id = template_id

    # ===============================================================
    # Jaccard similarity — 수정 없음
    # ===============================================================

    @staticmethod
    def _jaccard(a: frozenset, b: frozenset) -> float:
        """두 텍스트 집합의 Jaccard similarity를 계산한다.

        Jaccard similarity = |A ∩ B| / |A ∪ B|

        예시:
          A = {"삼성", "EXIT", "주차"}
          B = {"삼성", "EXIT"}
          A ∩ B = {"삼성", "EXIT"}       → 2개 (두 집합에 모두 있는 것)
          A ∪ B = {"삼성", "EXIT", "주차"} → 3개 (합쳐서 중복 제거한 전체)
          J(A, B) = 2 / 3 = 0.667

          C = {"Starbucks", "역삼"}
          A ∩ C = {}  → 0개 (겹치는 게 없음)
          A ∪ C = {"삼성", "EXIT", "주차", "Starbucks", "역삼"} → 5개
          J(A, C) = 0 / 5 = 0.0  (완전히 다른 장소)

        Returns:
            0.0 ~ 1.0 사이의 float.
            1.0 = 완전히 같은 텍스트 집합 (같은 장소)
            0.0 = 겹치는 텍스트 없음 (완전히 다른 장소)
        """
        if not a and not b:
            return 1.0
        if not a or not b:
            return 0.0
        return len(a & b) / len(a | b)

    # ===============================================================
    # Fuzzy text similarity — OCR 노이즈 흡수용
    # ===============================================================

    @staticmethod
    def _levenshtein(a: str, b: str) -> int:
        """편집거리(Levenshtein distance)를 O(min(|a|, |b|)) 메모리로 계산.

        insertion / deletion / substitution 각 1회 비용.
        외부 라이브러리 없이 DP 한 줄(previous row)만 유지하는 구현.

        예시:
            _levenshtein("자율주행자동차", "자울주행자동차") == 1
            _levenshtein("cat", "hat") == 1
            _levenshtein("", "abc") == 3
        """
        if len(a) < len(b):
            return BridgeNode._levenshtein(b, a)
        if len(b) == 0:
            return len(a)
        prev = list(range(len(b) + 1))
        for i, ca in enumerate(a):
            curr = [i + 1]
            for j, cb in enumerate(b):
                curr.append(min(
                    prev[j + 1] + 1,    # deletion
                    curr[j] + 1,        # insertion
                    prev[j] + (0 if ca == cb else 1),  # substitution
                ))
            prev = curr
        return prev[-1]

    def _text_similarity(self, a: str, b: str) -> float:
        """두 문자열의 정규화 편집거리 유사도. 0.0 ~ 1.0.

        similarity = 1 - edit_distance / max(len(a), len(b))

        예시:
            _text_similarity("자율주행자동차", "자울주행자동차")
                = 1 - 1/7 ≈ 0.857  (한 글자 차이)
            _text_similarity("EXIT", "EXIT") = 1.0
            _text_similarity("스타벅스", "역삼") = 1 - 4/4 = 0.0
        """
        if a == b:
            return 1.0
        max_len = max(len(a), len(b))
        if max_len == 0:
            return 1.0
        dist = self._levenshtein(a, b)
        return 1.0 - dist / max_len

    def _fuzzy_jaccard(self, a: frozenset, b: frozenset) -> float:
        """편집거리 기반 퍼지 Jaccard similarity.

        기존 _jaccard는 문자열 완전 일치로 교집합을 계산하지만, OCR 결과는
        "자율주행자동차" vs "자울주행자동차"처럼 한두 글자가 다를 수 있다.
        본 함수는 두 집합의 요소를 최대 매칭(greedy)하여, _text_similarity가
        fuzzy_threshold 이상인 쌍을 "일치"로 간주한다.

        formula (greedy matching):
            matched = |{(ta, tb) : sim(ta, tb) >= fuzzy_threshold}|
            union_size = |a| + |b| - matched
            fuzzy_jaccard = matched / union_size

        복잡도: O(|a| * |b|) — 집합 크기가 크지 않다는 전제 (보통 수~수십개)
        """
        if not a and not b:
            return 1.0
        if not a or not b:
            return 0.0

        matched = 0
        used_b: set[int] = set()
        b_list = list(b)
        for ta in a:
            best_sim = 0.0
            best_idx = -1
            for i, tb in enumerate(b_list):
                if i in used_b:
                    continue
                sim = self._text_similarity(ta, tb)
                if sim > best_sim:
                    best_sim = sim
                    best_idx = i
            if best_sim >= self.fuzzy_threshold and best_idx >= 0:
                matched += 1
                used_b.add(best_idx)

        union_size = len(a) + len(b) - matched
        return matched / union_size if union_size > 0 else 0.0

    # ===============================================================
    # Template 매칭 / 생성
    # ===============================================================

    def _match_or_create(self, fingerprint: frozenset) -> int:
        """슬라이딩 윈도우 fingerprint를 기존 템플릿과 fuzzy-Jaccard로 비교.

        OCR drift("자율주행자동차" → "자울주행자동차") 때문에 frozenset
        완전 일치만 쓰면 매 프레임 새 template이 만들어진다. 편집거리 기반
        _fuzzy_jaccard로 문자열 단위 드리프트를 흡수한다.

        Returns:
            template_id (0부터 순차, 건너뛰기 금지)
        """
        best_id = -1
        best_sim = 0.0
        best_idx = -1

        for idx, (stored_texts, tid) in enumerate(self._templates):
            sim = self._fuzzy_jaccard(fingerprint, stored_texts)
            if sim > best_sim:
                best_sim = sim
                best_id = tid
                best_idx = idx

        # 1) 기존 장소 재인식 (loop closure) + 퍼지 중복 제거 template 보강
        if best_sim >= self.match_threshold and best_id >= 0:
            # 유사도가 충분히 높을 때만 template 보강 (장소 전환 구간에서
            # 다른 장소 텍스트가 합쳐지는 것을 방지)
            enriched = False
            if best_sim >= 0.8:
                stored_texts, tid = self._templates[best_idx]
                # 기존 저장 텍스트 중 편집거리상 이미 유사한 텍스트가 있으면
                # 중복이므로 추가하지 않음 ("자울주행자동차"가 이미 있으면
                # "자율주행자동차"를 새로 넣지 않는다)
                new_texts = set()
                for t in fingerprint:
                    is_dup = False
                    for st in stored_texts:
                        if self._text_similarity(t, st) >= self.fuzzy_threshold:
                            is_dup = True
                            break
                    if not is_dup:
                        new_texts.add(t)
                if new_texts:
                    self._templates[best_idx] = (
                        stored_texts | frozenset(new_texts), tid
                    )
                    enriched = True
            self.get_logger().debug(
                f"Matched: id={best_id}, fuzzy_jaccard={best_sim:.3f}, "
                f"enriched={enriched}, "
                f"total={len(self._templates)}, "
                f"fingerprint={sorted(fingerprint)}"
            )
            return best_id

        # 2) 최초 template은 즉시 등록 (bootstrap)
        if not self._templates:
            self._templates.append((fingerprint, 0))
            self._next_id = 1
            self._last_new_template_time = (
                self.get_clock().now().nanoseconds / 1e9
            )
            self.get_logger().info(
                f"New template: id=0 (bootstrap), "
                f"total_templates=1, "
                f"fingerprint={sorted(fingerprint)}"
            )
            return 0

        # 3) rate limit — 마지막 템플릿 생성 후 min_interval 미만이면 보류
        now = self.get_clock().now().nanoseconds / 1e9
        elapsed = now - self._last_new_template_time
        if (
            self._last_new_template_time > 0.0
            and elapsed < self.min_template_interval
        ):
            self.get_logger().debug(
                f"Rate-limited: elapsed={elapsed:.3f}s < "
                f"{self.min_template_interval}s, holding id="
                f"{self._last_template_id}"
            )
            return self._last_template_id

        # 4) 새 템플릿 등록 (max_id + 1, 건너뛰기 금지)
        new_id = self._next_id
        self._templates.append((fingerprint, new_id))
        self._next_id += 1
        self._last_new_template_time = now

        self.get_logger().info(
            f"New template: id={new_id}, "
            f"best_match_id={best_id}, similarity={best_sim:.3f}, "
            f"total_templates={len(self._templates)}, "
            f"fingerprint={sorted(fingerprint)}"
        )
        return new_id

    # ===============================================================
    # 6DoF odometry -> 2D (disable_odom=false일 때만 활성) — 수정 없음
    # ===============================================================

    def odom_callback(self, msg: Odometry):
        """6DoF odom을 main_pc가 기대하는 2D odom으로 변환하여 발행.

        main_pc.odo_callback()은 정확히 두 값만 사용한다:
            odo->twist.twist.linear.x   -> vtrans (직진 속도)
            odo->twist.twist.angular.z  -> vrot   (회전 속도)

        좌표계 매핑:
            camera (z-forward, x-right, y-down):
                vtrans = linear.z,   vrot = -angular.y
            robot  (x-forward, y-left, z-up):
                vtrans = linear.x,   vrot = angular.z
        """
        twist = msg.twist.twist

        if self.input_frame == "camera":
            vtrans = twist.linear.z * self.vtrans_scale
            vrot = -twist.angular.y * self.vrot_scale
        else:
            vtrans = twist.linear.x * self.vtrans_scale
            vrot = twist.angular.z * self.vrot_scale

        odom_out = Odometry()
        odom_out.header = msg.header
        odom_out.child_frame_id = msg.child_frame_id
        odom_out.twist.twist.linear.x = vtrans
        odom_out.twist.twist.angular.z = vrot
        self.odom_pub.publish(odom_out)


def main(args=None):
    rclpy.init(args=args)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
