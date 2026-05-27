#!/usr/bin/env python3
"""ROS2 node: camera image -> PaddleOCR inference -> /paddleocr/detections

Subscribes (use_compressed 파라미터로 선택):
    /camera/image/compressed  (sensor_msgs/CompressedImage)  — bag 데이터용
    /camera/image_raw         (sensor_msgs/Image)            — D435i 직접 촬영용

Publishes:
    /paddleocr/detections  (std_msgs/String, JSON)
        {
            "stamp": {"sec": int, "nanosec": int},
            "frame_id": str,
            "detections": [
                {"text": str, "conf": float,
                 "cx": float, "cy": float, "w": float, "h": float}
            ]
        }
        cx, cy, w, h는 원본 이미지 좌표계 기준 (ROI·확대 역변환 적용 후).
"""

import json

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from paddleocr_ros.ocr_utils import extract_detections, setup_paddle_env

setup_paddle_env()
from paddleocr import PaddleOCR


class OcrNode(Node):

    def __init__(self):
        super().__init__("ocr_node")

        # -- OCR 모델 파라미터 --
        self.declare_parameter("device", "gpu")
        self.declare_parameter("det_model", "PP-OCRv5_server_det")
        self.declare_parameter("rec_model", "korean_PP-OCRv5_mobile_rec")
        self.declare_parameter("confidence_threshold", 0.5)
        # -- 이미지 입력 파라미터 --
        self.declare_parameter("image_topic", "/camera/image/compressed")
        self.declare_parameter("use_compressed", True)
        # -- 전처리 파라미터 --
        self.declare_parameter("roi_y_max_ratio", 0.7)
        self.declare_parameter("upscale_factor", 2.0)

        device = self.get_parameter("device").value
        det_model = self.get_parameter("det_model").value
        rec_model = self.get_parameter("rec_model").value
        self.conf_threshold = self.get_parameter("confidence_threshold").value
        image_topic = self.get_parameter("image_topic").value
        self.roi_y_max_ratio = float(
            self.get_parameter("roi_y_max_ratio").value
        )
        self.upscale_factor = float(
            self.get_parameter("upscale_factor").value
        )

        raw_compressed = self.get_parameter("use_compressed").value
        if isinstance(raw_compressed, str):
            use_compressed = raw_compressed.lower() in ("true", "1", "yes")
        else:
            use_compressed = bool(raw_compressed)

        self.get_logger().info(
            f"Initializing PaddleOCR: device={device}, "
            f"det={det_model}, rec={rec_model}"
        )

        self.ocr = PaddleOCR(
            device=device,
            text_detection_model_name=det_model,
            text_recognition_model_name=rec_model,
            use_doc_orientation_classify=False,
            use_doc_unwarping=False,
            use_textline_orientation=False,
        )

        self._processing = False

        self.detection_pub = self.create_publisher(
            String, "/paddleocr/detections", 10
        )

        if use_compressed:
            self.image_sub = self.create_subscription(
                CompressedImage, image_topic,
                self._compressed_callback, 10,
            )
        else:
            self.image_sub = self.create_subscription(
                Image, image_topic,
                self._raw_callback, 10,
            )

        self.get_logger().info(
            f"OcrNode ready — topic={image_topic}, "
            f"compressed={use_compressed}, "
            f"roi_y_max_ratio={self.roi_y_max_ratio}, "
            f"upscale={self.upscale_factor}x"
        )

    # -- 이미지 수신 (두 가지 타입 공통으로 _process_image 호출) --

    def _compressed_callback(self, msg: CompressedImage):
        if self._processing:
            return
        self._processing = True
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if cv_image is not None:
                self._process_image(cv_image, msg.header)
        except Exception as e:
            self.get_logger().error(f"OCR inference failed: {e}")
        finally:
            self._processing = False

    def _raw_callback(self, msg: Image):
        if self._processing:
            return
        self._processing = True
        try:
            if msg.encoding in ("bgr8", "8UC3"):
                cv_image = np.frombuffer(msg.data, np.uint8).reshape(
                    msg.height, msg.width, 3
                )
            elif msg.encoding == "rgb8":
                rgb = np.frombuffer(msg.data, np.uint8).reshape(
                    msg.height, msg.width, 3
                )
                cv_image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            elif msg.encoding in ("mono8", "8UC1"):
                gray = np.frombuffer(msg.data, np.uint8).reshape(
                    msg.height, msg.width
                )
                cv_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            else:
                self.get_logger().warn(
                    f"Unsupported encoding: {msg.encoding}"
                )
                return
            self._process_image(cv_image, msg.header)
        except Exception as e:
            self.get_logger().error(f"OCR inference failed: {e}")
        finally:
            self._processing = False

    # -- 핵심 파이프라인: ROI 크롭 → 확대 → OCR → 좌표 역변환 → publish --

    def _process_image(self, cv_image, header):
        orig_h, orig_w = cv_image.shape[:2]

        # 1) ROI 크롭: 하단 번호판 영역 제거
        roi_y_max = int(orig_h * self.roi_y_max_ratio)
        roi = cv_image[0:roi_y_max, :]

        # 2) 확대: 먼 간판 글자를 키워서 OCR 검출률 향상
        scale = self.upscale_factor
        if scale > 1.0:
            roi = cv2.resize(
                roi, None, fx=scale, fy=scale,
                interpolation=cv2.INTER_CUBIC,
            )

        # 3) OCR 실행
        results = self.ocr.predict(roi)
        if not results:
            self._publish_empty(header)
            return

        raw_dets = extract_detections(results[0], "live")

        # 4) 신뢰도 필터 + bbox 원본 좌표 복원 + cx/cy/w/h 계산
        detections = []
        for d in raw_dets:
            if d["conf"] < self.conf_threshold:
                continue
            text = d.get("text", "")
            if not text or not text.strip():
                continue

            bbox = d.get("bbox", [])
            if bbox:
                xs = [p[0] for p in bbox]
                ys = [p[1] for p in bbox]
                # 확대 역변환: OCR bbox 좌표를 원본 스케일로 복원
                cx = (sum(xs) / len(xs)) / scale
                cy = (sum(ys) / len(ys)) / scale
                w = (max(xs) - min(xs)) / scale
                h = (max(ys) - min(ys)) / scale
            else:
                cx, cy, w, h = 0.0, 0.0, 0.0, 0.0

            detections.append({
                "text": text,
                "conf": float(d["conf"]),
                "cx": round(cx, 1),
                "cy": round(cy, 1),
                "w": round(w, 1),
                "h": round(h, 1),
            })

        output = {
            "stamp": {
                "sec": header.stamp.sec,
                "nanosec": header.stamp.nanosec,
            },
            "frame_id": header.frame_id,
            "detections": detections,
        }
        self.detection_pub.publish(
            String(data=json.dumps(output, ensure_ascii=False))
        )

    def _publish_empty(self, header):
        output = {
            "stamp": {
                "sec": header.stamp.sec,
                "nanosec": header.stamp.nanosec,
            },
            "frame_id": header.frame_id,
            "detections": [],
        }
        self.detection_pub.publish(
            String(data=json.dumps(output, ensure_ascii=False))
        )

    def destroy_node(self):
        if hasattr(self.ocr, "close"):
            self.ocr.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OcrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
