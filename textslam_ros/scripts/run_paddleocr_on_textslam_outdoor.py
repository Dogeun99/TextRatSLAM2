#!/usr/bin/env python3
"""
PaddleOCR on TextSLAM Outdoor images -> ROS2 bag.

본 연구의 OCR 교체 (TextSLAM 원본 AttentionOCR -> PaddleOCR).
출력 JSON 형식: paddleocr_ros 의 ocr_node 와 정확히 일치
  { "stamp": {"sec": int, "nanosec": int}, "frame_id": str,
    "detections": [{"text": str, "conf": float, "cx": float, "cy": float,
                    "w": float, "h": float}] }
이는 textslam_node.cpp 의 parseDetectionsJson 이 정확히 기대하는 형식.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy  # noqa: F401  (deserialize 환경 보장용)
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge
import rosbag2_py

from paddleocr import PaddleOCR


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seq', required=True)
    p.add_argument('--output_bag', required=True)
    # TextSLAM 공식 Outdoor.yaml intrinsic (verbatim)
    p.add_argument('--fx', type=float, default=316.319181)
    p.add_argument('--fy', type=float, default=420.831594)
    p.add_argument('--cx', type=float, default=311.135563)
    p.add_argument('--cy', type=float, default=244.774576)
    p.add_argument('--k1', type=float, default=0.0)
    p.add_argument('--k2', type=float, default=0.0)
    p.add_argument('--p1', type=float, default=0.0)
    p.add_argument('--p2', type=float, default=0.0)
    p.add_argument('--k3', type=float, default=0.0)
    p.add_argument('--image_topic', default='/textslam_outdoor/image_raw')
    p.add_argument('--info_topic', default='/textslam_outdoor/camera_info')
    p.add_argument('--det_topic', default='/paddleocr/detections')
    p.add_argument('--frame_id', default='camera')
    args = p.parse_args()

    # PaddleOCR — paddleocr_ros 의 ocr_node 와 동일 옵션 패턴
    # (paddleocr 3.x 의 PaddleOCR 클래스. show_log 인자가 신버전에는 없을 수 있음.)
    try:
        ocr = PaddleOCR(
            text_detection_model_name='PP-OCRv5_server_det',
            text_recognition_model_name='korean_PP-OCRv5_mobile_rec',
            use_doc_orientation_classify=False,
            use_doc_unwarping=False,
            use_textline_orientation=False,
            device='gpu',
        )
    except Exception as e:
        print(f"PaddleOCR init with options failed: {e}, retrying minimal init")
        ocr = PaddleOCR()

    seq_dir = Path(args.seq)
    exper_path = seq_dir / 'Exper.txt'
    with open(exper_path) as f:
        lines = [l.strip() for l in f.readlines() if l.strip()]
    print(f"Total images: {len(lines)}")

    writer = rosbag2_py.SequentialWriter()
    storage_options = rosbag2_py.StorageOptions(
        uri=args.output_bag, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    writer.open(storage_options, converter_options)

    for topic, msg_type in [
        (args.image_topic, 'sensor_msgs/msg/Image'),
        (args.info_topic, 'sensor_msgs/msg/CameraInfo'),
        (args.det_topic, 'std_msgs/msg/String'),
    ]:
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=msg_type, serialization_format='cdr'))

    bridge = CvBridge()
    n_published = 0
    n_total_det = 0

    for idx, line in enumerate(lines):
        parts = line.split()
        ts_str = parts[0]
        ts = float(ts_str)
        img_path = seq_dir / 'images' / f"{ts_str}.png"
        if not img_path.exists():
            continue

        cv_img = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
        if cv_img is None:
            continue

        sec = int(ts)
        nsec = int((ts - sec) * 1e9)

        # PaddleOCR
        detections = []
        try:
            result_list = ocr.predict(cv_img)
        except Exception as e:
            if idx == 0:
                print(f"PaddleOCR predict failed: {e}")
            result_list = None

        if result_list:
            res = result_list[0]
            res_dict = getattr(res, 'res', res)
            if isinstance(res_dict, dict):
                rec_texts = res_dict.get('rec_texts', [])
                rec_scores = res_dict.get('rec_scores', [])
                bboxes = res_dict.get('rec_polys', res_dict.get('dt_polys', []))
                if hasattr(bboxes, 'tolist'):
                    bboxes = bboxes.tolist()
                for text, score, bbox in zip(rec_texts, rec_scores, bboxes):
                    if not text or not text.strip():
                        continue
                    pts = bbox if isinstance(bbox, list) else bbox.tolist()
                    xs = [float(p[0]) for p in pts]
                    ys = [float(p[1]) for p in pts]
                    cx_box = sum(xs) / len(xs)
                    cy_box = sum(ys) / len(ys)
                    w = max(xs) - min(xs)
                    h = max(ys) - min(ys)
                    detections.append({
                        'text': str(text),
                        'conf': float(score),
                        'cx': round(cx_box, 1),
                        'cy': round(cy_box, 1),
                        'w': round(w, 1),
                        'h': round(h, 1),
                    })

        # Image
        img_msg = bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
        img_msg.header.stamp.sec = sec
        img_msg.header.stamp.nanosec = nsec
        img_msg.header.frame_id = args.frame_id

        # CameraInfo
        info_msg = CameraInfo()
        info_msg.header.stamp.sec = sec
        info_msg.header.stamp.nanosec = nsec
        info_msg.header.frame_id = args.frame_id
        info_msg.width = cv_img.shape[1]
        info_msg.height = cv_img.shape[0]
        info_msg.distortion_model = 'plumb_bob'
        info_msg.d = [args.k1, args.k2, args.p1, args.p2, args.k3]
        info_msg.k = [args.fx, 0.0, args.cx,
                      0.0, args.fy, args.cy,
                      0.0, 0.0, 1.0]
        info_msg.p = [args.fx, 0.0, args.cx, 0.0,
                      0.0, args.fy, args.cy, 0.0,
                      0.0, 0.0, 1.0, 0.0]

        # Detection JSON (paddleocr_ros 와 동일 schema)
        det_msg = String()
        det_msg.data = json.dumps({
            'stamp': {'sec': sec, 'nanosec': nsec},
            'frame_id': args.frame_id,
            'detections': detections,
        }, ensure_ascii=False)

        timestamp_ns = sec * 10**9 + nsec
        writer.write(args.image_topic, serialize_message(img_msg), timestamp_ns)
        writer.write(args.info_topic, serialize_message(info_msg), timestamp_ns)
        writer.write(args.det_topic, serialize_message(det_msg), timestamp_ns)

        n_published += 1
        n_total_det += len(detections)

        if (idx + 1) % 100 == 0:
            print(f"  [{idx+1}/{len(lines)}] last_det_count={len(detections)} "
                  f"cumulative_det={n_total_det}")

    print(f"Bag complete: {args.output_bag}")
    print(f"Frames published: {n_published}")
    print(f"Total detections: {n_total_det}")
    if n_published > 0:
        print(f"Avg detections per frame: {n_total_det / n_published:.2f}")


if __name__ == '__main__':
    main()
