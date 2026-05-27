#!/usr/bin/env python3
"""
KAIST Urban 데이터셋(urban30-gangnam)을 OpenRatSLAM2 파이프라인용 .db3 bag으로 변환.

입력:
  - 이미지: <img_dir>/*.png (파일명이 나노초 타임스탬프)
  - pose : global_pose.csv (timestamp + SE(3) 행렬 12개 값, UTM 절대좌표)

출력:
  - /camera/image/compressed (sensor_msgs/CompressedImage, JPEG)
  - /odom (nav_msgs/Odometry, twist.linear.x=vtrans, twist.angular.z=vrot)

pose 변환 전략:
  UTM 절대 좌표 → 연속 두 pose의 상대 변환으로 vtrans/vrot 계산
  상대 변환 = inv(T_prev) * T_curr
    vtrans = |Δt| / Δt_sec
    vrot   = Δyaw / Δt_sec
  각 이미지 타임스탬프마다 가장 가까운 pose-pair를 찾아 기록.
"""

import argparse
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
import rosbag2_py
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage


def ns_to_ros_time(ns: int) -> Time:
    t = Time()
    t.sec = int(ns // 1_000_000_000)
    t.nanosec = int(ns % 1_000_000_000)
    return t


def load_poses(pose_csv: Path):
    """global_pose.csv 를 읽어 (ts_ns, T_4x4) 리스트 반환."""
    ts_list = []
    T_list = []
    with open(pose_csv, "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            if len(parts) < 13:
                continue
            ts = int(parts[0])
            vals = [float(x) for x in parts[1:13]]
            T = np.eye(4, dtype=np.float64)
            # row-major: R11,R12,R13,tx, R21,R22,R23,ty, R31,R32,R33,tz
            T[0, 0], T[0, 1], T[0, 2], T[0, 3] = vals[0], vals[1], vals[2], vals[3]
            T[1, 0], T[1, 1], T[1, 2], T[1, 3] = vals[4], vals[5], vals[6], vals[7]
            T[2, 0], T[2, 1], T[2, 2], T[2, 3] = vals[8], vals[9], vals[10], vals[11]
            ts_list.append(ts)
            T_list.append(T)
    ts_arr = np.asarray(ts_list, dtype=np.int64)
    # 시간 순 정렬 보장
    order = np.argsort(ts_arr)
    ts_arr = ts_arr[order]
    T_arr = [T_list[i] for i in order]
    return ts_arr, T_arr


def yaw_from_R(R: np.ndarray) -> float:
    """3x3 회전 행렬에서 yaw(z축 회전) 추출 (ZYX 오일러)."""
    return math.atan2(R[1, 0], R[0, 0])


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def find_bracket_index(ts_arr: np.ndarray, target_ns: int, hint: int = 0) -> int:
    """
    ts_arr 에서 target_ns 를 포함하는 구간 i (ts_arr[i] <= target_ns < ts_arr[i+1]) 반환.
    target_ns 가 ts_arr 의 유효 범위 밖이면 -1 반환 (호출측에서 odom 스킵).
    hint 는 순차 호출 최적화용 탐색 시작 위치.
    """
    n = len(ts_arr)
    if n < 2:
        return -1
    if target_ns < ts_arr[0] or target_ns > ts_arr[-1]:
        return -1
    i = max(0, min(hint, n - 2))
    if ts_arr[i] > target_ns:
        i = int(np.searchsorted(ts_arr, target_ns, side="right")) - 1
        return max(0, min(i, n - 2))
    while i + 1 < n and ts_arr[i + 1] <= target_ns:
        i += 1
    return max(0, min(i, n - 2))


def make_odom_msg(stamp: Time, vtrans: float, vrot: float) -> Odometry:
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = ""  # main_vo 출력과 동일
    msg.child_frame_id = ""
    msg.twist.twist.linear.x = float(vtrans)
    msg.twist.twist.angular.z = float(vrot)
    return msg


def make_img_msg(stamp: Time, jpeg_bytes: bytes) -> CompressedImage:
    msg = CompressedImage()
    msg.header.stamp = stamp
    msg.header.frame_id = "camera"
    msg.format = "jpeg"
    msg.data = jpeg_bytes
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--img-dir",
        default=os.path.expanduser(
            "~/Desktop/kaist_urban_datasets/urban30-gangnam/"
            "urban30-gangnam_img/urban30-gangnam/image/stereo_left"
        ),
    )
    ap.add_argument(
        "--pose-csv",
        default=os.path.expanduser(
            "~/Desktop/kaist_urban_datasets/urban30-gangnam/"
            "urban30-gangnam_pose/urban30-gangnam/global_pose.csv"
        ),
    )
    ap.add_argument(
        "--out",
        default=os.path.expanduser("~/paddleocr_ros/data/kaist_urban30"),
        help="출력 bag의 URI (확장자 없이, 디렉토리 형태로 생성됨)",
    )
    ap.add_argument("--jpeg-quality", type=int, default=85)
    ap.add_argument("--limit", type=int, default=0, help="디버그용: 처리할 이미지 수 제한(0=전체)")
    args = ap.parse_args()

    img_dir = Path(args.img_dir)
    pose_csv = Path(args.pose_csv)
    assert img_dir.is_dir(), f"이미지 경로 없음: {img_dir}"
    assert pose_csv.is_file(), f"pose CSV 없음: {pose_csv}"

    rclpy.init(args=None)

    print(f"[1/4] 이미지 스캔: {img_dir}")
    img_files = sorted(img_dir.glob("*.png"))
    if args.limit > 0:
        img_files = img_files[: args.limit]
    print(f"  -> {len(img_files)} 장")

    print(f"[2/4] pose 로드: {pose_csv}")
    pose_ts, pose_T = load_poses(pose_csv)
    print(f"  -> {len(pose_ts)} 샘플 (범위 {pose_ts[0]} ~ {pose_ts[-1]})")

    # bag writer
    out_uri = args.out
    if os.path.isdir(out_uri):
        print(f"[!] 기존 bag 디렉토리 제거: {out_uri}")
        import shutil
        shutil.rmtree(out_uri)

    print(f"[3/4] bag writer 초기화: {out_uri}")
    writer = rosbag2_py.SequentialWriter()
    storage = rosbag2_py.StorageOptions(uri=out_uri, storage_id="sqlite3")
    conv = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    writer.open(storage, conv)

    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/camera/image/compressed",
            type="sensor_msgs/msg/CompressedImage",
            serialization_format="cdr",
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/odom",
            type="nav_msgs/msg/Odometry",
            serialization_format="cdr",
        )
    )

    print(f"[4/4] 변환 시작")
    hint = 0
    written_img = 0
    written_odom = 0
    skipped_odom = 0
    jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(args.jpeg_quality)]

    for idx, img_path in enumerate(img_files):
        try:
            ts_ns = int(img_path.stem)
        except ValueError:
            continue

        img = cv2.imread(str(img_path), cv2.IMREAD_UNCHANGED)
        if img is None:
            print(f"  [skip] 읽기 실패: {img_path.name}")
            continue

        ok, buf = cv2.imencode(".jpg", img, jpeg_params)
        if not ok:
            print(f"  [skip] JPEG 인코딩 실패: {img_path.name}")
            continue

        stamp = ns_to_ros_time(ts_ns)
        img_msg = make_img_msg(stamp, bytes(buf.tobytes()))
        writer.write("/camera/image/compressed", serialize_message(img_msg), ts_ns)
        written_img += 1

        # 해당 이미지 타임스탬프에 대응하는 pose-pair 찾기
        i = find_bracket_index(pose_ts, ts_ns, hint=hint)
        hint = i
        if 0 <= i < len(pose_T) - 1:
            t0 = int(pose_ts[i])
            t1 = int(pose_ts[i + 1])
            dt = (t1 - t0) * 1e-9
            if dt > 1e-6:
                T0 = pose_T[i]
                T1 = pose_T[i + 1]
                T_rel = np.linalg.inv(T0) @ T1
                dtrans = float(np.linalg.norm(T_rel[:3, 3]))
                dyaw = wrap_angle(yaw_from_R(T_rel[:3, :3]))
                vtrans = dtrans / dt
                vrot = dyaw / dt
                # 비정상적으로 큰 값은 필터링 (GPS 튐 방지)
                if vtrans > 50.0 or not math.isfinite(vtrans):
                    vtrans = 0.0
                if abs(vrot) > 5.0 or not math.isfinite(vrot):
                    vrot = 0.0
                odom_msg = make_odom_msg(stamp, vtrans, vrot)
                writer.write("/odom", serialize_message(odom_msg), ts_ns)
                written_odom += 1
            else:
                skipped_odom += 1
        else:
            skipped_odom += 1

        if (idx + 1) % 500 == 0:
            print(
                f"  [{idx+1}/{len(img_files)}] img={written_img} odom={written_odom} "
                f"skip_odom={skipped_odom}"
            )

    del writer  # flush/close
    rclpy.shutdown()

    print("\n=== 완료 ===")
    print(f"이미지 기록: {written_img}")
    print(f"odom 기록  : {written_odom}")
    print(f"odom 스킵  : {skipped_odom}")
    print(f"출력       : {out_uri}")


if __name__ == "__main__":
    sys.exit(main())
