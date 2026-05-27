#!/usr/bin/env python3
"""Batch OCR processing script for image directories.

Usage:
    python -m paddleocr_ros.run_batch INPUT_DIR [--stride N] [--device gpu|cpu]
                                       [--batch-size N] [--output-dir DIR]
"""

import argparse
import json
import time
from pathlib import Path

from paddleocr_ros.ocr_utils import (
    extract_detections,
    get_project_root,
    save_json,
    setup_paddle_env,
)

setup_paddle_env()

from paddleocr import PaddleOCR


def parse_args():
    parser = argparse.ArgumentParser(description="Batch PaddleOCR processing")
    parser.add_argument("input_dir", type=Path, help="Directory containing input images")
    parser.add_argument("--stride", type=int, default=50, help="Frame stride (default: 50)")
    parser.add_argument("--device", default="gpu", choices=["gpu", "cpu"], help="Device (default: gpu)")
    parser.add_argument("--batch-size", type=int, default=8, help="Batch size (default: 8)")
    parser.add_argument("--vis-every", type=int, default=200, help="Save visualization every N frames (default: 200)")
    parser.add_argument("--output-dir", type=Path, default=None, help="Output directory (default: results/<input_dir_name>_s<stride>)")
    parser.add_argument("--det-model", default="PP-OCRv5_server_det", help="Detection model name")
    parser.add_argument("--rec-model", default="korean_PP-OCRv5_mobile_rec", help="Recognition model name")
    return parser.parse_args()


def append_error(error_log_path, message):
    with error_log_path.open("a", encoding="utf-8") as f:
        f.write(message.rstrip() + "\n")


def main():
    args = parse_args()

    project_root = get_project_root()
    if args.output_dir is None:
        tag = f"{args.input_dir.name}_s{args.stride}"
        args.output_dir = project_root / "results" / tag

    json_dir = args.output_dir / "json"
    vis_dir = args.output_dir / "vis"
    log_dir = args.output_dir / "logs"
    summary_path = log_dir / "summary.json"
    error_log_path = log_dir / "errors.txt"

    json_dir.mkdir(parents=True, exist_ok=True)
    vis_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    error_log_path.write_text("", encoding="utf-8")

    image_paths = sorted(args.input_dir.glob("*.png"))
    num_total = len(image_paths)
    selected_indices = list(range(0, num_total, args.stride))
    started_at = time.time()

    summary = {
        "input_dir": str(args.input_dir),
        "num_total_images": num_total,
        "frame_stride": args.stride,
        "batch_size": args.batch_size,
        "device": args.device,
        "text_detection_model_name": args.det_model,
        "text_recognition_model_name": args.rec_model,
        "processed": 0,
        "images_with_text": 0,
        "images_without_text": 0,
        "records": [],
    }

    print(f"input_dir={args.input_dir}")
    print(f"num_total_images={num_total}")
    print(f"frame_stride={args.stride}  batch_size={args.batch_size}  device={args.device}")
    print(f"planned_processed={len(selected_indices)}")
    print(f"det_model={args.det_model}  rec_model={args.rec_model}")

    ocr = PaddleOCR(
        device=args.device,
        text_detection_model_name=args.det_model,
        text_recognition_model_name=args.rec_model,
        use_doc_orientation_classify=False,
        use_doc_unwarping=False,
        use_textline_orientation=False,
    )

    try:
        processed_idx = 0
        for batch_start in range(0, len(selected_indices), args.batch_size):
            batch_indices = selected_indices[batch_start : batch_start + args.batch_size]
            batch_paths = [image_paths[idx] for idx in batch_indices]

            try:
                batch_results = ocr.predict([str(p) for p in batch_paths])
            except Exception as exc:
                append_error(
                    error_log_path,
                    f"BATCH_FAIL batch_start={batch_start} size={len(batch_paths)} error={exc}",
                )
                batch_results = []
                for img_path in batch_paths:
                    try:
                        single = ocr.predict(str(img_path))
                        batch_results.append(single[0] if single else {})
                    except Exception as se:
                        batch_results.append({"error": str(se)})

            while len(batch_results) < len(batch_paths):
                batch_results.append({})

            for frame_index, img_path, result_obj in zip(
                batch_indices, batch_paths, batch_results
            ):
                processed_idx += 1
                json_path = json_dir / f"{img_path.stem}.json"
                vis_path = vis_dir / f"{img_path.stem}_vis.png"
                record = {
                    "frame_index": frame_index,
                    "image_path": str(img_path),
                    "json_path": str(json_path),
                    "num_detections": 0,
                }

                try:
                    if isinstance(result_obj, dict) and "error" in result_obj:
                        raise RuntimeError(result_obj["error"])

                    detections = extract_detections(result_obj, img_path)
                    save_json(json_path, {
                        "image_path": str(img_path),
                        "frame_index": frame_index,
                        "detections": detections,
                    })

                    if detections:
                        summary["images_with_text"] += 1
                    else:
                        summary["images_without_text"] += 1
                    record["num_detections"] = len(detections)

                    if frame_index % args.vis_every == 0 and result_obj:
                        try:
                            result_obj.save_to_img(str(vis_path))
                            record["vis_path"] = str(vis_path)
                        except Exception as exc:
                            append_error(
                                error_log_path,
                                f"VIS_FAIL frame={frame_index} image={img_path} error={exc}",
                            )

                except Exception as exc:
                    save_json(json_path, {
                        "image_path": str(img_path),
                        "frame_index": frame_index,
                        "detections": [],
                        "error": str(exc),
                    })
                    summary["images_without_text"] += 1
                    record["error"] = str(exc)
                    append_error(
                        error_log_path,
                        f"OCR_FAIL frame={frame_index} image={img_path} error={exc}",
                    )

                summary["processed"] += 1
                summary["records"].append(record)

                if processed_idx % 100 == 0 or processed_idx == len(selected_indices):
                    print(
                        f"processed={processed_idx}/{len(selected_indices)} "
                        f"with_text={summary['images_with_text']} "
                        f"without_text={summary['images_without_text']}",
                        flush=True,
                    )
    finally:
        if hasattr(ocr, "close"):
            ocr.close()

    elapsed = time.time() - started_at
    summary["elapsed_seconds"] = elapsed
    summary["avg_seconds_per_image"] = (
        elapsed / summary["processed"] if summary["processed"] else None
    )
    save_json(summary_path, summary)
    print(f"summary_saved={summary_path}")
    print(f"elapsed_seconds={elapsed:.2f}")


if __name__ == "__main__":
    main()
