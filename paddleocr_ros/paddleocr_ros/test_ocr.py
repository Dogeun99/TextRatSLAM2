#!/usr/bin/env python3
"""Quick OCR test on sample images in the test/ directory."""

import json
from pathlib import Path

from paddleocr_ros.ocr_utils import (
    ensure_serializable,
    get_project_root,
    save_json,
    setup_paddle_env,
)

setup_paddle_env()

from paddleocr import PaddleOCR


def main():
    project_root = get_project_root()
    test_dir = project_root / "test"
    result_dir = project_root / "results" / "test_output"
    result_dir.mkdir(parents=True, exist_ok=True)

    test_images = sorted(test_dir.glob("*.png"))
    if not test_images:
        print(f"No test images found in {test_dir}")
        return

    print("Initializing PaddleOCR with Korean recognition...")
    ocr = PaddleOCR(
        lang="korean",
        use_doc_orientation_classify=False,
        use_doc_unwarping=False,
        use_textline_orientation=False,
        device="cpu",
    )

    try:
        for image_path in test_images:
            print(f"\n=== Processing: {image_path.name} ===")

            if not image_path.exists():
                print(f"Image not found: {image_path}")
                continue

            try:
                results = ocr.predict(str(image_path))
            except Exception as exc:
                print(f"OCR failed: {exc}")
                save_json(result_dir / f"{image_path.stem}.json", {
                    "image_path": str(image_path),
                    "error": str(exc),
                    "detections": [],
                })
                continue

            if not results:
                print("No result returned.")
                continue

            page_result = results[0]
            rec_texts = ensure_serializable(page_result.get("rec_texts", []))
            rec_scores = ensure_serializable(page_result.get("rec_scores", []))
            rec_polys = ensure_serializable(page_result.get("rec_polys", []))

            detections = [
                {"text": t, "conf": float(s), "bbox": b, "image_path": str(image_path)}
                for t, s, b in zip(rec_texts, rec_scores, rec_polys)
            ]

            if detections:
                print(f"Detected {len(detections)} text regions")
                for idx, d in enumerate(detections, 1):
                    print(f"  [{idx}] {d['text']}  (conf={d['conf']:.4f})")
            else:
                print("No text detected.")

            save_json(result_dir / f"{image_path.stem}.json", {
                "image_path": str(image_path),
                "detections": detections,
            })

            vis_path = result_dir / f"{image_path.stem}_vis.png"
            try:
                page_result.save_to_img(str(vis_path))
                print(f"Visualization saved: {vis_path}")
            except Exception as exc:
                print(f"Visualization failed: {exc}")
    finally:
        if hasattr(ocr, "close"):
            ocr.close()


if __name__ == "__main__":
    main()
