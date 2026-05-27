#!/usr/bin/env python3
"""Common utility functions for PaddleOCR processing."""

import json
from pathlib import Path


def ensure_serializable(value):
    """Convert numpy arrays and Path objects to JSON-serializable types."""
    if hasattr(value, "tolist"):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, (list, tuple)):
        return [ensure_serializable(item) for item in value]
    if isinstance(value, dict):
        return {key: ensure_serializable(item) for key, item in value.items()}
    return value


def get_result_payload(result_obj):
    """Extract the raw dict payload from a PaddleOCR result object."""
    if hasattr(result_obj, "res"):
        container = result_obj.res
        if isinstance(container, dict):
            return container
    if isinstance(result_obj, dict):
        return result_obj
    try:
        return dict(result_obj)
    except Exception:
        return {}


def extract_detections(result_obj, image_path):
    """Return a list of detection dicts from a PaddleOCR result object."""
    payload = get_result_payload(result_obj)
    rec_texts = ensure_serializable(payload.get("rec_texts", []))
    rec_scores = ensure_serializable(payload.get("rec_scores", []))
    bboxes = ensure_serializable(
        payload.get("rec_polys", payload.get("dt_polys", []))
    )

    detections = []
    for text, score, bbox in zip(rec_texts, rec_scores, bboxes):
        detections.append(
            {
                "text": text,
                "conf": float(score),
                "bbox": bbox,
                "image_path": str(image_path),
            }
        )
    return detections


def save_json(path, payload):
    """Write a dict to a JSON file with UTF-8 encoding."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )


def get_project_root():
    """Return the project root directory (parent of paddleocr_ros package)."""
    return Path(__file__).resolve().parent.parent


def setup_paddle_env():
    """Set PaddleX environment variables to use project-local models."""
    import os

    project_root = get_project_root()
    model_dir = str(project_root / "models")
    os.environ.setdefault("PADDLE_OCR_BASE_DIR", model_dir)
    os.environ.setdefault("PADDLE_PDX_CACHE_HOME", model_dir)
    os.environ.setdefault("PADDLE_PDX_DISABLE_MODEL_SOURCE_CHECK", "True")
