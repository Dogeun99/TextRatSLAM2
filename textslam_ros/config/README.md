# Adding a new dataset

Each dataset is supported by **two yaml files + one launch file**, with no
changes to `textslam_node.cpp` required.

```
config/
├── <dataset>.yaml             ← ROS2 parameters (textslam_node)
├── <dataset>_textslam.yaml    ← TextSLAM cv::FileStorage YAML 1.0 (camera + Fps)
launch/
└── <dataset>.launch.py        ← copy of kaist_urban30.launch.py with config name change
```

## Steps

1. **Create `<dataset>.yaml`** with the topic/sync block:
   - `image_topic`, `image_is_compressed`
   - `detections_topic` (default: `/paddleocr/detections`)
   - `view_template_topic`, `odom_topic`, `publish_odom`
   - `textslam_yaml_path` — absolute path to the file in step 2
   - `expected_max_frames` — 1.5× the number of frames in your sequence (Phase 3-A N2-γ)
   - `sync_queue_size`, `sync_slop_seconds`
   - frame_ids: `odom_frame_id`, `base_frame_id`, `camera_frame_id`

2. **Create `<dataset>_textslam.yaml`** (cv::FileStorage YAML 1.0):
   - First line must be exactly: `%YAML:1.0`
   - Required fields:
     - `Exp name: <int>`  (0..3, see TextSLAM/yaml/*.yaml)
     - `Exp noText: <int>` (0=text+scene, 1=scene only)
     - `Exp read path: <string>` — dummy path (unused in ROS2 streaming)
     - `Exp read list: <string>` — dummy name (unused in ROS2 streaming)
     - `Camera.fx`, `.fy`, `.cx`, `.cy` (double)
     - `Camera.k1`, `.k2`, `.p1`, `.p2`, `.k3` (double, plumb_bob)
     - `Camera.fps` (double)
     - `Camera.RGB` (int, 0=BGR, 1=RGB)
     - `Camera.height`, `.width` (int)

3. **Create `launch/<dataset>.launch.py`** by copying `kaist_urban30.launch.py`
   and changing the config filename.

4. **Run**:
   ```bash
   ros2 launch textslam_ros <dataset>.launch.py
   ```

## Topic conventions

`textslam_node` publishes:
- `view_template_topic` (default `/view_template`, topological_msgs/ViewTemplate) —
  emitted once per new TextSLAM keyframe (polled via `system->GetMap()->KeyFramesInMap()`).
- `odom_topic` (default `/odom`, nav_msgs/Odometry) —
  derived from `slam->GetTracking()->cfCurrentFrame.mTwc` after every TrackMonocular call.

`textslam_node` subscribes:
- `image_topic` (sensor_msgs/Image or sensor_msgs/CompressedImage)
- `detections_topic` (std_msgs/String JSON, see `paddleocr_ros/ocr_node.py` schema)

## Compatibility notes

- `textslam_node` and `paddleocr_ros/bridge_node` both publish to `/view_template`.
  **Never run both simultaneously.** Either run textslam_node alone, or run
  paddleocr_ros without bridge_node.
- ratslam (`rolling_ws_1/install/ratslam`) is the consumer of `/view_template`
  and `/odom`. Topic_root parameter (default empty) prefixes both topics if set.
