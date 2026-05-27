// textslam_node.hpp
// TextSLAM frontend wrapper for OpenRatSLAM2 backend.
// Phase 3-B-3-α: ROS2 callbacks + synchronization queues.
// SLAM invocation arrives in Phase 3-B-3-β.

#ifndef TEXTSLAM_ROS__TEXTSLAM_NODE_HPP_
#define TEXTSLAM_ROS__TEXTSLAM_NODE_HPP_

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>
#include <nav_msgs/msg/odometry.hpp>

// TextSLAM (forward declarations to keep header light)
namespace TextSLAM {
class system;
class setting;
struct TextInfo;
}

// topological_msgs (OpenRatSLAM2)
#include <topological_msgs/msg/view_template.hpp>

namespace textslam_ros {

struct PendingImage {
  rclcpp::Time stamp;
  cv::Mat image;
};

struct PendingDetections {
  rclcpp::Time stamp;
  std::string json_payload;  // raw JSON string; parsed in Phase 3-B-3-β
};

// Phase 3-C-fix: KF text fingerprint for OCR-based view_template re-matching.
// Stores the set of OCR-recognized text strings per TextSLAM keyframe.
// Used to detect loop closure when the same texts are seen again,
// which TextSLAM's internal loopClosing does not propagate via KeyFramesInMap().
struct KfFingerprint {
  unsigned long textslam_kf_id;
  uint32_t vt_id;
  std::set<std::string> texts;  // unique OCR texts in this KF's frame
};

class TextSlamNode : public rclcpp::Node {
public:
  explicit TextSlamNode(const rclcpp::NodeOptions & options);
  ~TextSlamNode() override;

private:
  // ROS2 callbacks
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void compressedImageCallback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg);
  void detectionsCallback(const std_msgs::msg::String::ConstSharedPtr msg);

  // Synchronization & TextSLAM invocation (Phase 3-B-3-β)
  void tryProcessFrame();

  // ViewTemplate generation (Phase 3-B-3-γ)
  void publishViewTemplateIfKeyframe(uint64_t prev_kf_count);

  // Odometry publication (Phase 3-B-3-γ)
  void publishOdometry(const rclcpp::Time & stamp);

  // Statistics (3-B-3-α verification)
  void logStatistics();

  // JSON parsing helpers (Phase 3-B-3-β)
  bool parseDetectionsJson(
      const std::string & json_payload,
      rclcpp::Time & out_stamp,
      std::vector<std::vector<Eigen::Matrix<double, 2, 1>>> & out_dete,
      std::vector<TextSLAM::TextInfo> & out_mean) const;

  std::vector<Eigen::Matrix<double, 2, 1>> aabbToCorners(
      double cx, double cy, double w, double h) const;

  // Phase 3-C-fix: OCR text fingerprint helpers
  size_t levenshteinDistance(const std::string & a, const std::string & b) const;
  bool isSimilarText(const std::string & a, const std::string & b) const;
  double fuzzyJaccard(const std::set<std::string> & a,
                      const std::set<std::string> & b) const;
  int findMatchingVtId(const std::set<std::string> & current_texts) const;

  // Subscriptions / publications
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr detections_sub_;
  rclcpp::Publisher<topological_msgs::msg::ViewTemplate>::SharedPtr view_template_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // TextSLAM core (Phase 3-B-3-β에서 인스턴스화)
  std::unique_ptr<TextSLAM::system> slam_;
  std::unique_ptr<TextSLAM::setting> setting_;

  // Frame synchronization buffers
  std::mutex sync_mutex_;
  std::deque<PendingImage> pending_images_;
  std::deque<PendingDetections> pending_detections_;
  size_t max_queue_size_ = 30;

  // Polling state for keyframe detection (Phase 3-B-3-β)
  uint64_t last_kf_count_ = 0;

  // Parameters (loaded from ROS2 parameters)
  std::string textslam_yaml_path_;
  std::string image_topic_;
  std::string detections_topic_;
  std::string view_template_topic_;
  std::string odom_topic_;
  std::string topic_root_;
  bool use_compressed_image_ = false;

  // Callback statistics (3-B-3-α verification)
  size_t image_callback_count_ = 0;
  size_t detections_callback_count_ = 0;
  rclcpp::TimerBase::SharedPtr stats_timer_;

  // SLAM call statistics (Phase 3-B-3-β)
  size_t track_call_count_ = 0;
  size_t track_success_count_ = 0;
  size_t track_error_count_ = 0;
  size_t sync_drop_count_ = 0;
  int last_tracking_state_ = -1;  // -1 = no call yet
  double last_track_call_duration_ms_ = 0.0;

  // Synchronization parameters
  double sync_slop_seconds_ = 0.05;
  int expected_max_frames_ = 20000;

  // Publication statistics (Phase 3-B-3-γ)
  size_t skipped_publish_not_ok_ = 0;
  size_t published_view_template_count_ = 0;
  size_t published_odom_count_ = 0;

  // Phase 3-D-2-indoor-A-FIX: odom twist finite-difference state
  // ratslam_pc/em consume twist.linear.x (vtrans) and twist.angular.z (vrot);
  // TextSLAM emits absolute pose only, so derive twist between consecutive OK frames.
  bool has_prev_odom_state_ = false;
  Eigen::Vector3d prev_odom_pos_{0.0, 0.0, 0.0};
  Eigen::Matrix3d prev_odom_R_ = Eigen::Matrix3d::Identity();
  rclcpp::Time prev_odom_stamp_;

  // Phase 3-D-2-indoor-A-FIX: per-frame view_template publish state
  // bridge_node publishes ViewTemplate every image frame reusing _last_template_id;
  // textslam_node now mirrors that to give ratslam_pc sufficient stimulation,
  // while keeping the new-KF path that updates vt_id via fingerprint matching.
  bool has_last_vt_id_ = false;
  uint32_t last_vt_id_ = 0;

  // Phase 3-D-2-indoor-A-FIX-3: outlier rejection (bridge robustness).
  // LOST 후 relocalization 의 임의 pose jump 가 ratslam 의 path integration 을
  // 오염시키지 않도록, 인간 보행 속도 초과 (>3 m/s) frame 의 odom + view_template
  // 발행을 skip. 알고리즘 핵심 (sync / vt_id / fingerprint / per-frame republish) 미수정.
  bool last_was_outlier_ = false;
  size_t outlier_count_ = 0;
  double max_reasonable_speed_ = 50.0;  // m/s (관대한 outlier 제거, FIX-3 시도 (e) 확정)

  // Phase 3-D-2-indoor-A-FIX-6-ODOM-BRIDGE: pose magnitude check (bridge robustness).
  // TextSLAM monocular SLAM 의 발산 (norm > 100m) pose 거름.
  // DIAG: Seq_01 last pose norm 2170m, Seq_03 #10 pos norm ~1500m.
  // 알고리즘 핵심 (sync / vt_id / fingerprint / per-frame republish / odom finite diff) 미수정.
  size_t diverged_pose_count_ = 0;
  double max_reasonable_pose_ = 500.0;  // m, FIX-6 시도 2: 100→500 (1차 100m 너무 공격적)

  // Bidirectional sync statistics (Phase 3-B-3-ε)
  size_t sync_match_dir_a_ = 0;   // image-front-driven matches
  size_t sync_match_dir_b_ = 0;   // detection-front-driven matches
  size_t sync_no_match_ = 0;       // neither direction matched within slop

  // Phase 3-B-3-ζ: ViewTemplate ID mapping
  // ratslam_pc requires sequential vt.current_id starting from 0,
  // but TextSLAM's keyframe mnId is sparse (e.g., 1, 3, 24, ...).
  // Maintain a mapping to satisfy ratslam_pc's assertion while
  // preserving loop-closure behavior (same KF re-publishes get same vt_id).
  std::map<unsigned long, uint32_t> kf_id_to_vt_id_;
  uint32_t next_vt_id_ = 0;

  // Phase 3-C-fix: OCR text fingerprint-based loop closure
  std::vector<KfFingerprint> kf_fingerprints_;
  std::set<std::string> last_kf_texts_;  // OCR texts from most recent tryProcessFrame

  // === Phase 20-FIX-RELATIVE-RAD ===
  // ratslam Experience Map graph correction = relative_rad 영역 link constraint 영역.
  // Phase 17 영역: vt.relative_rad = 0 (line 722) → 모든 노드 회전 영역 부재 → 직선 trajectory.
  // 정정: vt_id 별 첫 관측 yaw 저장 + 이후 관측 시 delta yaw 계산.
  std::map<uint32_t, double> phase20_first_yaw_map_;
  double fuzzy_threshold_ = 0.3;  // Phase 3-D-2-indoor-A-FIX-5-FP: 0.4 → 0.3
  double levenshtein_max_ratio_ = 0.3;
  size_t min_text_count_ = 2;
  size_t fingerprint_match_count_ = 0;   // vt_id reused (loop closure detected)
  size_t fingerprint_new_count_ = 0;     // new vt_id assigned (no match)
};

}  // namespace textslam_ros

#endif  // TEXTSLAM_ROS__TEXTSLAM_NODE_HPP_
