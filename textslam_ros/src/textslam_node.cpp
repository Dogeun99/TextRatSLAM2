// textslam_node.cpp
// Phase 3-B-3-β: SLAM instantiation + JSON parsing + sync + TrackMonocular call.
// Publication (ViewTemplate / Odometry) is deferred to Phase 3-B-3-γ.

#include "textslam_ros/textslam_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <utility>

#include <Eigen/Geometry>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>

#include <nlohmann/json.hpp>

// TextSLAM full definitions
#include <system.h>
#include <setting.h>
#include <tracking.h>
#include <frame.h>
#include <map.h>
#include <keyframe.h>

namespace textslam_ros {

TextSlamNode::TextSlamNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("textslam_node", options)
{
  // === Declare parameters ===
  textslam_yaml_path_ = this->declare_parameter<std::string>(
      "textslam_yaml_path", "");
  image_topic_ = this->declare_parameter<std::string>(
      "image_topic", "/camera/image/compressed");
  detections_topic_ = this->declare_parameter<std::string>(
      "detections_topic", "/paddleocr/detections");
  view_template_topic_ = this->declare_parameter<std::string>(
      "view_template_topic", "view_template");
  odom_topic_ = this->declare_parameter<std::string>(
      "odom_topic", "odom");
  topic_root_ = this->declare_parameter<std::string>(
      "topic_root", "");
  use_compressed_image_ = this->declare_parameter<bool>(
      "use_compressed_image", true);
  max_queue_size_ = static_cast<size_t>(
      this->declare_parameter<int>("sync_queue_size", 30));
  expected_max_frames_ = this->declare_parameter<int>(
      "expected_max_frames", 20000);
  sync_slop_seconds_ = this->declare_parameter<double>(
      "sync_slop_seconds", 0.05);

  // === Subscriptions ===
  if (use_compressed_image_) {
    compressed_image_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
        image_topic_, 10,
        std::bind(&TextSlamNode::compressedImageCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(),
                "Subscribed to CompressedImage on '%s'", image_topic_.c_str());
  } else {
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, 10,
        std::bind(&TextSlamNode::imageCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(),
                "Subscribed to Image on '%s'", image_topic_.c_str());
  }

  detections_sub_ = this->create_subscription<std_msgs::msg::String>(
      detections_topic_, 10,
      std::bind(&TextSlamNode::detectionsCallback, this, std::placeholders::_1));
  RCLCPP_INFO(this->get_logger(),
              "Subscribed to detections on '%s'", detections_topic_.c_str());

  // === Publishers (declared; publication deferred to Phase 3-B-3-γ) ===
  std::string vt_full_topic = topic_root_ + "/" + view_template_topic_;
  std::string odom_full_topic = topic_root_ + "/" + odom_topic_;
  view_template_pub_ = this->create_publisher<topological_msgs::msg::ViewTemplate>(
      vt_full_topic, 10);
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
      odom_full_topic, 10);
  RCLCPP_INFO(this->get_logger(),
              "Publishers created: '%s', '%s' (publication starts in Phase 3-B-3-γ)",
              vt_full_topic.c_str(), odom_full_topic.c_str());

  // === Statistics timer ===
  stats_timer_ = this->create_wall_timer(
      std::chrono::seconds(5),
      std::bind(&TextSlamNode::logStatistics, this));

  // === Instantiate TextSLAM ===
  if (textslam_yaml_path_.empty()) {
    RCLCPP_FATAL(this->get_logger(),
                 "Parameter 'textslam_yaml_path' is empty. "
                 "Set it via launch file or ROS2 parameters.");
    throw std::runtime_error("textslam_yaml_path not set");
  }

  {
    std::ifstream f(textslam_yaml_path_);
    if (!f.good()) {
      RCLCPP_FATAL(this->get_logger(),
                   "TextSLAM yaml file not found: %s",
                   textslam_yaml_path_.c_str());
      throw std::runtime_error("textslam_yaml_path file does not exist");
    }
  }

  RCLCPP_INFO(this->get_logger(),
              "Loading TextSLAM setting from %s ...",
              textslam_yaml_path_.c_str());

  // Note: TextSLAM::setting constructor takes std::string& (non-const lvalue ref).
  // Pass our member textslam_yaml_path_ directly.
  setting_ = std::make_unique<TextSLAM::setting>(textslam_yaml_path_);

  RCLCPP_INFO(this->get_logger(),
              "Instantiating TextSLAM::system with expected_max_frames=%d ...",
              expected_max_frames_);
  RCLCPP_INFO(this->get_logger(),
              "(map covisibility matrices: 3 x param_M^2 doubles where param_M = ceil(numfs/scale))");

  slam_ = std::make_unique<TextSLAM::system>(
      setting_->mK, setting_.get(), expected_max_frames_);

  RCLCPP_INFO(this->get_logger(),
              "TextSlamNode (Phase 3-B-3-β) ready. "
              "TrackMonocular will be invoked on synchronized image+detections pairs.");
}

TextSlamNode::~TextSlamNode() = default;

// === Helpers ===

std::vector<Eigen::Matrix<double, 2, 1>>
TextSlamNode::aabbToCorners(double cx, double cy, double w, double h) const {
  // Clockwise: TL, TR, BR, BL (TextSLAM/AttentionOCR convention)
  std::vector<Eigen::Matrix<double, 2, 1>> corners(4);
  corners[0] << std::round(cx - w / 2.0), std::round(cy - h / 2.0);  // TL
  corners[1] << std::round(cx + w / 2.0), std::round(cy - h / 2.0);  // TR
  corners[2] << std::round(cx + w / 2.0), std::round(cy + h / 2.0);  // BR
  corners[3] << std::round(cx - w / 2.0), std::round(cy + h / 2.0);  // BL
  return corners;
}

// === Phase 3-C-fix: OCR text fingerprint helpers ===

size_t TextSlamNode::levenshteinDistance(
    const std::string & a, const std::string & b) const {
  if (a.empty()) return b.size();
  if (b.empty()) return a.size();
  std::vector<std::vector<size_t>> dp(
      a.size() + 1, std::vector<size_t>(b.size() + 1, 0));
  for (size_t i = 0; i <= a.size(); ++i) dp[i][0] = i;
  for (size_t j = 0; j <= b.size(); ++j) dp[0][j] = j;
  for (size_t i = 1; i <= a.size(); ++i) {
    for (size_t j = 1; j <= b.size(); ++j) {
      size_t cost = (a[i - 1] == b[j - 1]) ? 0 : 1;
      dp[i][j] = std::min({
          dp[i - 1][j] + 1,
          dp[i][j - 1] + 1,
          dp[i - 1][j - 1] + cost
      });
    }
  }
  return dp[a.size()][b.size()];
}

bool TextSlamNode::isSimilarText(
    const std::string & a, const std::string & b) const {
  if (a == b) return true;
  if (a.empty() || b.empty()) return false;
  size_t dist = levenshteinDistance(a, b);
  size_t max_len = std::max(a.size(), b.size());
  double ratio = static_cast<double>(dist) / static_cast<double>(max_len);
  return ratio <= levenshtein_max_ratio_;
}

double TextSlamNode::fuzzyJaccard(
    const std::set<std::string> & a,
    const std::set<std::string> & b) const {
  if (a.empty() && b.empty()) return 1.0;
  if (a.empty() || b.empty()) return 0.0;
  size_t intersect_count = 0;
  for (const auto & ta : a) {
    for (const auto & tb : b) {
      if (isSimilarText(ta, tb)) {
        ++intersect_count;
        break;
      }
    }
  }
  size_t union_count = a.size() + b.size() - intersect_count;
  if (union_count == 0) return 0.0;
  return static_cast<double>(intersect_count) /
         static_cast<double>(union_count);
}

int TextSlamNode::findMatchingVtId(
    const std::set<std::string> & current_texts) const {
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

bool TextSlamNode::parseDetectionsJson(
    const std::string & json_payload,
    rclcpp::Time & out_stamp,
    std::vector<std::vector<Eigen::Matrix<double, 2, 1>>> & out_dete,
    std::vector<TextSLAM::TextInfo> & out_mean) const {
  out_dete.clear();
  out_mean.clear();

  nlohmann::json j;
  try {
    j = nlohmann::json::parse(json_payload);
  } catch (const nlohmann::json::parse_error & e) {
    RCLCPP_WARN(this->get_logger(),
                "JSON parse error: %s", e.what());
    return false;
  }

  if (!j.contains("stamp")) {
    return false;
  }
  int32_t sec = j["stamp"].value("sec", 0);
  uint32_t nanosec = j["stamp"].value("nanosec", 0u);
  out_stamp = rclcpp::Time(sec, nanosec, RCL_ROS_TIME);

  if (!j.contains("detections")) {
    return true;  // valid header but empty detections
  }

  for (const auto & d : j["detections"]) {
    double cx = d.value("cx", 0.0);
    double cy = d.value("cy", 0.0);
    double w  = d.value("w",  0.0);
    double h  = d.value("h",  0.0);
    std::string text = d.value("text", "");
    double conf = d.value("conf", 0.0);

    out_dete.push_back(aabbToCorners(cx, cy, w, h));

    TextSLAM::TextInfo ti;
    ti.mean = text;
    ti.score = conf;
    ti.score_semantic = std::numeric_limits<double>::max();
    // lang: 0=eng, 1=cn/한, 2=mixed. SLAM 매칭에 직접 영향 없음 (Phase 2 보고서).
    ti.lang = 0;
    out_mean.push_back(ti);
  }
  return true;
}

// === Callbacks (lock-then-release-then-tryProcess pattern) ===

void TextSlamNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  cv::Mat im;
  try {
    im = cv_bridge::toCvCopy(msg, "bgr8")->image;
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(),
                 "cv_bridge exception: %s", e.what());
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (pending_images_.size() >= max_queue_size_) {
      pending_images_.pop_front();
    }
    pending_images_.push_back({rclcpp::Time(msg->header.stamp), std::move(im)});
    ++image_callback_count_;
  }  // unlock before tryProcessFrame

  tryProcessFrame();
}

void TextSlamNode::compressedImageCallback(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
  cv::Mat im;
  try {
    cv::Mat raw_data(1, static_cast<int>(msg->data.size()), CV_8UC1,
                     const_cast<unsigned char *>(msg->data.data()));
    im = cv::imdecode(raw_data, cv::IMREAD_COLOR);
  } catch (const cv::Exception & e) {
    RCLCPP_ERROR(this->get_logger(),
                 "cv::imdecode exception: %s", e.what());
    return;
  }
  if (im.empty()) {
    RCLCPP_WARN(this->get_logger(), "Decoded image is empty");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (pending_images_.size() >= max_queue_size_) {
      pending_images_.pop_front();
    }
    pending_images_.push_back({rclcpp::Time(msg->header.stamp), std::move(im)});
    ++image_callback_count_;
  }

  tryProcessFrame();
}

void TextSlamNode::detectionsCallback(const std_msgs::msg::String::ConstSharedPtr msg) {
  rclcpp::Time stamp;
  std::vector<std::vector<Eigen::Matrix<double, 2, 1>>> dete_unused;
  std::vector<TextSLAM::TextInfo> mean_unused;
  if (!parseDetectionsJson(msg->data, stamp, dete_unused, mean_unused)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Failed to parse detections JSON; skipping");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (pending_detections_.size() >= max_queue_size_) {
      pending_detections_.pop_front();
    }
    // Store raw payload + accurate stamp; tryProcessFrame re-parses for vDete/vMean.
    pending_detections_.push_back({stamp, msg->data});
    ++detections_callback_count_;
  }

  tryProcessFrame();
}

// === Synchronization + TrackMonocular ===

void TextSlamNode::tryProcessFrame() {
  std::vector<std::vector<Eigen::Matrix<double, 2, 1>>> dete;
  std::vector<TextSLAM::TextInfo> mean;
  cv::Mat im;
  rclcpp::Time img_stamp;

  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    if (pending_images_.empty() || pending_detections_.empty()) {
      return;
    }

    // === Phase 3-B-3-ε: bidirectional sync matching ===
    // Direction A: image-front timestamp → best-fit detection
    rclcpp::Time img_front_t = pending_images_.front().stamp;
    auto best_it_a = pending_detections_.end();
    double best_diff_a = std::numeric_limits<double>::max();
    for (auto it = pending_detections_.begin(); it != pending_detections_.end(); ++it) {
      double diff = std::abs((it->stamp - img_front_t).seconds());
      if (diff < best_diff_a) {
        best_diff_a = diff;
        best_it_a = it;
      }
    }

    // Direction B: detection-front timestamp → best-fit image
    rclcpp::Time det_front_t = pending_detections_.front().stamp;
    auto best_img_it_b = pending_images_.end();
    double best_diff_b = std::numeric_limits<double>::max();
    for (auto it = pending_images_.begin(); it != pending_images_.end(); ++it) {
      double diff = std::abs((it->stamp - det_front_t).seconds());
      if (diff < best_diff_b) {
        best_diff_b = diff;
        best_img_it_b = it;
      }
    }

    bool a_ok = (best_it_a != pending_detections_.end() && best_diff_a <= sync_slop_seconds_);
    bool b_ok = (best_img_it_b != pending_images_.end() && best_diff_b <= sync_slop_seconds_);

    if (!a_ok && !b_ok) {
      // Neither direction matched. Drop only the older front to keep both queues
      // moving (prevents unbounded backlog when stamps are heavily skewed).
      ++sync_no_match_;
      if (img_front_t < det_front_t) {
        pending_images_.pop_front();
      } else {
        pending_detections_.pop_front();
      }
      ++sync_drop_count_;
      return;
    }

    // Prefer the direction with smaller temporal diff.
    bool use_dir_a;
    if (a_ok && b_ok) {
      use_dir_a = (best_diff_a <= best_diff_b);
    } else {
      use_dir_a = a_ok;
    }

    rclcpp::Time det_stamp_unused;
    if (use_dir_a) {
      // image_front + best_it_a
      if (!parseDetectionsJson(best_it_a->json_payload, det_stamp_unused, dete, mean)) {
        pending_detections_.erase(best_it_a);
        return;
      }
      im = pending_images_.front().image;
      img_stamp = pending_images_.front().stamp;
      pending_images_.pop_front();
      pending_detections_.erase(best_it_a);
      ++sync_match_dir_a_;
    } else {
      // best_img_it_b + detection_front
      auto det_it = pending_detections_.begin();
      if (!parseDetectionsJson(det_it->json_payload, det_stamp_unused, dete, mean)) {
        pending_detections_.pop_front();
        return;
      }
      im = best_img_it_b->image;
      img_stamp = best_img_it_b->stamp;
      pending_images_.erase(best_img_it_b);
      pending_detections_.pop_front();
      ++sync_match_dir_b_;
    }
  }  // unlock before SLAM call

  // Phase 3-C-fix: snapshot current OCR texts for KF fingerprinting
  // (used by publishViewTemplateIfKeyframe when a new KF appears)
  {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    last_kf_texts_.clear();
    for (const auto & ti : mean) {
      if (!ti.mean.empty()) {
        last_kf_texts_.insert(ti.mean);
      }
    }
  }

  // === Phase 3-C-pre: OCR text visibility (1s throttle) ===
  if (!mean.empty()) {
    std::string texts_summary;
    size_t n_show = std::min(mean.size(), size_t(5));
    for (size_t i = 0; i < n_show; ++i) {
      std::string t = mean[i].mean;
      std::replace(t.begin(), t.end(), '\n', ' ');
      std::replace(t.begin(), t.end(), '\r', ' ');
      if (t.size() > 30) t = t.substr(0, 30) + "...";
      texts_summary += "\"" + t + "\"";
      if (i + 1 < n_show) texts_summary += ", ";
    }
    if (mean.size() > n_show) {
      texts_summary += " ... (+" + std::to_string(mean.size() - n_show) + " more)";
    }
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "OCR detected %zu text(s): %s",
                         mean.size(), texts_summary.c_str());
  }

  // === Call TrackMonocular outside the lock ===
  ++track_call_count_;
  auto t_start = std::chrono::steady_clock::now();

  TextSLAM::Mat33 K = setting_->mK;  // by-value copy (TrackMonocular takes Mat33&)
  double timestamp_sec = img_stamp.seconds();

  int ret = 1;
  try {
    ret = slam_->TrackMonocular(im, timestamp_sec, K, dete, mean);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(this->get_logger(),
                 "TrackMonocular threw exception: %s", e.what());
    ret = 1;
  }

  auto t_end = std::chrono::steady_clock::now();
  last_track_call_duration_ms_ =
      std::chrono::duration<double, std::milli>(t_end - t_start).count();

  if (ret == 0) {
    ++track_success_count_;
  } else {
    ++track_error_count_;
  }

  // Update tracking state for stats (read-only; safe outside lock)
  last_tracking_state_ = static_cast<int>(slam_->GetTracking()->mState);

  // === Phase 3-B-3-γ: conditional publication (OK state only) ===
  publishOdometry(img_stamp);

  // === Phase 3-D-2-indoor-A-FIX-4-VT BEGIN ===
  // 정정 의도: LOST state 동안에도 caller 가 last_kf_count_ 를 매 frame 갱신해서
  //   OK 회복 시점에 cur_kf_count == prev_kf_count 가 되어 new_kf 검출 누락 발생.
  // 정정 안: OK frame 만 last_kf_count_ 갱신 (LOST/outlier 동안 stale 유지).
  // 알고리즘 핵심 (sync / vt_id 매핑 / fingerprint / per-frame republish / odom finite diff)
  //   모두 미수정. *bridge 의 KF detection timing* 만 정정.
  uint64_t prev_kf = last_kf_count_;
  publishViewTemplateIfKeyframe(prev_kf);
  constexpr int OK_VALUE_FIX4 = 2;
  if (last_tracking_state_ == OK_VALUE_FIX4 && !last_was_outlier_) {
    last_kf_count_ = static_cast<uint64_t>(slam_->GetMap()->KeyFramesInMap());
  }
  // LOST 또는 outlier frame: last_kf_count_ stale 유지 → 다음 OK 회복 시 검출.
  // === Phase 3-D-2-indoor-A-FIX-4-VT END ===
}

void TextSlamNode::publishOdometry(const rclcpp::Time & stamp) {
  // Phase 3-D-2-indoor-A-FIX-3: reset outlier flag at the start of every frame.
  last_was_outlier_ = false;

  // OK_VALUE = 2 (TextSLAM/src/tracking.h:48 verbatim: "OK=2,")
  constexpr int OK_VALUE = 2;
  if (last_tracking_state_ != OK_VALUE) {
    ++skipped_publish_not_ok_;
    return;
  }
  if (!slam_) return;
  auto * tracking = slam_->GetTracking();
  if (!tracking) return;

  const auto & frame = tracking->cfCurrentFrame;

  // === Phase 3-D-2-indoor-A-FIX-3-DIAG REVERT BEGIN ===
  // 본 Phase 는 진단 only — Outlier rejection 비활성화 (if (false) wrap).
  // outlier_count_ 멤버는 진단 카운터로 유지하되 본 블록은 절대 실행 안 됨.
  // 동시에 jump_speed 만 *계산* 해서 진단 logging 으로 출력 (publish 동작 미변경).
  Eigen::Vector3d pos_world(frame.mtwc(0), frame.mtwc(1), frame.mtwc(2));
  Eigen::Matrix3d R_cur = frame.mRwc;

  // === Phase 3-D-2-indoor-A-FIX-6-ODOM-BRIDGE BEGIN ===
  // TextSLAM 발산 pose (norm > max_reasonable_pose_) 거름 — bridge robustness.
  // 알고리즘 핵심 영역 (sync / vt_id / fingerprint / per-frame republish / odom finite diff) 미수정.
  double pose_magnitude = pos_world.norm();
  if (pose_magnitude > max_reasonable_pose_) {
    ++diverged_pose_count_;
    last_was_outlier_ = true;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Diverged pose: norm=%.2f m > %.2f (count=%zu)",
                         pose_magnitude, max_reasonable_pose_, diverged_pose_count_);
    return;  // odom + view_template 모두 skip
  }
  // === Phase 3-D-2-indoor-A-FIX-6-ODOM-BRIDGE END ===
  double diag_jump_speed = -1.0;
  if (has_prev_odom_state_) {
    double dt_check = (stamp - prev_odom_stamp_).seconds();
    if (dt_check > 1e-6) {
      diag_jump_speed = (pos_world - prev_odom_pos_).norm() / dt_check;
    }
  }
  if (false) {  // FIX-3-DIAG: Outlier rejection 비활성 (코드 보존)
    if (has_prev_odom_state_) {
      double dt_check = (stamp - prev_odom_stamp_).seconds();
      if (dt_check > 1e-6) {
        double jump_speed = (pos_world - prev_odom_pos_).norm() / dt_check;
        if (jump_speed > max_reasonable_speed_) {
          ++outlier_count_;
          last_was_outlier_ = true;
          RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                               "Outlier rejected: jump_speed=%.2f m/s > %.2f (count=%zu)",
                               jump_speed, max_reasonable_speed_, outlier_count_);
          prev_odom_pos_ = pos_world;
          prev_odom_R_ = R_cur;
          prev_odom_stamp_ = stamp;
          return;
        }
      }
    }
  }
  // === Phase 3-D-2-indoor-A-FIX-3-DIAG REVERT END ===

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";

  // Translation (Mat31 = Eigen::Matrix<double,3,1>)
  odom.pose.pose.position.x = pos_world.x();
  odom.pose.pose.position.y = pos_world.y();
  odom.pose.pose.position.z = pos_world.z();

  // Rotation (Mat33 = Eigen::Matrix<double,3,3>) → quaternion
  Eigen::Quaterniond q(R_cur);
  q.normalize();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();
  odom.pose.pose.orientation.w = q.w();

  // Phase 3-D-2-indoor-A-FIX: finite-difference twist so ratslam_pc/em can integrate.
  // ratslam reads only twist.linear.x (vtrans) and twist.angular.z (vrot).
  if (has_prev_odom_state_) {
    double dt = (stamp - prev_odom_stamp_).seconds();
    if (dt > 1e-6) {
      Eigen::Vector3d delta_world = pos_world - prev_odom_pos_;
      // Express linear motion in body frame.
      Eigen::Vector3d delta_body = prev_odom_R_.transpose() * delta_world;
      Eigen::Matrix3d R_rel = prev_odom_R_.transpose() * R_cur;
      Eigen::AngleAxisd aa(R_rel);
      // === Phase 25-FIX-FRAME BEGIN ===
      // Phase 23 vtrans × 1.8073 revert (잘못된 방향 정정 영역 제거).
      // Phase 24 진단 결과:
      //   P22 RobotPose 224초 동안 19° 회전 (TextSLAM frontend vrot 정상 다만 격자 미반영)
      //   TextSLAM position.Z abs_mean 3.10m (실내 도보 비정상) → OpenCV camera frame 강한 증거
      //   linear.x/y/z 중 X 만 publish (Y/Z 미설정), angular.x/y/z 중 Z 만 publish
      // 정정: textslam_node 의 vtrans/vrot 추출 영역 의 frame convention 정정.
      //   TextSLAM = OpenCV camera frame (X right, Y down, Z forward) 정합 가설.
      //   delta_body.x() = camera right (이전 잘못, "forward" 주석과 불일치)
      //   → delta_body.z() = camera forward (= ROS X forward 정합)
      //   aa.axis().z() = camera Z axis 회전 (= roll, "yaw rate" 주석과 불일치)
      //   → -aa.axis().y() = camera Y down 축 회전 (= ROS Z up yaw, sign 반전)
      // 정정 영역 = textslam_node.cpp 의 vtrans/vrot 계산 영역 만.
      // TextSLAM lib + paddleocr_ros + OpenRatSLAM2 + yaml + Phase 20 정정 모두 유지.
      double vtrans = delta_body.z() / dt;  // OpenCV Z = forward (= ROS X)
      double yaw_delta = -aa.angle() * aa.axis().y();  // OpenCV Y down → ROS Z up yaw
      double vrot = yaw_delta / dt;
      odom.twist.twist.linear.x = vtrans;
      odom.twist.twist.angular.z = vrot;
      // === Phase 25-FIX-FRAME END ===
    }
  }
  prev_odom_pos_ = pos_world;
  prev_odom_R_ = R_cur;
  prev_odom_stamp_ = stamp;
  has_prev_odom_state_ = true;

  odom_pub_->publish(odom);
  ++published_odom_count_;

  // Phase 3-C-pre: 1초 throttle Odom 진행 상황 가시화
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                       "Published Odometry #%zu pos=(%.3f, %.3f, %.3f)",
                       published_odom_count_,
                       odom.pose.pose.position.x,
                       odom.pose.pose.position.y,
                       odom.pose.pose.position.z);

  // Phase 3-D-2-indoor-A-FIX-3-DIAG: per-publish verbatim 진단 (모든 publish 출력).
  // publish 동작 직후 RCLCPP_INFO 만 추가 — 동작 미변경.
  RCLCPP_INFO(this->get_logger(),
              "DIAG_ODOM #%zu stamp=%.6f pos=(%.4f,%.4f,%.4f) "
              "vtrans=%.4f vrot=%.4f jump_speed=%.3f",
              published_odom_count_, stamp.seconds(),
              odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z,
              odom.twist.twist.linear.x, odom.twist.twist.angular.z,
              diag_jump_speed);
}

void TextSlamNode::publishViewTemplateIfKeyframe(uint64_t prev_kf_count) {
  constexpr int OK_VALUE = 2;
  if (last_tracking_state_ != OK_VALUE) {
    return;  // skip_not_ok 카운트는 publishOdometry 측에서 이미 증가
  }
  // Phase 3-D-2-indoor-A-FIX-3: outlier rejected by publishOdometry → vt 발행도 skip.
  if (last_was_outlier_) {
    return;
  }
  if (!slam_) return;
  auto * map = slam_->GetMap();
  if (!map) return;

  uint64_t cur_kf_count = static_cast<uint64_t>(map->KeyFramesInMap());
  bool new_kf = (cur_kf_count > prev_kf_count);

  // Phase 3-D-2-indoor-A-FIX: on a new KF, run fingerprint matching / vt_id
  // allocation (algorithm preserved). The resulting vt_id is then used both for
  // this frame and for every subsequent OK frame until the next new KF — this
  // mirrors bridge_node, which republishes _last_template_id every image frame
  // so ratslam_pc receives template stimulation at frame rate, not KF rate.
  if (new_kf) {
    auto kfs = map->GetAllKeyFrame();
    if (kfs.empty()) return;
    auto * kf = kfs.back();
    if (!kf) return;

    // Phase 3-B-3-ζ + 3-C-fix: ratslam_pc enforces sequential vt.current_id starting from 0.
    // TextSLAM's kf->mnId is sparse, so map it to a sequential vt_id.
    // Phase 3-C-fix: also try OCR text fingerprint matching to detect loop closure
    // (TextSLAM's internal loopClosing does not propagate via KeyFramesInMap()).
    unsigned long textslam_kf_id = kf->mnId;

    // Snapshot current KF's OCR text fingerprint (set by tryProcessFrame just before)
    std::set<std::string> current_texts;
    {
      std::lock_guard<std::mutex> lock(sync_mutex_);
      current_texts = last_kf_texts_;
    }

    uint32_t vt_id;
    int matched_vt_id = findMatchingVtId(current_texts);

    if (matched_vt_id >= 0) {
      // Loop closure detected via OCR text fingerprint match — reuse existing vt_id
      vt_id = static_cast<uint32_t>(matched_vt_id);
      kf_id_to_vt_id_[textslam_kf_id] = vt_id;
      ++fingerprint_match_count_;
      RCLCPP_INFO(this->get_logger(),
                  "Loop closure detected! Reusing vt_id=%u for new KF id=%lu "
                  "(matched fingerprint with %zu texts)",
                  vt_id, textslam_kf_id, current_texts.size());
    } else {
      // No fingerprint match — fall back to per-KF sequential vt_id
      auto map_it = kf_id_to_vt_id_.find(textslam_kf_id);
      if (map_it != kf_id_to_vt_id_.end()) {
        vt_id = map_it->second;
      } else {
        vt_id = next_vt_id_;
        kf_id_to_vt_id_[textslam_kf_id] = vt_id;
        ++next_vt_id_;
        ++fingerprint_new_count_;
      }
      // Store fingerprint for future matching (only if has enough texts)
      if (current_texts.size() >= min_text_count_) {
        kf_fingerprints_.push_back({textslam_kf_id, vt_id, current_texts});
      }
    }

    last_vt_id_ = vt_id;
    has_last_vt_id_ = true;

    RCLCPP_INFO(this->get_logger(),
                "New KF: vt_id=%u (TextSLAM kf_id=%lu, kf_count=%lu)",
                vt_id, textslam_kf_id, cur_kf_count);
  }

  // No vt_id yet (no KF has ever been produced) — wait for the first KF.
  if (!has_last_vt_id_) return;

  topological_msgs::msg::ViewTemplate vt;
  vt.header.stamp = this->now();
  vt.current_id = last_vt_id_;

  // === Phase 20-FIX-RELATIVE-RAD BEGIN ===
  // Phase 17/19 진단: vt.relative_rad = 0 → ratslam Experience Map 의 graph correction
  // link constraint 영역 부재 → 모든 노드 회전 영역 부재 → 직선 trajectory (X/Y 0.040).
  // 정정: vt_id 별 첫 관측 yaw 를 저장 + 이후 관측 시 delta yaw 영역 publish.
  // prev_odom_R_ = 가장 최근 OK frame 의 world→camera 회전 영역 (publishOdometry update).
  double _phase20_yaw_now = std::atan2(prev_odom_R_(1, 0), prev_odom_R_(0, 0));
  double _phase20_relrad = 0.0;
  auto _phase20_it = phase20_first_yaw_map_.find(last_vt_id_);
  if (_phase20_it == phase20_first_yaw_map_.end()) {
    // first observation of this vt_id → store yaw, relative_rad = 0
    phase20_first_yaw_map_[last_vt_id_] = _phase20_yaw_now;
    _phase20_relrad = 0.0;
  } else {
    // delta yaw, wrap to [-pi, pi]
    _phase20_relrad = _phase20_yaw_now - _phase20_it->second;
    while (_phase20_relrad > M_PI) _phase20_relrad -= 2.0 * M_PI;
    while (_phase20_relrad < -M_PI) _phase20_relrad += 2.0 * M_PI;
  }
  vt.relative_rad = _phase20_relrad;
  // === Phase 20-FIX-RELATIVE-RAD END ===

  view_template_pub_->publish(vt);
  ++published_view_template_count_;

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                       "Published ViewTemplate #%zu vt_id=%u (per-frame republish)",
                       published_view_template_count_, last_vt_id_);

  // Phase 3-D-2-indoor-A-FIX-3-DIAG: per-publish verbatim 진단.
  RCLCPP_INFO(this->get_logger(),
              "DIAG_VT #%zu stamp=%.6f current_id=%u relative_rad=%.3f "
              "is_new_kf=%d kfs=%lu fp_size=%zu",
              published_view_template_count_, vt.header.stamp.sec + vt.header.stamp.nanosec * 1e-9,
              vt.current_id, vt.relative_rad,
              new_kf ? 1 : 0, cur_kf_count, kf_fingerprints_.size());
}

void TextSlamNode::logStatistics() {
  std::lock_guard<std::mutex> lock(sync_mutex_);
  long unsigned int kfs = slam_ ? slam_->GetMap()->KeyFramesInMap() : 0;
  RCLCPP_INFO(this->get_logger(),
              "Stats: img_cb=%zu, det_cb=%zu, "
              "img_q=%zu, det_q=%zu, drop=%zu | "
              "match_a=%zu, match_b=%zu, no_match=%zu | "
              "track=%zu (ok=%zu, err=%zu), state=%d, dur=%.1fms | "
              "pub_vt=%zu, pub_odom=%zu, skip_not_ok=%zu, outlier=%zu, divg=%zu, kfs=%lu | "
              "fp_match=%zu, fp_new=%zu, fp_size=%zu",
              image_callback_count_, detections_callback_count_,
              pending_images_.size(), pending_detections_.size(), sync_drop_count_,
              sync_match_dir_a_, sync_match_dir_b_, sync_no_match_,
              track_call_count_, track_success_count_, track_error_count_,
              last_tracking_state_, last_track_call_duration_ms_,
              published_view_template_count_, published_odom_count_,
              skipped_publish_not_ok_, outlier_count_, diverged_pose_count_, kfs,
              fingerprint_match_count_, fingerprint_new_count_,
              kf_fingerprints_.size());
}

}  // namespace textslam_ros

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<textslam_ros::TextSlamNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
