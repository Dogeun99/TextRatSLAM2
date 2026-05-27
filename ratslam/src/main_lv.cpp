// Copyright (C) 2012 David Ball, Scott Heath, Michael Milford, Gordon Wyeth
//
// This file is part of openRatSLAM, ported for ROS 2.
//
// ============================================================================
// [Local View Match 노드 — RatSLAM 파이프라인의 "장소 재인식" 담당]
//
// 역할:
//   현재 카메라 이미지를 저해상도 1D 템플릿으로 압축한 뒤,
//   기존에 저장된 템플릿들과 비교하여 "지금 본 장면이 이전에 방문한 장소인가?"를 판단한다.
//   이것이 RatSLAM에서의 loop closure (장소 재인식) 메커니즘이다.
//
// 동작 원리:
//   1) 입력 이미지를 ROI(image_crop_*)로 자르고 template_x_size × template_y_size로 리사이즈
//   2) 열 방향 평균으로 1D intensity profile 생성 (vt_panoramic=1이면 파노라마 처리)
//   3) 기존 템플릿과 shift-match 비교 (SAD, Sum of Absolute Difference)
//      - 최소 SAD가 vt_match_threshold 이하 → 기존 장소로 재인식 (loop closure)
//      - 이상 → 새 템플릿 생성 (새로운 장소)
//   4) 매칭된(또는 새로 만든) template ID와 shift로부터 계산한 상대 회전값(relative_rad)을
//      /view_template 토픽으로 publish
//
// 데이터 흐름:
//   /camera/image/compressed  ──▶  [이 노드]  ──▶  /view_template
//                                                     ↓
//                                              main_pc가 구독
//                                     (Pose Cell에 장소 재인식 결과 주입)
// ============================================================================

#include <iostream>
#include <memory>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <topological_msgs/msg/view_template.hpp>

#include "ratslam/local_view_match.h"
#include "ratslam/utils.h"

//#if HAVE_IRRLICHT
#include "graphics/local_view_scene.h"
ratslam::LocalViewScene * lvs = nullptr;
bool use_graphics;
//#endif

using namespace ratslam;

class RatSLAMViewTemplate : public rclcpp::Node
{
public:
  RatSLAMViewTemplate()
  : Node("ratslam_view_template")
  {
    RCLCPP_INFO(this->get_logger(), "openRatSLAM Copyright (C) 2012 David Ball and Scott Heath");
    RCLCPP_INFO(this->get_logger(), "RatSLAM algorithm by Michael Milford and Gordon Wyeth");
    RCLCPP_INFO(
      this->get_logger(), "Distributed under the GNU GPL v3, see the included license file.");

    // Leitura dos parâmetros do ROS 2
    std::string topic_root;
    this->declare_parameter<std::string>("topic_root", "");
    this->get_parameter("topic_root", topic_root);

    // Local View Match는 현재 이미지를 저차원 템플릿으로 바꿔
    // "지금 본 장면이 기존 장소와 같은가?"를 판단하는 역할을 한다.
    //
    // 주요 파라미터 설명:
    //   vt_match_threshold    — SAD가 이 값 이하이면 "같은 장소"로 판정 (낮을수록 엄격)
    //   vt_shift_match        — 비교 시 profile을 좌/우로 최대 몇 칸 shift 할지 (회전 보상 범위)
    //   vt_step_match         — shift 비교 간격 (클수록 빠르지만 해상도↓)
    //   vt_panoramic          — 1이면 파노라마 이미지로 취급 (wrap-around shift)
    //   template_x/y_size     — 최종 저해상도 템플릿 크기
    //   image_crop_*          — 이미지에서 실제로 사용할 ROI 범위
    //   vt_patch_normalisation — 패치 정규화 활성화 여부 (조명 변화 보상)
    double vt_min_patch_normalisation_std;
    int vt_patch_normalisation;
    double vt_normalisation;
    int vt_shift_match, vt_step_match;
    int vt_panoramic;
    double vt_match_threshold;
    bool vt_threshold_condition;
    int template_x_size, template_y_size;
    int image_crop_x_min, image_crop_x_max;
    int image_crop_y_min, image_crop_y_max;
    int vt_window_width, vt_window_height;
    bool enable;

    this->declare_parameter<double>("vt_min_patch_normalisation_std", 0.0);
    this->get_parameter("vt_min_patch_normalisation_std", vt_min_patch_normalisation_std);
    this->declare_parameter<int>("vt_patch_normalisation", 0);
    this->get_parameter("vt_patch_normalisation", vt_patch_normalisation);
    this->declare_parameter<double>("vt_normalisation", 0.0);
    this->get_parameter("vt_normalisation", vt_normalisation);
    this->declare_parameter<int>("vt_shift_match", 25);
    this->get_parameter("vt_shift_match", vt_shift_match);
    this->declare_parameter<int>("vt_step_match", 5);
    this->get_parameter("vt_step_match", vt_step_match);
    this->declare_parameter<int>("vt_panoramic", 0);
    this->get_parameter("vt_panoramic", vt_panoramic);
    this->declare_parameter<double>("vt_match_threshold", 0.03);
    this->get_parameter("vt_match_threshold", vt_match_threshold);
    this->declare_parameter<bool>("vt_threshold_condition", true);
    this->get_parameter("vt_threshold_condition", vt_threshold_condition);
    this->declare_parameter<int>("image_crop_x_min", 0);
    this->get_parameter("image_crop_x_min", image_crop_x_min);
    this->declare_parameter<int>("image_crop_x_max", -1);
    this->get_parameter("image_crop_x_max", image_crop_x_max);
    this->declare_parameter<int>("image_crop_y_min", 0);
    this->get_parameter("image_crop_y_min", image_crop_y_min);
    this->declare_parameter<int>("image_crop_y_max", -1);
    this->get_parameter("image_crop_y_max", image_crop_y_max);
    this->declare_parameter<int>("template_x_size", 1);
    this->get_parameter("template_x_size", template_x_size);
    this->declare_parameter<int>("template_y_size", 1);
    this->get_parameter("template_y_size", template_y_size);

    this->declare_parameter<bool>("enable", true);
    this->get_parameter("enable", enable);
    this->declare_parameter<int>("vt_window_width", 640);
    this->get_parameter("vt_window_width", vt_window_width);
    this->declare_parameter<int>("vt_window_height", 480);
    this->get_parameter("vt_window_height", vt_window_height);

    lv_ = std::make_unique<ratslam::LocalViewMatch>(
      vt_min_patch_normalisation_std, vt_patch_normalisation, vt_normalisation, vt_shift_match,
      vt_step_match, vt_panoramic, vt_match_threshold, vt_threshold_condition, template_x_size,
      template_y_size, image_crop_x_min, image_crop_x_max, image_crop_y_min, image_crop_y_max);

    // 출력: 현재 프레임이 매칭된 template ID와 상대 회전값
    pub_vt_ = this->create_publisher<topological_msgs::msg::ViewTemplate>(
      topic_root + "/view_template", 10);

    // 입력: 카메라 압축 이미지
    sub_image_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
      topic_root + "/camera/image/compressed", 10,
      std::bind(&RatSLAMViewTemplate::image_callback, this, std::placeholders::_1));

    // enable=true면 로컬 뷰 매칭 상태를 별도 창으로 그린다.
    use_graphics = enable;
    if (use_graphics) {
      lvs = new ratslam::LocalViewScene(vt_window_width, vt_window_height, lv_.get());
    }
  }

private:
  void image_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    sensor_msgs::msg::Image::SharedPtr image_msg;

    try {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    // 압축 이미지를 raw 픽셀로 복원해서 LocalViewMatch에 전달한다.
    image_msg = cv_ptr->toImageMsg();
    topological_msgs::msg::ViewTemplate vt_output;

    // ═══════════════════════════════════════════════════════════════
    // [장소 재인식의 핵심] — lv_->on_image()
    //
    // 내부 동작:
    //   1) 이미지를 그레이스케일 변환 → ROI crop → template_x_size로 리사이즈
    //   2) 패치 정규화(vt_patch_normalisation) 적용: 로컬 밝기 차이 제거
    //   3) 기존 저장된 모든 템플릿과 SAD shift-match 수행
    //      - shift 범위: -vt_shift_match ~ +vt_shift_match, step = vt_step_match
    //      - 최소 SAD값과 해당 shift offset을 기록
    //   4) 최소 SAD < vt_match_threshold → 기존 template ID로 매칭 (loop closure!)
    //      최소 SAD >= vt_match_threshold → 새 template 생성
    //   5) shift offset → relative_rad (rad) 으로 변환하여 회전 보정값 제공
    //
    //  이 결과는 Pose Cell이 받아서 "지금 어디인지" 에너지를 주입하는 데 사용됨
    // ═══════════════════════════════════════════════════════════════
    lv_->on_image(
      &image_msg->data[0], (image_msg->encoding == "bgr8" ? false : true), image_msg->width,
      image_msg->height);

    // current_id: 매칭된(또는 새로 생성된) 템플릿 번호
    // relative_rad: 매칭 시 shift에서 계산된 상대 회전값 (Pose Cell 보정에 사용)
    vt_output.header.stamp = this->get_clock()->now();
    vt_output.current_id = lv_->get_current_vt();
    vt_output.relative_rad = lv_->get_relative_rad();

    pub_vt_->publish(vt_output);

    // 시각화 창이 켜져 있으면 최신 상태를 다시 그림
    if (use_graphics) {
      lvs->draw_all();
    }
  }

  std::unique_ptr<ratslam::LocalViewMatch> lv_;  // 템플릿 DB를 내부에 보유, 새 템플릿 자동 추가
  rclcpp::Publisher<topological_msgs::msg::ViewTemplate>::SharedPtr pub_vt_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_image_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RatSLAMViewTemplate>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
