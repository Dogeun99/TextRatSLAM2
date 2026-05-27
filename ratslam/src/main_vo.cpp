// Copyright (C) 2012 David Ball, Scott Heath, Michael Milford, Gordon Wyeth
//
// This file is part of openRatSLAM, ported for ROS 2.
//
// ============================================================================
// [Visual Odometry 노드 — RatSLAM 파이프라인의 첫 번째 단계]
//
// 역할:
//   카메라 영상만으로 로봇의 전진 속도(v_trans)와 회전 속도(v_rot)를 추정한다.
//   wheel encoder가 없는 환경에서도 동작하도록 설계된 '시각 기반 오도메트리'이다.
//
// 동작 원리:
//   1) 입력 이미지를 그레이스케일로 변환
//   2) 전진 추정 영역(vtrans ROI)과 회전 추정 영역(vrot ROI)을 각각 잘라냄
//   3) 각 ROI를 열(column) 방향으로 평균내어 1D intensity profile을 생성
//   4) 이전 프레임의 profile과 현재 프레임의 profile을 shift-match (상관 비교)
//      - vrot: profile이 좌/우로 몇 픽셀 이동했는지 → 회전각 추정
//      - vtrans: profile의 전체 차이(SAD) → 전진 거리 추정
//   5) 결과를 nav_msgs/Odometry의 twist 필드에 담아 /odom 토픽으로 publish
//
// 데이터 흐름:
//   /camera/image/compressed  ──▶  [이 노드]  ──▶  /odom
//                                                   ↓
//                                          main_pc, main_em이 구독
// ============================================================================

#include <fstream>
#include <iostream>
using namespace std;

#include <boost/property_tree/ini_parser.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include "ratslam/utils.h"
#include "ratslam/visual_odometry.h"
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

using namespace ratslam;

class RatSLAMVisualOdometry : public rclcpp::Node
{
public:
  RatSLAMVisualOdometry()
  : rclcpp::Node("ratslam_visual_odometry")
  {
    RCLCPP_INFO(get_logger(), "openRatSLAM Copyright (C) 2012 David Ball and Scott Heath");
    RCLCPP_INFO(get_logger(), "RatSLAM algorithm by Michael Milford and Gordon Wyeth");
    RCLCPP_INFO(get_logger(), "Distributed under the GNU GPL v3, see the included license file.");

    std::string topic_root;
    this->declare_parameter<std::string>("topic_root", "");
    this->get_parameter("topic_root", topic_root);

    // 입력: 압축 이미지 1개
    // topic_root="" 이면 최종 토픽은 /camera/image/compressed 가 된다.
    compressed_image_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
      topic_root + "/camera/image/compressed", 10,
      std::bind(&RatSLAMVisualOdometry::image_callback, this, std::placeholders::_1));

    // 출력: RatSLAM 내부에서 사용할 시각 기반 odometry
    // wheel odom이 없어도 영상으로부터 /odom을 만들어 다음 노드에 넘긴다.
    visual_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(topic_root + "/odom", 1);

    counter_ = 0;

    int vtrans_image_x_min, vtrans_image_x_max, vtrans_image_y_min, vtrans_image_y_max;
    int vrot_image_x_min, vrot_image_x_max, vrot_image_y_min, vrot_image_y_max;
    double camera_fov_deg, camera_hz, vtrans_scaling, vtrans_max;

    // VO는 이미지 전체를 그대로 비교하지 않고,
    // 전진 추정용 영역(vtrans ROI)과 회전 추정용 영역(vrot ROI)을 따로 잘라
    // 각각 1D intensity profile을 만들어 shift-match로 비교한다.
    //
    // vtrans_image_*: 전진 속도 추정에 사용할 이미지 영역 (보통 도로/바닥 부분)
    // vrot_image_*:   회전 속도 추정에 사용할 이미지 영역 (보통 수평선/벽 부분)
    // -1은 "이미지 끝까지"를 의미

    this->declare_parameter<int>("vtrans_image_x_min", 0);
    this->get_parameter("vtrans_image_x_min", vtrans_image_x_min);
    this->declare_parameter<int>("vtrans_image_x_max", -1);
    this->get_parameter("vtrans_image_x_max", vtrans_image_x_max);
    this->declare_parameter<int>("vtrans_image_y_min", 0);
    this->get_parameter("vtrans_image_y_min", vtrans_image_y_min);
    this->declare_parameter<int>("vtrans_image_y_max", -1);
    this->get_parameter("vtrans_image_y_max", vtrans_image_y_max);
    this->declare_parameter<int>("vrot_image_x_min", 0);
    this->get_parameter("vrot_image_x_min", vrot_image_x_min);
    this->declare_parameter<int>("vrot_image_x_max", -1);
    this->get_parameter("vrot_image_x_max", vrot_image_x_max);
    this->declare_parameter<int>("vrot_image_y_min", 0);
    this->get_parameter("vrot_image_y_min", vrot_image_y_min);
    this->declare_parameter<int>("vrot_image_y_max", -1);
    this->get_parameter("vrot_image_y_max", vrot_image_y_max);

    // camera_fov_deg: 카메라 수평 화각(도). 픽셀 이동량→실제 회전 각도 변환에 사용
    this->declare_parameter<double>("camera_fov_deg", 50.0);
    this->get_parameter("camera_fov_deg", camera_fov_deg);
    // camera_hz: 카메라 프레임레이트. 프레임 간 시간차 = 1/hz 로 속도 계산
    this->declare_parameter<double>("camera_hz", 10.0);
    this->get_parameter("camera_hz", camera_hz);
    // vtrans_scaling: intensity 차이를 실제 속도 단위로 변환하는 스케일 팩터
    this->declare_parameter<double>("vtrans_scaling", 100.0);
    this->get_parameter("vtrans_scaling", vtrans_scaling);
    // vtrans_max: 전진 속도의 상한. 노이즈로 인한 비정상적 큰 값을 클리핑
    this->declare_parameter<double>("vtrans_max", 20.0);
    this->get_parameter("vtrans_max", vtrans_max);

    vo_ = new ratslam::VisualOdometry(
      vtrans_image_x_min, vtrans_image_x_max, vtrans_image_y_min, vtrans_image_y_max,
      vrot_image_x_min, vrot_image_x_max, vrot_image_y_min, vrot_image_y_max, camera_fov_deg,
      camera_hz, vtrans_scaling, vtrans_max);
  }

private:
  void image_callback(const sensor_msgs::msg::CompressedImage::SharedPtr msg)
  {
    // msg (CompressedImage) does not have enconding neither width or height
    counter_++;
    // RCLCPP_INFO(this->get_logger(), "VO:image_callback{%d}", counter_);

    cv_bridge::CvImagePtr cv_ptr;
    sensor_msgs::msg::Image::SharedPtr image_msg;

    try {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    // 압축 이미지를 일반 Image(raw pixel array)로 복원한 뒤 RatSLAM VO에 넘긴다.
    image_msg = cv_ptr->toImageMsg();
    nav_msgs::msg::Odometry odom_output;

    // ═══════════════════════════════════════════════════════════════
    // [odom 계산의 핵심] — vo_->on_image()
    //
    // 내부 동작:
    //   1) 이미지를 그레이스케일로 변환
    //   2) vtrans ROI / vrot ROI 각각에서 열(column) 방향 평균 → 1D profile
    //   3) 이전 프레임 profile과 현재 profile을 shift하며 SAD(Sum of Absolute Diff) 비교
    //      - vrot: 최소 SAD를 주는 shift 픽셀 수 → camera_fov_deg 이용해 rad/s 변환
    //      - vtrans: 최소 SAD 값 자체 → vtrans_scaling 곱해 m/s로 변환
    //   4) vtrans_max로 클리핑 후 결과를 odom_output에 직접 기록
    //
    // 인자:
    //   &image_msg->data[0]     — raw 픽셀 배열 포인터
    //   (encoding == "bgr8" ? false : true) — greyscale 여부 플래그
    //   &odom_output.twist.twist.linear.x   — [출력] 전진 속도 (m/s)
    //   &odom_output.twist.twist.angular.z  — [출력] 회전 속도 (rad/s)
    // ═══════════════════════════════════════════════════════════════
    vo_->on_image(
      &image_msg->data[0], (image_msg->encoding == "bgr8" ? false : true), image_msg->width,
      image_msg->height, &odom_output.twist.twist.linear.x, &odom_output.twist.twist.angular.z);

    odom_output.header.stamp = image_msg->header.stamp;

    // 주의: odom_output.pose 필드는 채우지 않는다.
    // 이 노드는 "순간 속도"만 추정하며, 누적 위치는 downstream(PC/EM)이 담당한다.
    visual_odom_pub_->publish(odom_output);
  }

  uint counter_;                  // 수신한 이미지 프레임 수 (디버깅용)
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr visual_odom_pub_;
  ratslam::VisualOdometry * vo_;  // 이전 프레임 profile을 내부에 유지하며 프레임 간 비교 수행
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto ratslam_visual_odometry = std::make_shared<RatSLAMVisualOdometry>();
  rclcpp::spin(ratslam_visual_odometry);
  rclcpp::shutdown();

  return 0;
}
