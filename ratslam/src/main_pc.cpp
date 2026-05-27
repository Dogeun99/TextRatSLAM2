// Copyright (C) 2012 David Ball, Scott Heath, Michael Milford, Gordon Wyeth
//
// This file is part of openRatSLAM, ported for ROS 2.
//
// ============================================================================
// [Pose Cell 노드 — RatSLAM 파이프라인의 "내부 위치 표현" 담당]
//
// 역할:
//   3D Continuous Attractor Network(CAN)으로 로봇의 내부 위치(x, y, θ)를 표현한다.
//   쥐 해마의 place cell + head direction cell에서 영감을 받은 구조이다.
//
// 핵심 개념 — Continuous Attractor Network:
//   - 3D 격자(pc_dim_xy × pc_dim_xy × pc_dim_th)에 각 셀이 "활성도" 에너지를 가짐
//   - 활성도가 가장 높은 셀의 좌표 = 현재 추정 위치(x, y)와 방향(θ)
//   - 매 스텝마다 세 가지 역학이 동시에 작용:
//     (a) Excitation(흥분): 주변 셀 활성화 확산 → 에너지 봉우리(activity packet) 유지
//     (b) Inhibition(억제): 먼 셀 억제 → 봉우리를 하나로 집중
//     (c) Global inhibition: 전체 에너지 레벨 정규화
//   - odom이 들어오면 activity packet을 (v_trans, v_rot)에 비례해 격자 위에서 이동(path integration)
//   - view_template(장소 재인식)이 들어오면 해당 template에 연결된 셀에 에너지를 주입
//     → loop closure 시 activity packet이 과거 위치로 "점프"하는 효과
//
// 출력 — Topological Action:
//   activity packet이 일정 거리 이상 이동하면 Experience Map에 액션을 보낸다:
//     CREATE_NODE — 새 장소 노드 생성
//     CREATE_EDGE — 기존 노드 사이 새 연결
//     SET_NODE    — 기존 노드로 전환 (loop closure)
//
// 데이터 흐름:
//   /odom ─────────────┐
//                       ├──▶ [이 노드] ──▶ /PoseCell/TopologicalAction
//   /view_template ────┘                        ↓
//                                         main_em이 구독
// ============================================================================

#include <boost/property_tree/ini_parser.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <topological_msgs/msg/topological_action.hpp>
#include <topological_msgs/msg/view_template.hpp>

#include "ratslam/posecell_network.h"
#include "ratslam/utils.h"

//#if HAVE_IRRLICHT
#include "graphics/posecell_scene.h"
ratslam::PosecellScene * pcs;
bool use_graphics;
//#endif

using namespace ratslam;

class RatSLAMPoseCells : public rclcpp::Node
{
public:
  RatSLAMPoseCells()
  : Node("ratslam_pose_cells")
  {
    RCLCPP_INFO(this->get_logger(), "openRatSLAM Copyright (C) 2012 David Ball and Scott Heath");
    RCLCPP_INFO(this->get_logger(), "RatSLAM algorithm by Michael Milford and Gordon Wyeth");
    RCLCPP_INFO(
      this->get_logger(), "Distributed under the GNU GPL v3, see the included license file.");

    std::string topic_root;
    this->declare_parameter<std::string>("topic_root", "");
    this->get_parameter("topic_root", topic_root);

    // 출력: Experience Map이 새 노드/링크를 만들 때 사용할 topological action
    pub_pc_ = this->create_publisher<topological_msgs::msg::TopologicalAction>(
      topic_root + "/PoseCell/TopologicalAction", 10);

    // 입력 1: visual odometry가 만든 /odom
    sub_odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
      topic_root + "/odom", 10,
      std::bind(&RatSLAMPoseCells::odo_callback, this, std::placeholders::_1));

    // 입력 2: Local View Match가 만든 view template
    sub_template_ = this->create_subscription<topological_msgs::msg::ViewTemplate>(
      topic_root + "/view_template", 10,
      std::bind(&RatSLAMPoseCells::template_callback, this, std::placeholders::_1));

    // Pose Cell은 RatSLAM의 내부 위치/방향 상태를 유지하는 핵심 모듈이다.
    // odom(path integration)과 장소 재인식(view template injection)을
    // 함께 반영해서 topological action을 결정한다.
    //
    // ── CAN 파라미터 설명 ──
    int pc_dim_xy, pc_dim_th, pc_w_e_dim, pc_w_i_dim;
    double pc_w_e_var, pc_w_i_var, pc_global_inhib;
    double vt_active_decay, pc_vt_inject_energy, pc_cell_x_size, exp_delta_pc_threshold,
      pc_vt_restore;
    bool enable;

    // pc_dim_xy: x-y 격자 크기 (21 → 21×21 평면). 클수록 위치 해상도 ↑, 메모리 ↑
    this->declare_parameter<int>("pc_dim_xy", 21);
    this->get_parameter("pc_dim_xy", pc_dim_xy);
    // pc_dim_th: θ(방향) 격자 크기. 36이면 360°/36 = 10° 해상도
    this->declare_parameter<int>("pc_dim_th", 36);
    this->get_parameter("pc_dim_th", pc_dim_th);
    // pc_w_e_dim/var: Excitation(흥분) 커널 크기와 가우시안 분산
    //   주변 셀을 활성화시켜 activity packet 형태를 유지
    this->declare_parameter<int>("pc_w_e_dim", 7);
    this->get_parameter("pc_w_e_dim", pc_w_e_dim);
    // pc_w_i_dim/var: Inhibition(억제) 커널 크기와 분산
    //   excitation보다 넓은 범위로 억제 → activity packet을 하나로 집중시킴
    this->declare_parameter<int>("pc_w_i_dim", 5);
    this->get_parameter("pc_w_i_dim", pc_w_i_dim);
    this->declare_parameter<double>("pc_w_e_var", 1.0);
    this->get_parameter("pc_w_e_var", pc_w_e_var);
    this->declare_parameter<double>("pc_w_i_var", 2.0);
    this->get_parameter("pc_w_i_var", pc_w_i_var);
    // pc_global_inhib: 전체 셀에서 균일하게 빼는 억제값. 전체 에너지 레벨 조절
    this->declare_parameter<double>("pc_global_inhib", 0.00002);
    this->get_parameter("pc_global_inhib", pc_global_inhib);
    // vt_active_decay: view template 활성도의 시간 감쇠율
    this->declare_parameter<double>("vt_active_decay", 1.0);
    this->get_parameter("vt_active_decay", vt_active_decay);
    // pc_vt_inject_energy: 장소 재인식 시 해당 셀에 주입하는 에너지 크기
    //   높을수록 loop closure가 강하게 작용 (activity packet이 빠르게 이동)
    this->declare_parameter<double>("pc_vt_inject_energy", 0.15);
    this->get_parameter("pc_vt_inject_energy", pc_vt_inject_energy);
    // pc_cell_x_size: 격자 한 칸이 실세계에서 차지하는 크기. odom 적분 스케일에 영향
    this->declare_parameter<double>("pc_cell_x_size", 1.0);
    this->get_parameter("pc_cell_x_size", pc_cell_x_size);
    // exp_delta_pc_threshold: activity packet 이동 거리가 이 값 이상이면
    //   Experience Map에 새 노드/링크 생성을 요청 (중요: 맵 해상도를 결정)
    this->declare_parameter<double>("exp_delta_pc_threshold", 2.0);
    this->get_parameter("exp_delta_pc_threshold", exp_delta_pc_threshold);
    // pc_vt_restore: 이전에 방문한 template이 다시 활성화될 때 에너지 복원량
    this->declare_parameter<double>("pc_vt_restore", 0.05);
    this->get_parameter("pc_vt_restore", pc_vt_restore);
    this->declare_parameter<bool>("enable", true);
    this->get_parameter("enable", enable);

    // Passe os parâmetros para o construtor de PosecellNetwork
    pc_ = std::make_unique<ratslam::PosecellNetwork>(
      pc_dim_xy, pc_dim_th, pc_w_e_dim, pc_w_i_dim, pc_w_e_var, pc_w_i_var, pc_global_inhib,
      vt_active_decay, pc_vt_inject_energy, pc_cell_x_size, exp_delta_pc_threshold, pc_vt_restore);

    std::string media_path;
    this->declare_parameter<std::string>("media_path", "");
    this->get_parameter("media_path", media_path);
    std::string image_file;
    this->declare_parameter<std::string>("image_file", "");
    this->get_parameter("image_file", image_file);

    use_graphics = enable;
    if (use_graphics) {
      pcs = new ratslam::PosecellScene(pc_.get(), media_path, image_file);
    }
  }

private:
  void odo_callback(const nav_msgs::msg::Odometry::SharedPtr odo)
  {
    // auto start = std::chrono::high_resolution_clock::now();

    // 첫 odom은 prev_time이 0이므로 건너뛴다 (시간차를 구할 수 없으므로)
    static rclcpp::Time prev_time(0, 0, RCL_ROS_TIME);

    if (prev_time.nanoseconds() > 0) {
      // ═══════════════════════════════════════════════════════════════
      // [odom → Pose Cell path integration]
      //
      // 1) 두 odom 메시지 사이의 시간 차(time_diff)를 구한다
      // 2) pc_->on_odo() 내부에서:
      //    - v_trans * time_diff → 격자 위 이동량 (pc_cell_x_size 로 스케일)
      //    - v_rot * time_diff → θ 축 이동량
      //    - activity packet 전체를 해당 방향/거리만큼 shift (path integration)
      //    - excitation → inhibition → global_inhib 순으로 역학 적용
      //    - activity packet 이동 누적이 exp_delta_pc_threshold를 넘으면
      //      CREATE_NODE / CREATE_EDGE / SET_NODE 액션 생성
      // ═══════════════════════════════════════════════════════════════
      rclcpp::Time odo_time(odo->header.stamp.sec, odo->header.stamp.nanosec, RCL_ROS_TIME);
      double time_diff = (odo_time - prev_time).seconds();
      // main_pc는 /odom 콜백에서 시간 차이(time_diff)를 계산한 후, 정확히 세 개의 인자만 추출하여 Pose Cell 백엔드의 on_odo() 함수를 호출한다.
      pc_output_.src_id = pc_->get_current_exp_id();  // 액션의 출발점 experience ID
      pc_->on_odo(odo->twist.twist.linear.x, odo->twist.twist.angular.z, time_diff);
      pc_output_.action = pc_->get_action();

      // 액션이 NO_ACTION이 아닐 때만 Experience Map에 전달
      // (= activity packet이 충분히 이동했거나 loop closure가 감지된 경우)
      if (pc_output_.action != ratslam::PosecellNetwork::NO_ACTION) {
        pc_output_.header.stamp = this->get_clock()->now();
        pc_output_.dest_id = pc_->get_current_exp_id();   // 목적지 experience ID
        pc_output_.relative_rad = pc_->get_relative_rad(); // 방향 보정값
        pub_pc_->publish(pc_output_);
      }

      // 시각화 창이 켜져 있으면 최신 Pose Cell 상태를 다시 그림
      if (use_graphics) {
        pcs->update_scene();
        pcs->draw_all();
      }
    }

    prev_time = odo->header.stamp;

    // auto end = std::chrono::high_resolution_clock::now();
    // std::chrono::duration<double, std::milli> duration = end - start;
  }

  void template_callback(const topological_msgs::msg::ViewTemplate::SharedPtr vt)
  {
    // auto start = std::chrono::high_resolution_clock::now();

    // ═══════════════════════════════════════════════════════════════
    // [장소 재인식 → Pose Cell 에너지 주입]
    //
    // Local View Match가 "현재 장면 = template #N" 이라고 보내오면,
    // 그 template에 이전에 연결됐던 Pose Cell 좌표에 에너지(pc_vt_inject_energy)를 주입.
    // → activity packet이 주입 지점으로 끌려가며, 이것이 loop closure의 실제 메커니즘
    //
    // relative_rad: 매칭 시 발생한 회전 오프셋. Pose Cell θ 축 보정에 사용
    // ═══════════════════════════════════════════════════════════════
    pc_->on_view_template(vt->current_id, vt->relative_rad);

    // 시각화 창이 켜져 있으면 최신 Pose Cell 상태를 다시 그림
    if (use_graphics) {
      pcs->update_scene();
      pcs->draw_all();
    }

    // auto end = std::chrono::high_resolution_clock::now();
    // std::chrono::duration<double, std::milli> duration = end - start;
  }

  std::unique_ptr<ratslam::PosecellNetwork> pc_;  // 3D CAN 격자와 excitation/inhibition 역학 관리
  rclcpp::Publisher<topological_msgs::msg::TopologicalAction>::SharedPtr pub_pc_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<topological_msgs::msg::ViewTemplate>::SharedPtr sub_template_;
  topological_msgs::msg::TopologicalAction pc_output_;  // 재사용되는 출력 메시지 버퍼
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RatSLAMPoseCells>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
