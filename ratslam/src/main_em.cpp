// Copyright (C) 2012 David Ball, Scott Heath, Michael Milford, Gordon Wyeth
//
// This file is part of openRatSLAM, ported for ROS 2.
//
// ============================================================================
// [Experience Map 노드 — RatSLAM 파이프라인의 최종 출력, "토폴로지 맵" 관리]
//
// 역할:
//   Pose Cell이 보내는 topological action을 받아 그래프 형태의 맵을 구축·유지한다.
//   이 맵이 RatSLAM의 최종 SLAM 결과물이며, 각 노드(experience)는
//   실세계 좌표(x_m, y_m, th_rad)를 가진다.
//
// 핵심 개념 — Experience Map:
//   - 노드(Experience): 로봇이 방문한 장소. (x, y, θ) 좌표를 보유
//   - 엣지(Link): 두 experience 사이 odom으로 측정한 상대 변위 (d, heading, facing)
//   - Loop closure가 발생하면 그래프에 모순이 생김 (odom 누적 오차)
//     → em_->iterate()에서 graph relaxation을 수행하여 좌표를 보정
//     → exp_correction이 보정 강도, exp_loops가 반복 횟수를 제어
//
// 데이터 흐름:
//   /odom ──────────────────────┐
//                                ├──▶ [이 노드] ──▶ /ExperienceMap/Map  (전체 토폴로지 맵)
//   /PoseCell/TopologicalAction ┘            ├──▶ /ExperienceMap/RobotPose (현재 위치)
//                                            ├──▶ /ExperienceMap/MapMarker (RViz 시각화)
//   /ExperienceMap/SetGoalPose ──▶ [goal]    └──▶ /ExperienceMap/PathToGoal
// ============================================================================

#include <boost/property_tree/ini_parser.hpp>
#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <topological_msgs/msg/topological_action.hpp>
#include <topological_msgs/msg/topological_map.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "ratslam/experience_map.h"
#include "ratslam/utils.h"

//#if HAVE_IRRLICHT
#include "graphics/experience_map_scene.h"
ratslam::ExperienceMapScene * ems = nullptr;
bool use_graphics;
//#endif

using namespace ratslam;

class RatSLAMExperienceMap : public rclcpp::Node
{
public:
  RatSLAMExperienceMap()
  : Node("ratslam_experience_map")
  {
    RCLCPP_INFO(this->get_logger(), "openRatSLAM Copyright (C) 2012 David Ball and Scott Heath");
    RCLCPP_INFO(this->get_logger(), "RatSLAM algorithm by Michael Milford and Gordon Wyeth");
    RCLCPP_INFO(
      this->get_logger(), "Distributed under the GNU GPL v3, see the included license file.");

    std::string topic_root;
    this->declare_parameter<std::string>("topic_root", "");
    this->get_parameter("topic_root", topic_root);

    // Experience Map은 최종 토폴로지 맵과 현재 로봇 위치를 담당한다.
    // 그래서 맵, 마커, 로봇 포즈, 경로용 토픽을 각각 publish 한다.
    pub_em_ = this->create_publisher<topological_msgs::msg::TopologicalMap>(
      topic_root + "/ExperienceMap/Map", 10);
    pub_em_markers_ = this->create_publisher<visualization_msgs::msg::Marker>(
      topic_root + "/ExperienceMap/MapMarker", 10);
    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      topic_root + "/ExperienceMap/RobotPose", 10);
    pub_goal_path_ =
      this->create_publisher<nav_msgs::msg::Path>(topic_root + "/ExperienceMap/PathToGoal", 10);

    // 입력 1: visual odometry가 만든 /odom
    sub_odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
      topic_root + "/odom", 10,
      std::bind(&RatSLAMExperienceMap::odo_callback, this, std::placeholders::_1));
    // 입력 2: Pose Cell이 만든 topological action
    sub_action_ = this->create_subscription<topological_msgs::msg::TopologicalAction>(
      topic_root + "/PoseCell/TopologicalAction", 10,
      std::bind(&RatSLAMExperienceMap::action_callback, this, std::placeholders::_1));
    // 선택 입력: 외부에서 넣는 goal pose
    sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      topic_root + "/ExperienceMap/SetGoalPose", 10,
      std::bind(&RatSLAMExperienceMap::set_goal_pose_callback, this, std::placeholders::_1));

    // ── Experience Map 핵심 파라미터 ──
    double exp_correction;
    int exp_loops;
    double exp_initial_em_deg;
    bool enable;

    // exp_correction: graph relaxation 보정 강도 (0~1).
    //   loop closure 후 노드 좌표를 얼마나 세게 당길지 결정.
    //   높을수록 보정이 공격적 → 맵이 빠르게 수렴하지만 진동 가능
    this->declare_parameter<double>("exp_correction", 0.5);
    this->get_parameter("exp_correction", exp_correction);
    // exp_loops: iterate() 한 번 호출 시 graph relaxation 반복 횟수.
    //   높을수록 한 스텝에서 더 많이 수렴하지만 CPU 비용 증가
    this->declare_parameter<int>("exp_loops", 10);
    this->get_parameter("exp_loops", exp_loops);
    // exp_initial_em_deg: 첫 번째 experience의 초기 방향(도).
    //   로봇이 출발 시 어느 방향을 보고 있는지 설정
    this->declare_parameter<double>("exp_initial_em_deg", 90.0);
    this->get_parameter("exp_initial_em_deg", exp_initial_em_deg);
    this->declare_parameter<bool>("enable", true);
    this->get_parameter("enable", enable);

    em_ = std::make_unique<ratslam::ExperienceMap>(exp_correction, exp_loops, exp_initial_em_deg);

    std::string media_path;
    this->declare_parameter<std::string>("media_path", "");
    this->get_parameter("media_path", media_path);
    std::string image_file;
    this->declare_parameter<std::string>("image_file", "");
    this->get_parameter("image_file", image_file);

    use_graphics = enable;
    if (use_graphics) {
      ems = new ratslam::ExperienceMapScene(em_.get(), media_path, image_file);
    }
  }

private:
  void odo_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    static rclcpp::Time prev_time(0, 0, RCL_ROS_TIME);
    if (prev_time.nanoseconds() > 0) {
      // ═══════════════════════════════════════════════════════════════
      // [odom → Experience Map 위치 적분]
      //
      // em_->on_odo() 내부 동작:
      //   현재 experience의 (x_m, y_m, th_rad)에
      //   v_trans * time_diff 만큼 th_rad 방향으로 전진,
      //   v_rot * time_diff 만큼 방향을 회전
      //
      // 이 값은 아직 "보정 전" dead-reckoning이며,
      // action_callback → em_->iterate()에서 graph relaxation으로 보정된다.
      // ═══════════════════════════════════════════════════════════════
      rclcpp::Time odo_time(msg->header.stamp.sec, msg->header.stamp.nanosec, RCL_ROS_TIME);
      double time_diff = (odo_time - prev_time).seconds();
      em_->on_odo(msg->twist.twist.linear.x, msg->twist.twist.angular.z, time_diff);
    }
    prev_time = msg->header.stamp;
  }

  void action_callback(const topological_msgs::msg::TopologicalAction::SharedPtr msg)
  {
    // ═══════════════════════════════════════════════════════════════
    // [Topological Action 처리 — 맵 구축의 핵심]
    //
    // Pose Cell이 보내는 세 가지 액션:
    //
    // CREATE_NODE: 새로운 장소에 도달 → experience 노드 생성
    //   - on_create_experience: 현재 odom 누적 위치에 새 노드 추가
    //   - on_set_experience: 현재 노드를 새로 만든 노드로 전환
    //
    // CREATE_EDGE: 기존 두 노드 사이에 새 연결 생성
    //   - loop closure가 감지되었을 때 발생
    //   - src→dest 연결을 만들고, 이 연결이 graph relaxation의 "제약 조건"이 됨
    //   - relative_rad: 두 노드 사이의 상대 방향 오프셋
    //
    // SET_NODE: 기존 노드로 복귀 (위치만 전환, 새 노드/링크 없음)
    // ═══════════════════════════════════════════════════════════════
    switch (msg->action) {
      case topological_msgs::msg::TopologicalAction::CREATE_NODE:
        em_->on_create_experience(msg->dest_id);
        em_->on_set_experience(msg->dest_id, 0);
        break;
      case topological_msgs::msg::TopologicalAction::CREATE_EDGE:
        em_->on_create_link(msg->src_id, msg->dest_id, msg->relative_rad);
        em_->on_set_experience(msg->dest_id, msg->relative_rad);
        break;
      case topological_msgs::msg::TopologicalAction::SET_NODE:
        em_->on_set_experience(msg->dest_id, msg->relative_rad);
        break;
    }

    // ═══════════════════════════════════════════════════════════════
    // [Graph Relaxation — odom 누적 오차 보정]
    //
    // em_->iterate() 내부에서 exp_loops 횟수만큼 반복:
    //   각 엣지(link)에 대해:
    //     1) 엣지가 기대하는 두 노드 간 상대 위치 vs 실제 노드 좌표 차이 계산
    //     2) 차이의 exp_correction 비율만큼 양쪽 노드를 서로 당김
    //   → loop closure 엣지가 추가되면 전체 그래프가 점진적으로 일관성 있게 수렴
    //   → 이것이 RatSLAM에서 odom drift를 보정하는 유일한 메커니즘
    // ═══════════════════════════════════════════════════════════════
    em_->iterate();

    // 현재 Experience Map 기준 로봇 위치를 PoseStamped로 publish
    // 이것이 RatSLAM이 추정하는 "보정된" 로봇 위치이다.
    geometry_msgs::msg::PoseStamped pose_output;
    pose_output.header.stamp = this->get_clock()->now();
    pose_output.pose.position.x = em_->get_experience(em_->get_current_id())->x_m;
    pose_output.pose.position.y = em_->get_experience(em_->get_current_id())->y_m;
    // 2D 회전(yaw)을 quaternion으로 변환: q = (0, 0, sin(θ/2), cos(θ/2))
    // ROS에서 2D 방향을 표현하는 표준 방식
    pose_output.pose.orientation.z = sin(em_->get_experience(em_->get_current_id())->th_rad / 2.0);
    pose_output.pose.orientation.w = cos(em_->get_experience(em_->get_current_id())->th_rad / 2.0);

    pub_pose_->publish(pose_output);

    // 토폴로지 맵 전체는 너무 자주 보내지 않도록 일정 주기로만 publish
    static rclcpp::Time prev_pub_time(0, 0, RCL_ROS_TIME);
    rclcpp::Time msg_time(msg->header.stamp.sec, msg->header.stamp.nanosec, RCL_ROS_TIME);
    if (msg_time - prev_pub_time > rclcpp::Duration(std::chrono::seconds(30))) {
      prev_pub_time = msg->header.stamp;

      topological_msgs::msg::TopologicalMap em_map;
      em_map.header.stamp = this->get_clock()->now();
      em_map.node_count = em_->get_num_experiences();
      em_map.node.resize(em_->get_num_experiences());

      // 모든 experience 노드의 좌표를 TopologicalMap 메시지에 담는다
      for (int i = 0; i < em_->get_num_experiences(); i++) {
        em_map.node[i].id = em_->get_experience(i)->id;
        em_map.node[i].pose.position.x = em_->get_experience(i)->x_m;
        em_map.node[i].pose.position.y = em_->get_experience(i)->y_m;
        em_map.node[i].pose.orientation.z = sin(em_->get_experience(i)->th_rad / 2.0);
        em_map.node[i].pose.orientation.w = cos(em_->get_experience(i)->th_rad / 2.0);
      }

      // 모든 엣지(link)를 담는다
      // link의 (d, heading_rad)는 극좌표 형태의 상대 변위이므로
      // d*cos(heading), d*sin(heading)로 직교 좌표 변환하여 transform에 기록
      em_map.edge_count = em_->get_num_links();
      em_map.edge.resize(em_->get_num_links());
      for (int i = 0; i < em_->get_num_links(); i++) {
        em_map.edge[i].source_id = em_->get_link(i)->exp_from_id;
        em_map.edge[i].destination_id = em_->get_link(i)->exp_to_id;
        // 극좌표 → 직교좌표 변환: (d, heading) → (dx, dy)
        em_map.edge[i].transform.translation.x =
          em_->get_link(i)->d * cos(em_->get_link(i)->heading_rad);
        em_map.edge[i].transform.translation.y =
          em_->get_link(i)->d * sin(em_->get_link(i)->heading_rad);
        // facing_rad: 엣지를 따라 이동할 때 로봇이 향하는 방향
        em_map.edge[i].transform.rotation.z = sin(em_->get_link(i)->facing_rad / 2.0);
        em_map.edge[i].transform.rotation.w = cos(em_->get_link(i)->facing_rad / 2.0);
      }

      pub_em_->publish(em_map);
    }

    // RViz/디버깅용 링크 마커 publish
    visualization_msgs::msg::Marker em_marker;
    em_marker.header.stamp = this->get_clock()->now();
    em_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    em_marker.points.resize(em_->get_num_links() * 2);
    em_marker.action = visualization_msgs::msg::Marker::ADD;
    em_marker.scale.x = 0.01;
    em_marker.color.a = 1;
    em_marker.ns = "em";

    for (int i = 0; i < em_->get_num_links(); i++) {
      em_marker.points[i * 2].x = em_->get_experience(em_->get_link(i)->exp_from_id)->x_m;
      em_marker.points[i * 2].y = em_->get_experience(em_->get_link(i)->exp_from_id)->y_m;
      em_marker.points[i * 2 + 1].x = em_->get_experience(em_->get_link(i)->exp_to_id)->x_m;
      em_marker.points[i * 2 + 1].y = em_->get_experience(em_->get_link(i)->exp_to_id)->y_m;
    }

    pub_em_markers_->publish(em_marker);

    // 시각화 창이 켜져 있으면 최신 경험 맵 상태를 다시 그림
    if (use_graphics) {
      ems->update_scene();
      ems->draw_all();
    }
  }

  void set_goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    // 외부 goal이 들어오면 Experience Map 내부 goal queue에 추가
    em_->add_goal(msg->pose.position.x, msg->pose.position.y);
  }

  std::unique_ptr<ratslam::ExperienceMap> em_;  // 토폴로지 그래프(노드+엣지) 및 relaxation 로직
  rclcpp::Publisher<topological_msgs::msg::TopologicalMap>::SharedPtr pub_em_;     // 전체 맵
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_em_markers_;   // RViz 마커
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;          // 현재 로봇 위치
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_goal_path_;                // goal까지 경로
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;          // VO odom 입력
  rclcpp::Subscription<topological_msgs::msg::TopologicalAction>::SharedPtr sub_action_;  // PC 액션
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;      // 외부 goal
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RatSLAMExperienceMap>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
