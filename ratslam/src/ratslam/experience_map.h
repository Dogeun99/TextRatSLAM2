/*
 * openRatSLAM
 *
 * experience_map - Defines the undirected graph (experience map) for RatSLAM.
 *
 * Copyright (C) 2012
 * David Ball (david.ball@qut.edu.au) (1), Scott Heath (scott.heath@uqconnect.edu.au) (2)
 *
 * RatSLAM algorithm by:
 * Michael Milford (1) and Gordon Wyeth (1) ([michael.milford, gordon.wyeth]@qut.edu.au)
 *
 * 1. Queensland University of Technology, Australia
 * 2. The University of Queensland, Australia
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/**
 * @file experience_map.h
 * @brief Defines the Experience_Map class and related structures for RatSLAM.
 */

#ifndef _EXPERIENCE_MAP_H_
#define _EXPERIENCE_MAP_H_

#define _USE_MATH_DEFINES
#include <stdio.h>

#include <boost/serialization/access.hpp>
#include <boost/serialization/deque.hpp>
#include <boost/serialization/utility.hpp>
#include <boost/serialization/vector.hpp>
#include <deque>
#include <iostream>
#include <vector>

#include "math.h"

namespace ratslam
{

// ============================================================================
// Link — 두 Experience 사이의 방향/거리 정보를 담는 엣지 구조체
//
// 생성 시점: on_create_link() 호출 시 accum_delta_* 누적값으로 채워진다.
// graph relaxation에서 "두 노드가 이 Link 기준으로 어디 있어야 하는가"를
// 계산하는 데 사용된다.
//
// 좌표계: 모든 방향은 exp_from의 th_rad 기준 상대 방향이다.
// ============================================================================
  struct Link
  {
    double d;            // 두 experience 사이 직선 거리 (m). sqrt(dx²+dy²)
    double heading_rad;  // exp_from → exp_to 방향각 (exp_from.th_rad 기준 상대값)
    double facing_rad;   // exp_to에서 로봇이 바라보는 방향 (exp_from.th_rad 기준 상대값)
    int exp_to_id;       // 목적지 experience ID
    int exp_from_id;     // 출발지 experience ID
    double delta_time_s; // 두 experience 사이의 경과 시간 (Dijkstra 비용으로 사용)

    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & d;
      ar & heading_rad;
      ar & facing_rad;
      ar & exp_to_id;
      ar & exp_from_id;
      ar & delta_time_s;
    }
  };

// ============================================================================
// Experience — 토폴로지 맵의 노드. 로봇이 방문한 "장소" 하나를 표현한다.
//
// 위치(x_m, y_m, th_rad)는 초기에는 odom 적분값(dead-reckoning)으로 설정되고,
// iterate() 호출 시 graph relaxation으로 점진적으로 보정된다.
// ============================================================================
  struct Experience
  {
    int id;                   // 0-based 순차 번호

    double x_m, y_m, th_rad; // 실세계 좌표 (m, m, rad). iterate()로 보정됨
    int vt_id;                // 이 experience에 연결된 visual template ID

    std::vector<unsigned int> links_from; // 이 노드에서 출발하는 Link 인덱스 목록
    std::vector<unsigned int> links_to;   // 이 노드로 도착하는 Link 인덱스 목록

    // ── 목표 경로 탐색용 (Dijkstra) ──
    double time_from_current_s;    // 현재 위치에서 이 노드까지의 최단 시간 (Dijkstra 비용)
    unsigned int goal_to_current;  // goal → current 방향 경로에서 다음 노드 ID
    unsigned int current_to_goal;  // current → goal 방향 경로에서 다음 노드 ID

    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & id;
      ar & x_m & y_m & th_rad;
      ar & vt_id;
      ar & links_from & links_to;
      ar & time_from_current_s;
      ar & goal_to_current & current_to_goal;
    }
  };

  class ExperienceMapScene;

  class ExperienceMap
  {
public:
    friend class ExperienceMapScene;

    ExperienceMap(double exp_correction, int exp_loops, double exp_initial_em_deg);
    ~ExperienceMap();

    // Create a new experience for a given position
    int on_create_experience(unsigned int exp_id);
    // Create a new link between experiences
    bool on_create_link(int exp_id_from, int exp_id_to, double rel_rad);

    Experience * get_experience(int id) {return &experiences[id];}
    Link * get_link(int id) {return &links[id];}

    // Update the current position of the experience map since the last experience
    void on_odo(double vtrans, double vrot, double time_diff_s);

    // Update the map by relaxing the graph
    bool iterate();

    // Change the current experience
    int on_set_experience(int new_exp_id, double rel_rad);

    int get_num_experiences() {return experiences.size();}

    int get_num_links() {return links.size();}

    int get_current_id() {return current_exp_id;}

    // Functions for setting and handling goals.
    void add_goal(double x_m, double y_m);
    void add_goal(int id) {goal_list.push_back(id);}
    bool calculate_path_to_goal(double time_s);
    bool get_goal_waypoint();
    void clear_goal_list() {goal_list.clear();}
    int get_current_goal_id() {return (goal_list.size() == 0) ? -1 : (int)goal_list.front();}
    void delete_current_goal() {goal_list.pop_front();}
    double get_subgoal_m() const;
    double get_subgoal_rad() const;

    const std::deque < int > & get_goals() const {return goal_list;}

    unsigned int get_goal_path_final_exp() {return goal_path_final_exp_id;}

    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & EXP_LOOPS;
      ar & EXP_CORRECTION;
      ar & MAX_GOALS;
      ar & EXP_INITIAL_EM_DEG;

      ar & experiences;
      ar & links;
      ar & goal_list;

      ar & current_exp_id & prev_exp_id;

      ar & accum_delta_facing;
      ar & accum_delta_x;
      ar & accum_delta_y;
      ar & accum_delta_time_s;

      ar & waypoint_exp_id;
      ar & goal_success;
      ar & goal_timeout_s;
      ar & goal_path_final_exp_id;

      ar & relative_rad;
    }

private:
    friend class boost::serialization::access;

    ExperienceMap() {
    }
    // calculate distance between two experiences using djikstras algorithm
    // can be very slow for many experiences
    double dijkstra_distance_between_experiences(int id1, int id2);

    // ── Graph relaxation 파라미터 ──
    int EXP_LOOPS;          // iterate() 한 번에 실행할 relaxation 반복 횟수
    double EXP_CORRECTION;  // 한 스텝에서 두 노드를 당기는 비율 (0~1)
    unsigned int MAX_GOALS; // goal queue 최대 크기 (하드코딩: 10)
    double EXP_INITIAL_EM_DEG; // 첫 experience의 초기 방향 (도)

    std::vector<Experience> experiences; // 노드 벡터. 10000개 reserved, 삭제 없음
    std::vector<Link> links;             // 엣지 벡터. 10000개 reserved, 삭제 없음
    std::deque<int> goal_list;           // 순서 있는 goal ID 큐

    int current_exp_id, prev_exp_id;     // 현재/직전 experience ID

    // ── odom 누적값 (현재 experience 기준 dead-reckoning) ──
    // on_set_experience() 호출 시 리셋, on_odo() 호출마다 누적
    double accum_delta_facing; // 현재 누적 방향 (rad, 절대값)
    double accum_delta_x;      // 현재 experience 기준 x 이동량 (m)
    double accum_delta_y;      // 현재 experience 기준 y 이동량 (m)
    double accum_delta_time_s; // 현재 experience 이후 경과 시간 (s)

    double relative_rad;       // on_set_experience() 시 저장한 회전 오프셋

    // ── 목표 탐색 상태 ──
    int waypoint_exp_id;                  // 현재 추종 중인 waypoint experience ID
    bool goal_success;                    // 마지막 goal 도달 성공 여부
    double goal_timeout_s;                // goal 포기 시각 (절대 시간, s)
    unsigned int goal_path_final_exp_id;  // Dijkstra 탐색 시작 노드 ID
  };

}  // namespace ratslam

#endif  // _EXPERIENCE_MAP_H_
