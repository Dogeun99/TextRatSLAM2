/*
 * openRatSLAM
 *
 * experience_map - Experience map implementation for RatSLAM.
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

// This file implements the ExperienceMap class for RatSLAM.
// All code is written to be compatible with ROS 2 and follows ROS 2 C++ style guidelines.
// For code style, see ament_uncrustify, ament_cpplint, and ament_clang_format.

#include "experience_map.h"

#include <float.h>

#include <iostream>
#include <queue>

#include "utils.h"

using namespace std;

namespace ratslam
{

ExperienceMap::ExperienceMap(double exp_correction, int exp_loops, double exp_initial_em_deg)
{
  EXP_CORRECTION = exp_correction;
  EXP_LOOPS = exp_loops;
  EXP_INITIAL_EM_DEG = exp_initial_em_deg;

  MAX_GOALS = 10;

  experiences.reserve(10000);
  links.reserve(10000);

  current_exp_id = 0;
  prev_exp_id = 0;
  waypoint_exp_id = -1;
  goal_timeout_s = 0;
  goal_success = false;

  accum_delta_facing = EXP_INITIAL_EM_DEG * M_PI / 180;
  accum_delta_x = 0;
  accum_delta_y = 0;
  accum_delta_time_s = 0;

  relative_rad = 0;
}

ExperienceMap::~ExperienceMap()
{
  links.clear();
  experiences.clear();
}

// 새 experience 노드를 생성한다.
// 위치는 현재 experience + odom 누적값(accum_delta_*)으로 초기화한다.
// (이 값은 iterate()의 graph relaxation으로 이후 보정됨)
int ExperienceMap::on_create_experience(unsigned int exp_id)
{
  experiences.resize(experiences.size() + 1);
  Experience * new_exp = &(*(experiences.end() - 1));

  // 첫 번째 experience는 원점에 생성 (하지만 이 분기는 실제로 도달하지 않음 — 버그 주의)
  if (experiences.size() == 0) {
    new_exp->x_m = 0;
    new_exp->y_m = 0;
    new_exp->th_rad = 0;
  } else {
    // 현재 experience 위치 + 이동 누적량으로 새 노드 초기 좌표 설정
    new_exp->x_m = experiences[current_exp_id].x_m + accum_delta_x;
    new_exp->y_m = experiences[current_exp_id].y_m + accum_delta_y;
    new_exp->th_rad = clip_rad_180(accum_delta_facing);
  }
  new_exp->id = experiences.size() - 1;

  new_exp->goal_to_current = -1;
  new_exp->current_to_goal = -1;

  // 첫 번째 노드를 제외하면 직전 노드와 바로 link를 생성한다
  // (현재 → 새 노드 방향, relative_rad = 0)
  if (experiences.size() != 1) {
    on_create_link(get_current_id(), experiences.size() - 1, 0);
  }

  return experiences.size() - 1;
}

// odom을 받아 현재 experience 기준 누적 이동량을 갱신한다.
// (dead-reckoning. 나중에 on_create_link()에서 Link 생성에 사용됨)
void ExperienceMap::on_odo(double vtrans, double vrot, double time_diff_s)
{
  // 속도 × 시간 = 거리/각도 변위
  vtrans = vtrans * time_diff_s;
  vrot = vrot * time_diff_s;

  // 방향 먼저 업데이트한 뒤, 그 방향으로 전진량을 적분
  accum_delta_facing = clip_rad_180(accum_delta_facing + vrot);
  accum_delta_x = accum_delta_x + vtrans * cos(accum_delta_facing);
  accum_delta_y = accum_delta_y + vtrans * sin(accum_delta_facing);
  accum_delta_time_s += time_diff_s;
}

// ============================================================================
// iterate — Graph Relaxation (Spring Embedding)
//
// odom 누적 오차를 보정하는 핵심 함수.
// loop closure 엣지가 추가되면 그래프에 모순(위치 불일치)이 생기는데,
// 이를 스프링처럼 서로 당겨서 점진적으로 해소한다.
//
// 알고리즘 (EXP_LOOPS번 반복):
//   모든 노드의 links_from을 순회하며 각 Link에 대해:
//   1) link_from이 "link 기준으로 link_to가 있어야 할 위치" 계산:
//        lx = link_from.x + d * cos(link_from.th + heading_rad)
//        ly = link_from.y + d * sin(link_from.th + heading_rad)
//   2) 실제 link_to 위치와 lx/ly의 오차를 EXP_CORRECTION 비율로 양쪽에 적용:
//        link_from += (link_to - expected) * EXP_CORRECTION
//        link_to   -= (link_to - expected) * EXP_CORRECTION
//   3) 방향(th_rad)도 같은 방식으로 보정
//
// EXP_CORRECTION = 0.5이면 두 노드가 기대 위치의 중간으로 이동
// EXP_LOOPS가 많을수록 한 스텝에서 더 많이 수렴
// ============================================================================
bool ExperienceMap::iterate()
{
  int i;
  unsigned int link_id;
  unsigned int exp_id;
  Experience * link_from, * link_to;
  Link * link;
  double lx, ly, df;

  for (i = 0; i < EXP_LOOPS; i++) {
    for (exp_id = 0; exp_id < experiences.size(); exp_id++) {
      link_from = &experiences[exp_id];

      for (link_id = 0; link_id < link_from->links_from.size(); link_id++) {
        link = &links[link_from->links_from[link_id]];
        link_to = &experiences[link->exp_to_id];

        // link_from 관점에서 link_to가 있어야 할 기대 위치 계산
        // (d: 거리, link_from.th_rad + heading_rad: 절대 방향)
        lx = link_from->x_m + link->d * cos(link_from->th_rad + link->heading_rad);
        ly = link_from->y_m + link->d * sin(link_from->th_rad + link->heading_rad);

        // 기대 위치와 실제 위치의 오차를 EXP_CORRECTION 비율로 양쪽 노드에 적용
        // (두 노드가 서로 반대 방향으로 당겨짐 → spring 효과)
        link_from->x_m += (link_to->x_m - lx) * EXP_CORRECTION;
        link_from->y_m += (link_to->y_m - ly) * EXP_CORRECTION;
        link_to->x_m -= (link_to->x_m - lx) * EXP_CORRECTION;
        link_to->y_m -= (link_to->y_m - ly) * EXP_CORRECTION;

        // 방향 오차 계산 및 보정
        // get_signed_delta_rad: 두 각도의 부호 있는 차이 반환 (-π, π]
        df = get_signed_delta_rad(link_from->th_rad + link->facing_rad, link_to->th_rad);
        link_from->th_rad = clip_rad_180(link_from->th_rad + df * EXP_CORRECTION);
        link_to->th_rad = clip_rad_180(link_to->th_rad - df * EXP_CORRECTION);
      }
    }
  }

  return true;
}

// 두 experience 사이에 Link를 생성한다.
// accum_delta_* 누적값으로 Link의 거리/방향을 채운다.
// loop closure 시 Pose Cell이 CREATE_EDGE 액션을 보내면 호출된다.
bool ExperienceMap::on_create_link(int exp_id_from, int exp_id_to, double rel_rad)
{
  Experience * current_exp = &experiences[exp_id_from];

  // 같은 방향의 Link가 이미 존재하면 중복 생성 방지
  for (unsigned int i = 0; i < experiences[exp_id_from].links_from.size(); i++) {
    if (links[experiences[current_exp_id].links_from[i]].exp_to_id == exp_id_to) {
      return false;
    }
  }
  // 반대 방향 Link가 있어도 중복으로 간주
  for (unsigned int i = 0; i < experiences[exp_id_to].links_from.size(); i++) {
    if (links[experiences[exp_id_to].links_from[i]].exp_to_id == exp_id_from) {
      return false;
    }
  }

  links.resize(links.size() + 1);
  Link * new_link = &(*(links.end() - 1));

  new_link->exp_to_id = exp_id_to;
  new_link->exp_from_id = exp_id_from;

  // d: 누적 이동량의 유클리드 거리 (m)
  new_link->d = sqrt(accum_delta_x * accum_delta_x + accum_delta_y * accum_delta_y);

  // heading_rad: exp_from.th_rad 기준으로 exp_to 방향의 상대각
  // atan2(dy, dx)는 이동 방향의 절대각, 여기서 exp_from의 th_rad를 뺀다
  new_link->heading_rad =
    get_signed_delta_rad(current_exp->th_rad, atan2(accum_delta_y, accum_delta_x));

  // facing_rad: exp_to에서 로봇이 향하는 방향 (exp_from.th_rad 기준 상대각)
  // rel_rad는 loop closure 시 시각 템플릿의 회전 보정값
  new_link->facing_rad =
    get_signed_delta_rad(current_exp->th_rad, clip_rad_180(accum_delta_facing + rel_rad));
  new_link->delta_time_s = accum_delta_time_s;

  // 양방향 탐색이 가능하도록 from/to 양쪽 모두에 등록
  experiences[exp_id_from].links_from.push_back(links.size() - 1);
  experiences[exp_id_to].links_to.push_back(links.size() - 1);

  return true;
}

// 현재 experience를 다른 노드로 전환한다.
// Pose Cell이 SET_NODE 또는 CREATE_EDGE 액션을 보낼 때 호출된다.
// 전환 시 odom 누적값(accum_delta_*)을 리셋한다.
int ExperienceMap::on_set_experience(int new_exp_id, double rel_rad)
{
  if (new_exp_id > (int)experiences.size() - 1) {
    return 0;  // 유효하지 않은 ID
  }

  if (new_exp_id == current_exp_id) {
    return 1;  // 이미 현재 노드이면 무시
  }

  prev_exp_id = current_exp_id;
  current_exp_id = new_exp_id;

  // 새 노드로 이동했으므로 odom 누적값 리셋
  accum_delta_x = 0;
  accum_delta_y = 0;
  // 새 노드의 방향 + 회전 보정값으로 초기 방향 설정
  accum_delta_facing = clip_rad_180(experiences[current_exp_id].th_rad + rel_rad);

  relative_rad = rel_rad;

  return 1;
}

struct compare
{
  bool operator()(const Experience * exp1, const Experience * exp2)
  {
    return exp1->time_from_current_s > exp2->time_from_current_s;
  }
};

double exp_euclidean_m(Experience * exp1, Experience * exp2)
{
  return sqrt(
    (double)((exp1->x_m - exp2->x_m) * (exp1->x_m - exp2->x_m) + (exp1->y_m - exp2->y_m) *
    (exp1->y_m - exp2->y_m)));
}

double ExperienceMap::dijkstra_distance_between_experiences(int id1, int id2)
{
  double link_time_s;
  unsigned int id;

  std::priority_queue<Experience *, std::vector<Experience *>, compare> exp_heap;

  for (id = 0; id < experiences.size(); id++) {
    experiences[id].time_from_current_s = DBL_MAX;
    exp_heap.push(&experiences[id]);
  }

  experiences[id1].time_from_current_s = 0;
  goal_path_final_exp_id = current_exp_id;

  while (!exp_heap.empty()) {
    std::make_heap(
      const_cast<Experience **>(&exp_heap.top()),
      const_cast<Experience **>(&exp_heap.top()) + exp_heap.size(), compare());

    Experience * exp = exp_heap.top();
    if (exp->time_from_current_s == DBL_MAX) {
      return DBL_MAX;
    }
    exp_heap.pop();

    for (id = 0; id < exp->links_to.size(); id++) {
      Link * link = &links[exp->links_to[id]];
      link_time_s = exp->time_from_current_s + link->delta_time_s;
      if (link_time_s < experiences[link->exp_from_id].time_from_current_s) {
        experiences[link->exp_from_id].time_from_current_s = link_time_s;
        experiences[link->exp_from_id].goal_to_current = exp->id;
      }
    }

    for (id = 0; id < exp->links_from.size(); id++) {
      Link * link = &links[exp->links_from[id]];
      link_time_s = exp->time_from_current_s + link->delta_time_s;
      if (link_time_s < experiences[link->exp_to_id].time_from_current_s) {
        experiences[link->exp_to_id].time_from_current_s = link_time_s;
        experiences[link->exp_to_id].goal_to_current = exp->id;
      }
    }

    if (exp->id == id2) {
      return exp->time_from_current_s;
    }
  }

  // DB added to stop warning
  return DBL_MAX;
}

// return true if path to goal found
bool ExperienceMap::calculate_path_to_goal(double time_s)
{
  unsigned int id;
  waypoint_exp_id = -1;

  if (goal_list.size() == 0) {
    return false;
  }

  // check if we are within thres of the goal or timeout
  if (
    exp_euclidean_m(&experiences[current_exp_id], &experiences[goal_list[0]]) < 0.1 ||
    ((goal_timeout_s != 0) && time_s > goal_timeout_s))
  {
    if (goal_timeout_s != 0 && time_s > goal_timeout_s) {
      //      cout << "Timed out reaching goal ... sigh" << endl;
      goal_success = false;
    }
    if (exp_euclidean_m(&experiences[current_exp_id], &experiences[goal_list[0]]) < 0.1) {
      goal_success = true;
      //     cout << "Goal reached ... yay!" << endl;
    }
    goal_list.pop_front();
    goal_timeout_s = 0;

    for (id = 0; id < experiences.size(); id++) {
      experiences[id].time_from_current_s = DBL_MAX;
    }
  }

  if (goal_list.size() == 0) {
    return false;
  }

  if (goal_timeout_s == 0) {
    double link_time_s;

    std::priority_queue<Experience *, std::vector<Experience *>, compare> exp_heap;

    for (id = 0; id < experiences.size(); id++) {
      experiences[id].time_from_current_s = DBL_MAX;
      exp_heap.push(&experiences[id]);
    }

    experiences[current_exp_id].time_from_current_s = 0;
    goal_path_final_exp_id = current_exp_id;

    std::make_heap(
      const_cast<Experience **>(&exp_heap.top()),
      const_cast<Experience **>(&exp_heap.top()) + exp_heap.size(), compare());

    while (!exp_heap.empty()) {
      Experience * exp = exp_heap.top();
      if (exp->time_from_current_s == DBL_MAX) {
        cout << "Unable to find path to goal" << endl;
        goal_list.pop_front();
        return false;
      }
      exp_heap.pop();

      for (id = 0; id < exp->links_to.size(); id++) {
        Link * link = &links[exp->links_to[id]];
        link_time_s = exp->time_from_current_s + link->delta_time_s;
        if (link_time_s < experiences[link->exp_from_id].time_from_current_s) {
          experiences[link->exp_from_id].time_from_current_s = link_time_s;
          experiences[link->exp_from_id].goal_to_current = exp->id;
        }
      }

      for (id = 0; id < exp->links_from.size(); id++) {
        Link * link = &links[exp->links_from[id]];
        link_time_s = exp->time_from_current_s + link->delta_time_s;
        if (link_time_s < experiences[link->exp_to_id].time_from_current_s) {
          experiences[link->exp_to_id].time_from_current_s = link_time_s;
          experiences[link->exp_to_id].goal_to_current = exp->id;
        }
      }

      if (!exp_heap.empty()) {
        std::make_heap(
          const_cast<Experience **>(&exp_heap.top()),
          const_cast<Experience **>(&exp_heap.top()) + exp_heap.size(), compare());
      }
    }

    // now do the current to goal links
    unsigned int trace_exp_id = goal_list[0];
    while (trace_exp_id != current_exp_id) {
      experiences[experiences[trace_exp_id].goal_to_current].current_to_goal = trace_exp_id;
      trace_exp_id = experiences[trace_exp_id].goal_to_current;
    }

    // means we need a new time out
    if (goal_timeout_s == 0) {
      goal_timeout_s = time_s + experiences[goal_list[0]].time_from_current_s;
      cout << "Goal timeout in " << goal_timeout_s - time_s << "s" << endl;
    }
  }

  return true;
}

bool ExperienceMap::get_goal_waypoint()
{
  if (goal_list.size() == 0) {
    return false;
  }

  waypoint_exp_id = -1;

  double dist;
  unsigned int trace_exp_id = goal_list[0];
  Experience * robot_exp = &experiences[current_exp_id];

  while (trace_exp_id != goal_path_final_exp_id) {
    dist = exp_euclidean_m(&experiences[trace_exp_id], robot_exp);
    waypoint_exp_id = experiences[trace_exp_id].id;
    if (dist < 0.2) {
      break;
    }
    trace_exp_id = experiences[trace_exp_id].goal_to_current;
  }

  if (waypoint_exp_id == -1) {
    waypoint_exp_id = current_exp_id;
  }

  return true;
}

void ExperienceMap::add_goal(double x_m, double y_m)
{
  int min_id = -1;
  double min_dist = DBL_MAX;
  double dist;

  if (MAX_GOALS != 0 && goal_list.size() >= MAX_GOALS) {
    return;
  }

  for (unsigned int i = 0; i < experiences.size(); i++) {
    dist = sqrt(
      (experiences[i].x_m - x_m) * (experiences[i].x_m - x_m) +
      (experiences[i].y_m - y_m) * (experiences[i].y_m - y_m));
    if (dist < min_dist) {
      min_id = i;
      min_dist = dist;
    }
  }

  if (min_dist < 0.1) {
    add_goal(min_id);
  }
}

double ExperienceMap::get_subgoal_m() const
{
  return waypoint_exp_id == -1 ?
         0 :
         sqrt(
    (double)pow(
      (experiences[waypoint_exp_id].x_m - experiences[current_exp_id].x_m), 2) +
    (double)pow(
      (experiences[waypoint_exp_id].y_m - experiences[current_exp_id].y_m), 2));
}

double ExperienceMap::get_subgoal_rad() const
{
  if (waypoint_exp_id == -1) {
    return 0;
  } else {
    double curr_goal_rad = atan2(
      (double)(experiences[waypoint_exp_id].y_m - experiences[current_exp_id].y_m),
      (double)(experiences[waypoint_exp_id].x_m - experiences[current_exp_id].x_m));
    return get_signed_delta_rad(experiences[current_exp_id].th_rad, curr_goal_rad);
  }
}

}  // namespace ratslam
