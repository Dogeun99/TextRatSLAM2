/*
 * openRatSLAM
 *
 * utils - General purpose utility helper functions mainly for angles and readings settings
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
/*
 * The LocalViewMatch class is responsible for looking up images
 * and finding the best matching image and a score for how well the image
 * matches.
 */

#ifndef _VISUAL_TEMPLATE_MATCH_H_
#define _VISUAL_TEMPLATE_MATCH_H_

#include <float.h>
#include <stdlib.h>
#include <string.h>

#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <vector>

#define _USE_MATH_DEFINES
#include <boost/property_tree/ini_parser.hpp>

#include "math.h"
using boost::property_tree::ptree;

#include <boost/serialization/access.hpp>
#include <boost/serialization/utility.hpp>
#include <boost/serialization/vector.hpp>

namespace ratslam
{

// ============================================================================
// VisualTemplate — "장소"를 기억하는 단위 구조체
//
// 이미지 한 장을 (TEMPLATE_X_SIZE × TEMPLATE_Y_SIZE) 크기의
// 저해상도 double 배열로 압축해서 저장한다.
// 새 이미지가 들어올 때마다 이 배열들과 SAD로 비교한다.
// ============================================================================
  struct VisualTemplate
  {
    unsigned int id;           // 0-based 순차 번호. 생성 순서가 곧 ID
    std::vector<double> data;  // 정규화된 intensity 값 배열 [0, 1], 크기 = TEMPLATE_SIZE
    double mean;               // data 전체 평균. compare() 사전 필터링에 사용
                               // (평균이 크게 다른 template은 SAD 계산 자체를 스킵)

    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & id;
      ar & data;
      ar & mean;
    }
  };

// ============================================================================
// LocalViewMatch — 장소 재인식 (시각적 loop closure) 담당 클래스
//
// 동작 개요:
//   1) 새 이미지 → ROI 크롭 → 저해상도 1D/2D 템플릿으로 변환
//   2) 기존 모든 템플릿과 SAD(Sum of Absolute Difference) 비교
//   3) 최소 SAD < vt_match_threshold 이면 기존 장소 재인식 (loop closure)
//      그렇지 않으면 새 템플릿 생성 (새 장소)
//   4) 결과(current_vt, relative_rad)를 getter로 제공
//
// 핵심 파라미터:
//   VT_MATCH_THRESHOLD   — loop closure 판단 임계값 (낮을수록 엄격)
//   VT_SHIFT_MATCH       — shift 비교 범위 (px). 카메라 회전 보상
//   TEMPLATE_X/Y_SIZE    — 저해상도 템플릿 크기. 클수록 정확하지만 느림
// ============================================================================
  class LocalViewMatch
  {
public:
    friend class LocalViewScene;

    LocalViewMatch(
      double vt_min_patch_normalisation_std, int vt_patch_normalisation, double vt_normalisation,
      int vt_shift_match, int vt_step_match, int vt_panoramic, double vt_match_threshold,
      bool vt_threshold_condition, int template_x_size, int template_y_size, int image_crop_x_min,
      int image_crop_x_max, int image_crop_y_min, int image_crop_y_max);

    ~LocalViewMatch();

    // 이미지 1프레임을 처리해서 current_vt, vt_relative_rad를 갱신한다.
    // → main_lv.cpp의 image_callback에서 프레임마다 호출
    void on_image(
      const unsigned char * view_rgb, bool greyscale, unsigned int image_width,
      unsigned int image_height);

    // 현재 매칭된(또는 새로 생성된) 템플릿 ID 반환
    int get_current_vt() {return current_vt;}

    // 매칭 시 발생한 회전 오프셋 (rad). Pose Cell 보정에 사용
    double get_relative_rad() {return vt_relative_rad;}

    std::vector < double > get_data() {
      return vt_data;
    }

    std::vector < double > get_elapsed_time() {
      return vt_elapsed_time;
    }

    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & VT_SHIFT_MATCH;
      ar & VT_STEP_MATCH;
      ar & VT_MATCH_THRESHOLD;
      ar & TEMPLATE_SIZE;
      ar & IMAGE_WIDTH;
      ar & IMAGE_HEIGHT;
      ar & IMAGE_VT_X_RANGE_MIN;
      ar & IMAGE_VT_X_RANGE_MAX;
      ar & IMAGE_VT_Y_RANGE_MIN;
      ar & IMAGE_VT_Y_RANGE_MAX;
      ar & TEMPLATE_X_SIZE;
      ar & TEMPLATE_Y_SIZE;
      ar & VT_PATCH_NORMALISATION;
      ar & VT_MIN_PATCH_NORMALISATION_STD;
      ar & VT_NORMALISATION;
      ar & VT_PANORAMIC;

      ar & templates;
      ar & current_view;
      ar & current_mean;
      ar & image_size;
      ar & current_vt;
      ar & vt_error;
      ar & prev_vt;
      ar & vt_relative_rad;
    }

private:
    friend class boost::serialization::access;

    LocalViewMatch() {
    }

    // 저해상도 템플릿 좌표를 유효 범위 내로 클리핑 (패치 정규화 경계 처리용)
    void clip_view_x_y(int & x, int & y);

    // current_view를 새 VisualTemplate으로 만들어 templates 벡터에 추가
    // 반환값: 새 템플릿의 ID (= templates.size() - 1)
    int create_template();

    // current_vt를 변경하면서 prev_vt도 갱신
    void set_current_vt(int id)
    {
      if (current_vt != id) {
        prev_vt = current_vt;
      }
      current_vt = id;
    }

    // 이미지 raw 픽셀 → current_view (정규화된 double 배열) 변환
    // 순서: ROI 크롭 → 블록 평균 → 전역 정규화 → 패치 정규화 → mean 계산
    void convert_view_to_view_template(bool grayscale);

    // 현재 current_view를 모든 저장 템플릿과 SAD 비교
    // 결과: vt_err (정규화된 최소 SAD), vt_match_id (최선 매칭 템플릿 ID)
    void compare(double & vt_err, unsigned int & vt_match_id);

    // ── 비교 파라미터 ──
    int VT_SHIFT_MATCH;            // shift 비교 최대 범위 (픽셀). 클수록 회전 보상 범위 ↑
    int VT_STEP_MATCH;             // shift 비교 간격. 크면 빠르지만 해상도 ↓

    double VT_MATCH_THRESHOLD;     // loop closure 판단 임계값. 이 값 이하 → 기존 장소
    bool VT_THRESHOLD_CONDITION;   // false이면 항상 새 템플릿 생성 (임계값 비활성)
    int TEMPLATE_SIZE;             // TEMPLATE_X_SIZE * TEMPLATE_Y_SIZE

    // ── 이미지 파라미터 ──
    int IMAGE_WIDTH;               // 입력 이미지 너비 (on_image 호출 시 갱신)
    int IMAGE_HEIGHT;              // 입력 이미지 높이
    int IMAGE_VT_X_RANGE_MIN;      // 사용할 이미지 ROI x 시작
    int IMAGE_VT_X_RANGE_MAX;      // ROI x 끝 (-1이면 IMAGE_WIDTH로 대체)
    int IMAGE_VT_Y_RANGE_MIN;      // ROI y 시작
    int IMAGE_VT_Y_RANGE_MAX;      // ROI y 끝
    int TEMPLATE_X_SIZE;           // 저해상도 템플릿 가로 크기
    int TEMPLATE_Y_SIZE;           // 저해상도 템플릿 세로 크기

    // ── 정규화 파라미터 ──
    int VT_PATCH_NORMALISATION;            // 0이면 패치 정규화 비활성. 양수면 패치 반경
    double VT_MIN_PATCH_NORMALISATION_STD; // 패치 std가 이 값 미만이면 0.5로 고정 (평탄 영역 처리)
    double VT_NORMALISATION;               // 0이면 전역 정규화 비활성. 양수면 스케일 계수
    int VT_PANORAMIC;                      // 1이면 파노라마 모드: 전 범위 wrap-around shift

    // ── 내부 상태 ──
    std::vector<VisualTemplate> templates;  // 장소 DB. 10000개 reserved, 삭제 없음
    std::vector<double> current_view;       // 현재 프레임의 정규화된 템플릿 벡터

    int image_size;
    int current_vt;          // 현재 장소의 템플릿 ID
    double current_mean;     // current_view의 평균 (사전 필터링용)
    double vt_error;         // 가장 가까운 템플릿의 정규화 SAD 값
    int prev_vt;             // 직전 프레임의 템플릿 ID
    double vt_relative_rad;  // 매칭 shift → 변환된 회전 오프셋 (rad)
    std::vector<double> vt_data;         // 각 템플릿의 SAD 점수 목록 (시각화용)
    std::vector<double> vt_elapsed_time; // 비교 소요 시간 기록 (성능 측정용)

    const unsigned char * view_rgb;  // on_image()에서 받은 raw 픽셀 포인터
    bool greyscale;                  // true: 1byte/pixel, false: BGR 3byte/pixel
  };

}  // namespace ratslam

#endif  // _VISUAL_TEMPLATE_MATCH_H_
