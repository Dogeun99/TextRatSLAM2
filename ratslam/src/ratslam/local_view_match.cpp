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

// This file implements the LocalViewMatch class for RatSLAM.
// All code is written to be compatible with ROS 2 and follows ROS 2 C++ style guidelines.
// For code style, see ament_uncrustify, ament_cpplint, and ament_clang_format.

#include "local_view_match.h"

#include <assert.h>
#include <stdlib.h>
#include <string.h>

#include <iomanip>
#include <iostream>

#include "utils.h"
using namespace std;
#include <stdio.h>

#include <algorithm>
#include <boost/foreach.hpp>

namespace ratslam
{

LocalViewMatch::LocalViewMatch(
  double vt_min_patch_normalisation_std, int vt_patch_normalisation, double vt_normalisation,
  int vt_shift_match, int vt_step_match, int vt_panoramic, double vt_match_threshold,
  bool vt_threshold_condition, int template_x_size, int template_y_size, int image_crop_x_min,
  int image_crop_x_max, int image_crop_y_min, int image_crop_y_max)
{
  VT_MIN_PATCH_NORMALISATION_STD = vt_min_patch_normalisation_std;
  VT_PATCH_NORMALISATION = vt_patch_normalisation;
  VT_NORMALISATION = vt_normalisation;
  VT_SHIFT_MATCH = vt_shift_match;
  VT_STEP_MATCH = vt_step_match;
  VT_PANORAMIC = vt_panoramic;
  VT_MATCH_THRESHOLD = vt_match_threshold;
  VT_THRESHOLD_CONDITION = vt_threshold_condition;
  TEMPLATE_X_SIZE = template_x_size;
  TEMPLATE_Y_SIZE = template_y_size;
  IMAGE_VT_X_RANGE_MIN = image_crop_x_min;
  IMAGE_VT_X_RANGE_MAX = image_crop_x_max;
  IMAGE_VT_Y_RANGE_MIN = image_crop_y_min;
  IMAGE_VT_Y_RANGE_MAX = image_crop_y_max;

  TEMPLATE_SIZE = TEMPLATE_X_SIZE * TEMPLATE_Y_SIZE;
  templates.reserve(10000);
  current_view.resize(TEMPLATE_SIZE);
  current_vt = 0;
  prev_vt = 0;
}

LocalViewMatch::~LocalViewMatch() {}

void LocalViewMatch::on_image(
  const unsigned char * view_rgb, bool greyscale, unsigned int image_width,
  unsigned int image_height)
{
  if (view_rgb == NULL) {
    return;
  }

  IMAGE_WIDTH = image_width;
  IMAGE_HEIGHT = image_height;

  // -1은 "이미지 끝까지"를 의미하는 sentinel 값 → 실제 크기로 대체
  if (IMAGE_VT_X_RANGE_MAX == -1) {
    IMAGE_VT_X_RANGE_MAX = IMAGE_WIDTH;
  }
  if (IMAGE_VT_Y_RANGE_MAX == -1) {
    IMAGE_VT_Y_RANGE_MAX = IMAGE_HEIGHT;
  }

  this->view_rgb = view_rgb;
  this->greyscale = greyscale;

  // 1단계: 이미지를 저해상도 double 배열(current_view)로 변환
  convert_view_to_view_template(greyscale);

  // 2단계: 이전 ID를 저장한 뒤 비교 수행
  prev_vt = get_current_vt();
  unsigned int vt_match_id;
  compare(vt_error, vt_match_id);  // 모든 저장 템플릿과 SAD 비교 → 최선 매칭 결과 반환

  // 3단계: loop closure 판단
  if ((vt_error <= VT_MATCH_THRESHOLD) && VT_THRESHOLD_CONDITION) {
    // 기존 장소 재인식 — VTM (View Template Match)
    set_current_vt((int)vt_match_id);
    cout << "VTM[" << setw(4) << get_current_vt() << "] " << endl;
    cout.flush();
  } else {
    // 새 장소 — VTN (View Template New)
    // 회전 오프셋 없이 새 템플릿 생성
    vt_relative_rad = 0;
    set_current_vt(create_template());
    cout << "VTN[" << setw(4) << get_current_vt() << "] " << endl;
    cout.flush();
  }
}

void LocalViewMatch::clip_view_x_y(int & x, int & y)
{
  if (x < 0) {
    x = 0;
  } else if (x > TEMPLATE_X_SIZE - 1) {
    x = TEMPLATE_X_SIZE - 1;
  }

  if (y < 0) {
    y = 0;
  } else if (y > TEMPLATE_Y_SIZE - 1) {
    y = TEMPLATE_Y_SIZE - 1;
  }
}

// ============================================================================
// convert_view_to_view_template
//
// 이미지(raw 픽셀) → current_view(정규화된 double 배열) 변환
//
// 변환 순서:
//   1) ROI(IMAGE_VT_X/Y_RANGE_MIN/MAX) 내에서 블록 평균을 내려
//      TEMPLATE_X_SIZE × TEMPLATE_Y_SIZE 크기로 축소
//      - 각 블록의 평균 픽셀값 / 255 → [0, 1] 범위의 double
//   2) 전역 정규화 (VT_NORMALISATION > 0):
//      current_view[i] = clamp(current_view[i] * VT_NORMALISATION / avg, 0, 1)
//      → 전체 밝기 변화(조명) 보상
//   3) 패치 정규화 (VT_PATCH_NORMALISATION > 0):
//      각 픽셀 주변 ±patch_size 영역의 로컬 z-score 계산
//      patch_std < VT_MIN_PATCH_NORMALISATION_STD → 0.5로 고정 (평탄 영역)
//      아니면 → clamp((val - mean)/std + 3) / 6, 0, 1)
//      → 로컬 조명 차이와 텍스처 없는 영역 보상
//   4) current_mean 계산 → compare()의 사전 필터에 사용
// ============================================================================
void LocalViewMatch::convert_view_to_view_template(bool grayscale)
{
  int data_next = 0;
  int sub_range_x = IMAGE_VT_X_RANGE_MAX - IMAGE_VT_X_RANGE_MIN;
  int sub_range_y = IMAGE_VT_Y_RANGE_MAX - IMAGE_VT_Y_RANGE_MIN;
  // 각 블록이 몇 픽셀을 담당하는지 계산
  int x_block_size = sub_range_x / TEMPLATE_X_SIZE;
  int y_block_size = sub_range_y / TEMPLATE_Y_SIZE;
  int pos;

  for (unsigned int i; i < current_view.size(); i++) {
    current_view[i] = 0;
  }

  if (grayscale) {
    for (int y_block = IMAGE_VT_Y_RANGE_MIN, y_block_count = 0; y_block_count < TEMPLATE_Y_SIZE;
      y_block += y_block_size, y_block_count++)
    {
      for (int x_block = IMAGE_VT_X_RANGE_MIN, x_block_count = 0; x_block_count < TEMPLATE_X_SIZE;
        x_block += x_block_size, x_block_count++)
      {
        for (int x = x_block; x < (x_block + x_block_size); x++) {
          for (int y = y_block; y < (y_block + y_block_size); y++) {
            pos = (x + y * IMAGE_WIDTH);
            current_view[data_next] += (double)(view_rgb[pos]);
          }
        }
        current_view[data_next] /= (255.0);
        current_view[data_next] /= (x_block_size * y_block_size);
        data_next++;
      }
    }
  } else {
    for (int y_block = IMAGE_VT_Y_RANGE_MIN, y_block_count = 0; y_block_count < TEMPLATE_Y_SIZE;
      y_block += y_block_size, y_block_count++)
    {
      for (int x_block = IMAGE_VT_X_RANGE_MIN, x_block_count = 0; x_block_count < TEMPLATE_X_SIZE;
        x_block += x_block_size, x_block_count++)
      {
        for (int x = x_block; x < (x_block + x_block_size); x++) {
          for (int y = y_block; y < (y_block + y_block_size); y++) {
            pos = (x + y * IMAGE_WIDTH) * 3;
            current_view[data_next] +=
              ((double)(view_rgb[pos]) + (double)(view_rgb[pos + 1]) + (double)(view_rgb[pos + 2]));
          }
        }
        current_view[data_next] /= (255.0 * 3.0);
        current_view[data_next] /= (x_block_size * y_block_size);

        data_next++;
      }
    }
  }

  if (VT_NORMALISATION > 0) {
    double avg_value = 0;

    for (unsigned int i = 0; i < current_view.size(); i++) {
      avg_value += current_view[i];
    }

    avg_value /= current_view.size();

    for (unsigned int i = 0; i < current_view.size(); i++) {
      current_view[i] =
        std::max(0.0, std::min(current_view[i] * VT_NORMALISATION / avg_value, 1.0));
    }
  }

  // now do patch normalisation
  // +- patch size on the pixel, ie 4 will give a 9x9
  if (VT_PATCH_NORMALISATION > 0) {
    int patch_size = VT_PATCH_NORMALISATION;
    int patch_total = (patch_size * 2 + 1) * (patch_size * 2 + 1);
    double patch_sum;
    double patch_mean;
    double patch_std;
    int patch_x_clip;
    int patch_y_clip;

    // first make a copy of the view
    std::vector<double> current_view_copy;
    current_view_copy.resize(current_view.size());
    for (unsigned int i = 0; i < current_view.size(); i++) {
      current_view_copy[i] = current_view[i];
    }

    // this code could be significantly optimimised ....
    for (int x = 0; x < TEMPLATE_X_SIZE; x++) {
      for (int y = 0; y < TEMPLATE_Y_SIZE; y++) {
        patch_sum = 0;
        for (int patch_x = x - patch_size; patch_x < x + patch_size + 1; patch_x++) {
          for (int patch_y = y - patch_size; patch_y < y + patch_size + 1; patch_y++) {
            patch_x_clip = patch_x;
            patch_y_clip = patch_y;
            clip_view_x_y(patch_x_clip, patch_y_clip);

            patch_sum += current_view_copy[patch_x_clip + patch_y_clip * TEMPLATE_X_SIZE];
          }
        }
        patch_mean = patch_sum / patch_total;

        patch_sum = 0;
        for (int patch_x = x - patch_size; patch_x < x + patch_size + 1; patch_x++) {
          for (int patch_y = y - patch_size; patch_y < y + patch_size + 1; patch_y++) {
            patch_x_clip = patch_x;
            patch_y_clip = patch_y;
            clip_view_x_y(patch_x_clip, patch_y_clip);

            patch_sum +=
              ((current_view_copy[patch_x_clip + patch_y_clip * TEMPLATE_X_SIZE] - patch_mean) *
              (current_view_copy[patch_x_clip + patch_y_clip * TEMPLATE_X_SIZE] - patch_mean));
          }
        }

        patch_std = sqrt(patch_sum / patch_total);

        if (patch_std < VT_MIN_PATCH_NORMALISATION_STD) {
          current_view[x + y * TEMPLATE_X_SIZE] = 0.5;
        } else {
          current_view[x + y * TEMPLATE_X_SIZE] = max(
            (double)0,
            min(
              1.0, (((current_view_copy[x + y * TEMPLATE_X_SIZE] - patch_mean) / patch_std) + 3.0) /
              6.0));
        }
      }
    }
  }

  double sum = 0;

  // find the mean of the data
  for (int i = 0; i < current_view.size(); i++) {
    sum += current_view[i];
  }

  current_mean = sum / current_view.size();
}

// create and add a visual template to the collection
int LocalViewMatch::create_template()
{
  templates.resize(templates.size() + 1);
  VisualTemplate * new_template = &(*(templates.end() - 1));

  new_template->id = templates.size() - 1;
  double * data_ptr = &current_view[0];
  new_template->data.reserve(TEMPLATE_SIZE);
  for (int i = 0; i < TEMPLATE_SIZE; i++) {
    new_template->data.push_back(*(data_ptr++));
  }

  new_template->mean = current_mean;

  return templates.size() - 1;
}

// ============================================================================
// compare — 전체 템플릿 DB와 SAD 비교하여 최선 매칭을 찾는 함수
//
// 비파노라마 모드 (VT_PANORAMIC == 0):
//   - 사전 필터: |current_mean - vt.mean| > VT_MATCH_THRESHOLD + 0.005 이면 skip
//   - offset = 0 ~ VT_SHIFT_MATCH*2 범위를 VT_STEP_MATCH 간격으로 shift
//   - 유효 픽셀: x축 VT_SHIFT_MATCH ~ TEMPLATE_X_SIZE - VT_SHIFT_MATCH
//   - cdiff = Σ |current[x + SHIFT] - template[x + offset]| / 유효픽셀수
//   - vt_relative_rad = 0 (shift는 계산하지만 min_offset을 0으로 고정)
//
// 파노라마 모드 (VT_PANORAMIC == 1):
//   - offset = 0 ~ TEMPLATE_X_SIZE (전 범위 wrap-around shift)
//   - 전체 TEMPLATE_SIZE 픽셀 비교
//   - vt_relative_rad = min_offset / TEMPLATE_X_SIZE * 2π → [-π, π]
//
// 출력:
//   vt_err      — 정규화된 최소 SAD (범위 [0, 1])
//   vt_match_id — 최선 매칭 템플릿 ID
// ============================================================================
void LocalViewMatch::compare(double & vt_err, unsigned int & vt_match_id)
{
  if (templates.size() == 0) {
    vt_err = DBL_MAX;
    vt_error = vt_err;
    return;
  }

  double * data = &current_view[0];
  double mindiff, cdiff;
  mindiff = DBL_MAX;

  double diff;
  int it_diff;

  vt_err = DBL_MAX;
  int min_template = 0;

  double * template_ptr;
  double * column_ptr;
  double * template_row_ptr;
  double * column_row_ptr;
  double * template_start_ptr;
  double * column_start_ptr;
  int row_size;
  int sub_row_size;
  double * column_end_ptr;
  VisualTemplate vt;
  int min_offset;

  int offset;
  // epsilon: 평균 필터링 시 부동소수점 오차 여유값
  double epsilon = 0.005;

  vt_data.clear();
  vt_data.reserve(templates.size());
  it_diff = 0;
  cout << "Templates: " << templates.size() << endl;
  cout.flush();

  auto begin = std::chrono::high_resolution_clock::now();

  if (VT_PANORAMIC) {
    BOOST_FOREACH(vt, templates) {
      if (abs(current_mean - vt.mean) > VT_MATCH_THRESHOLD + epsilon) {
        continue;
      }

      // for each vt try matching the view at different offsets
      // try to fast break based on error already great than previous errors
      // handles 2d images shifting only in the x direction
      // note I haven't tested on a 1d yet.
      for (offset = 0; offset < TEMPLATE_X_SIZE; offset += VT_STEP_MATCH) {
        cdiff = 0;
        template_start_ptr = &vt.data[0] + offset;
        column_start_ptr = &data[0];
        row_size = TEMPLATE_X_SIZE;
        column_end_ptr = &data[0] + TEMPLATE_SIZE - offset;
        sub_row_size = TEMPLATE_X_SIZE - offset;

        // do from offset to end
        for (column_row_ptr = column_start_ptr, template_row_ptr = template_start_ptr;
          column_row_ptr < column_end_ptr;
          column_row_ptr += row_size, template_row_ptr += row_size)
        {
          for (column_ptr = column_row_ptr, template_ptr = template_row_ptr;
            column_ptr < column_row_ptr + sub_row_size; column_ptr++, template_ptr++)
          {
            cdiff += abs(*column_ptr - *template_ptr);
          }

          // fast breaks
          if (cdiff > mindiff) {
            break;
          }
        }

        // do from start to offset
        template_start_ptr = &vt.data[0];
        column_start_ptr = &data[0] + TEMPLATE_X_SIZE - offset;
        row_size = TEMPLATE_X_SIZE;
        column_end_ptr = &data[0] + TEMPLATE_SIZE;
        sub_row_size = offset;
        for (column_row_ptr = column_start_ptr, template_row_ptr = template_start_ptr;
          column_row_ptr < column_end_ptr;
          column_row_ptr += row_size, template_row_ptr += row_size)
        {
          for (column_ptr = column_row_ptr, template_ptr = template_row_ptr;
            column_ptr < column_row_ptr + sub_row_size; column_ptr++, template_ptr++)
          {
            cdiff += abs(*column_ptr - *template_ptr);
          }

          // fast breaks
          if (cdiff > mindiff) {
            break;
          }
        }

        if (cdiff < mindiff) {
          mindiff = cdiff;
          min_template = vt.id;
          min_offset = offset;
        }
      }
    }

    // 파노라마 shift → 회전 각도 변환: [0, TEMPLATE_X_SIZE) → [0, 2π) → (-π, π]
    vt_relative_rad = (double)min_offset / TEMPLATE_X_SIZE * 2.0 * M_PI;
    if (vt_relative_rad > M_PI) {
      vt_relative_rad = vt_relative_rad - 2.0 * M_PI;
    }
    // 전체 픽셀로 정규화 → [0, 1] 범위
    vt_err = mindiff / (double)TEMPLATE_SIZE;
    vt_match_id = min_template;

    vt_error = vt_err;

  } else {
    BOOST_FOREACH(vt, templates) {
      diff = 0;
      it_diff++;

      if (VT_THRESHOLD_CONDITION == true) {
        if (abs(current_mean - vt.mean) > VT_MATCH_THRESHOLD + epsilon) {
          continue;
        }
      }

      // for each vt try matching the view at different offsets
      // try to fast break based on error already great than previous errors
      // handles 2d images shifting only in the x direction
      // note I haven't tested on a 1d yet.
      for (offset = 0; offset < VT_SHIFT_MATCH * 2 + 1; offset += VT_STEP_MATCH) {
        cdiff = 0;
        template_start_ptr = &vt.data[0] + offset;
        column_start_ptr = &data[0] + VT_SHIFT_MATCH;
        row_size = TEMPLATE_X_SIZE;
        column_end_ptr = &data[0] + TEMPLATE_SIZE - VT_SHIFT_MATCH;
        sub_row_size = TEMPLATE_X_SIZE - 2 * VT_SHIFT_MATCH;

        for (column_row_ptr = column_start_ptr, template_row_ptr = template_start_ptr;
          column_row_ptr < column_end_ptr;
          column_row_ptr += row_size, template_row_ptr += row_size)
        {
          for (column_ptr = column_row_ptr, template_ptr = template_row_ptr;
            column_ptr < column_row_ptr + sub_row_size; column_ptr++, template_ptr++)
          {
            cdiff += abs(*column_ptr - *template_ptr);
          }

          // fast breaks
          if (VT_THRESHOLD_CONDITION == true) {
            if (cdiff > mindiff) {
              break;
            }
          }
        }

        if (cdiff < mindiff) {
          mindiff = cdiff;
          min_template = vt.id;
          min_offset = 0;
        }
      }

      diff = cdiff;
      vt_data.push_back(diff / (double)(TEMPLATE_SIZE - 2 * VT_SHIFT_MATCH * TEMPLATE_Y_SIZE));
    }

    // 비파노라마 모드에서는 회전 오프셋 없음
    vt_relative_rad = 0;
    // 유효 픽셀 수(shift 여백 제외)로 정규화 → [0, 1] 범위
    vt_err = mindiff / (double)(TEMPLATE_SIZE - 2 * VT_SHIFT_MATCH * TEMPLATE_Y_SIZE);
    vt_match_id = min_template;

    cout << "Iteration: " << it_diff << endl;
    cout.flush();

    vt_error = vt_err;
  }
  auto end = std::chrono::high_resolution_clock::now();
  auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin);
  vt_elapsed_time.push_back(elapsed.count() * 1e-6);
  printf("Time measured: %.9f seconds.\n", elapsed.count() * 1e-9);
}

}  // namespace ratslam
