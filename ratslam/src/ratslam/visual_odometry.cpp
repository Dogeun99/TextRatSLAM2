/*
 * openRatSLAM
 *
 * visual_odometry - Visual odometry computation for RatSLAM using image intensity profiles.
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

#include "visual_odometry.h"

#include "utils.h"

// This file implements the VisualOdometry class for RatSLAM, which computes
// translational and rotational odometry from image intensity profiles.
// All code is written to be compatible with ROS 2 and follows ROS 2 C++ style guidelines.
// For code style, see ament_uncrustify, ament_cpplint, and ament_clang_format.

namespace ratslam
{

// Constructor: initializes the visual odometry parameters.
VisualOdometry::VisualOdometry(
  int vtrans_image_x_min, int vtrans_image_x_max, int vtrans_image_y_min, int vtrans_image_y_max,
  int vrot_image_x_min, int vrot_image_x_max, int vrot_image_y_min, int vrot_image_y_max,
  double camera_fov_deg, double camera_hz, double vtrans_scaling, double vtrans_max)
{
  VTRANS_IMAGE_X_MIN = vtrans_image_x_min;
  // -1은 "이미지 끝까지" sentinel. 이 시점에는 이미지 크기를 모르므로
  // IMAGE_WIDTH로 대체하면 잘못된 값이 들어감 → on_image()에서 처리
  if (vtrans_image_x_max < 0) {
    VTRANS_IMAGE_X_MAX = IMAGE_WIDTH;  // 주의: 생성자 시점에 IMAGE_WIDTH는 초기화 안 됨
  } else {
    VTRANS_IMAGE_X_MAX = vtrans_image_x_max;
  }
  VTRANS_IMAGE_Y_MIN = vtrans_image_y_min;
  if (vtrans_image_y_max < 0) {
    VTRANS_IMAGE_Y_MAX = IMAGE_HEIGHT;
  } else {
    VTRANS_IMAGE_Y_MAX = vtrans_image_y_max;
  }
  VROT_IMAGE_X_MIN = vrot_image_x_min;
  if (vrot_image_x_max < 0) {
    VROT_IMAGE_X_MAX = IMAGE_WIDTH;
  } else {
    VROT_IMAGE_X_MAX = vrot_image_x_max;
  }
  VROT_IMAGE_Y_MIN = vrot_image_y_min;
  if (vrot_image_y_max < 0) {
    VROT_IMAGE_Y_MAX = IMAGE_HEIGHT;
  } else {
    VROT_IMAGE_Y_MAX = vrot_image_y_max;
  }
  CAMERA_FOV_DEG = camera_fov_deg;
  CAMERA_HZ = camera_hz;
  VTRANS_SCALING = vtrans_scaling;
  VTRANS_MAX = vtrans_max;

  // profile 크기 = ROI의 x 너비 (열 단위 1D 배열)
  // -1이 그대로 들어온 경우 resize가 잘못될 수 있음 → yaml에서 명시적 범위 지정 권장
  vtrans_profile.resize(VTRANS_IMAGE_X_MAX - VTRANS_IMAGE_X_MIN);
  vtrans_prev_profile.resize(VTRANS_IMAGE_X_MAX - VTRANS_IMAGE_X_MIN);
  vrot_profile.resize(VROT_IMAGE_X_MAX - VROT_IMAGE_X_MIN);
  vrot_prev_profile.resize(VROT_IMAGE_X_MAX - VROT_IMAGE_X_MIN);

  first = true;  // 첫 프레임 플래그. 최초 호출 시 prev_profile 초기화에 사용
}

// 새 프레임을 처리하여 vtrans_ms(전진 속도)와 vrot_rads(회전 속도)를 계산한다.
void VisualOdometry::on_image(
  const unsigned char * data, bool greyscale, unsigned int image_width, unsigned int image_height,
  double * vtrans_ms, double * vrot_rads)
{
  double dummy;  // visual_odo는 vtrans와 vrot를 동시에 출력하지만,
                 // 각 ROI는 하나만 사용하므로 나머지는 dummy로 버린다.

  IMAGE_WIDTH = image_width;
  IMAGE_HEIGHT = image_height;

  // 최초 프레임: prev_profile이 비어 있으므로 현재 profile로 초기화
  // (이 프레임에서는 이전 프레임이 없어 비교 불가 → 결과는 거의 0)
  if (first) {
    for (unsigned int i = 0; i < vtrans_profile.size(); i++) {
      vtrans_prev_profile[i] = vtrans_profile[i];
    }
    for (unsigned int i = 0; i < vrot_profile.size(); i++) {
      vrot_prev_profile[i] = vrot_profile[i];
    }
    first = false;
  }

  // ── 전진 속도 추정 ──
  // vtrans ROI → 1D profile → SAD 비교 → vtrans_ms
  // 회전 결과(vrot)는 dummy로 버림 (vtrans ROI에서는 shift 비교가 vrot 추정에 부적합)
  convert_view_to_view_template(
    &vtrans_profile[0], data, greyscale, VTRANS_IMAGE_X_MIN, VTRANS_IMAGE_X_MAX, VTRANS_IMAGE_Y_MIN,
    VTRANS_IMAGE_Y_MAX);
  visual_odo(&vtrans_profile[0], vtrans_profile.size(), &vtrans_prev_profile[0], vtrans_ms, &dummy);

  // ── 회전 속도 추정 ──
  // vrot ROI → 1D profile → SAD + shift 탐색 → vrot_rads
  // 전진 결과(vtrans)는 dummy로 버림
  convert_view_to_view_template(
    &vrot_profile[0], data, greyscale, VROT_IMAGE_X_MIN, VROT_IMAGE_X_MAX, VROT_IMAGE_Y_MIN,
    VROT_IMAGE_Y_MAX);
  visual_odo(&vrot_profile[0], vrot_profile.size(), &vrot_prev_profile[0], &dummy, vrot_rads);
}

// ============================================================================
// visual_odo — 두 1D intensity profile을 비교해 vtrans와 vrot를 계산한다.
//
// 입력:
//   data    — 현재 프레임의 1D profile (크기: width)
//   width   — profile 길이 (ROI x 너비)
//   olddata — 이전 프레임의 1D profile (비교 후 현재 프레임으로 갱신됨)
//
// 알고리즘 (Shift-Match SAD):
//   slen = 40 (하드코딩): 최대 탐색 shift 범위 (픽셀)
//
//   1) 음수 방향 shift (현재 프레임이 오른쪽으로 이동한 경우):
//      data[k] vs olddata[k + offset], offset = 0~39
//      → cdiff = Σ|data[k] - olddata[k+offset]| / (cwl - offset)
//      → 최소 cdiff → minoffset = -offset (음수)
//
//   2) 양수 방향 shift (현재 프레임이 왼쪽으로 이동한 경우):
//      data[k + offset] vs olddata[k], offset = 0~39
//      → cdiff = Σ|data[k+offset] - olddata[k]| / (cwl - offset)
//      → 최소 cdiff → minoffset = +offset (양수)
//
//   3) 결과 계산:
//      vrot = minoffset * CAMERA_FOV_DEG / IMAGE_WIDTH * CAMERA_HZ * π/180
//             [픽셀] * [도/픽셀]                  * [1/s]  * [rad/도]
//             = rad/s
//
//      vtrans = mindiff * VTRANS_SCALING (clamp to VTRANS_MAX)
//               mindiff: 정규화된 SAD [0, 1] × 스케일 = m/s
//
//   4) olddata를 data로 갱신 (다음 프레임 비교를 위해)
//
// 주의:
//   vtrans와 vrot를 한 번에 계산하지만, on_image()에서 ROI를 분리하여
//   vtrans ROI → vtrans만 사용, vrot ROI → vrot만 사용한다.
// ============================================================================
void VisualOdometry::visual_odo(
  double * data, unsigned short width, double * olddata, double * vtrans_ms, double * vrot_rads)
{
  double mindiff = 1e6;  // 최소 SAD (초기값: 매우 큰 수)
  double minoffset = 0;  // 최소 SAD를 주는 shift offset (픽셀, 부호 포함)
  double cdiff;
  int offset;

  int cwl = width;
  int slen = 40;  // 탐색 shift 최대 범위 (하드코딩). 이 값보다 빠른 이동은 추정 불가

  int k;

  // 1) 음수 방향 shift: 현재 profile이 오른쪽으로 이동한 경우 (카메라가 왼쪽 회전)
  //    data[k]와 olddata[k+offset] 비교
  for (offset = 0; offset < slen; offset++) {
    cdiff = 0;

    for (k = 0; k < cwl - offset; k++) {
      cdiff += fabs(data[k] - olddata[k + offset]);
    }

    cdiff /= (1.0 * (cwl - offset));  // 유효 픽셀 수로 정규화 → [0, 1] 범위

    if (cdiff < mindiff) {
      mindiff = cdiff;
      minoffset = -offset;  // 음수: 오른쪽 이동
    }
  }

  // 2) 양수 방향 shift: 현재 profile이 왼쪽으로 이동한 경우 (카메라가 오른쪽 회전)
  //    data[k+offset]와 olddata[k] 비교
  for (offset = 0; offset < slen; offset++) {
    cdiff = 0;

    for (k = 0; k < cwl - offset; k++) {
      cdiff += fabs(data[k + offset] - olddata[k]);
    }

    cdiff /= (1.0 * (cwl - offset));

    if (cdiff < mindiff) {
      mindiff = cdiff;
      minoffset = offset;  // 양수: 왼쪽 이동
    }
  }

  // 3) olddata를 현재 프레임으로 갱신 (다음 호출에서 이전 프레임으로 사용)
  for (unsigned int i = 0; i < width; i++) {
    olddata[i] = data[i];
  }

  // 4) 결과 계산
  // vrot: 픽셀 offset → 실제 회전 속도 (rad/s)
  //   minoffset(px) * (FOV_DEG / IMAGE_WIDTH)(도/px) * CAMERA_HZ(프레임/s) * (π/180)(rad/도)
  *vrot_rads = minoffset * CAMERA_FOV_DEG / IMAGE_WIDTH * CAMERA_HZ * M_PI / 180.0;

  // vtrans: 최소 SAD → 전진 속도 (m/s). 두 profile의 전체 변화량이 이동 거리에 비례한다는 가정
  *vtrans_ms = mindiff * VTRANS_SCALING;
  if (*vtrans_ms > VTRANS_MAX) {
    *vtrans_ms = VTRANS_MAX;  // 이상값 클리핑
  }
}

// ============================================================================
// convert_view_to_view_template — 이미지 ROI를 1D intensity profile로 변환한다.
//
// VO에서는 TEMPLATE_Y_SIZE = 1로 고정되어 항상 1D 배열을 출력한다.
// (local_view_match의 동명 함수와 구조는 같지만 Y차원이 항상 1)
//
// 변환 절차:
//   x_block_size = (X_RANGE_MAX - X_RANGE_MIN) / TEMPLATE_X_SIZE = 1 (1:1 매핑)
//   y_block_size = (Y_RANGE_MAX - Y_RANGE_MIN) / 1 = 전체 y 범위
//
//   각 x열에 대해 Y 범위 전체 픽셀을 합산 후 정규화:
//     greyscale: 합 / 255 / (1 * y_block_size)
//     BGR:       합 / (255*3) / (1 * y_block_size)
//
//   결과: 크기 (X_RANGE_MAX - X_RANGE_MIN) 의 double 배열, 범위 [0, 1]
//   → 가로축은 이미지의 x 위치, 값은 해당 열의 평균 밝기
// ============================================================================
void VisualOdometry::convert_view_to_view_template(
  double * current_view, const unsigned char * view_rgb, bool grayscale, int X_RANGE_MIN,
  int X_RANGE_MAX, int Y_RANGE_MIN, int Y_RANGE_MAX)
{
  // VO는 항상 1D profile → TEMPLATE_Y_SIZE 고정 1
  unsigned int TEMPLATE_Y_SIZE = 1;
  unsigned int TEMPLATE_X_SIZE = X_RANGE_MAX - X_RANGE_MIN;  // 출력 배열 크기 = ROI 너비

  int data_next = 0;
  for (int i = 0; i < (int)TEMPLATE_X_SIZE; i++) {
    current_view[i] = 0;
  }

  int sub_range_x = X_RANGE_MAX - X_RANGE_MIN;
  int sub_range_y = Y_RANGE_MAX - Y_RANGE_MIN;
  int x_block_size = sub_range_x / TEMPLATE_X_SIZE;  // = 1 (x축 1:1 매핑)
  int y_block_size = sub_range_y / TEMPLATE_Y_SIZE;   // = 전체 y 범위 (y축 전체 합산)
  int pos;

  if (grayscale) {
    for (int y_block = Y_RANGE_MIN, y_block_count = 0; y_block_count < (int)TEMPLATE_Y_SIZE;
      y_block += y_block_size, y_block_count++)
    {
      for (int x_block = X_RANGE_MIN, x_block_count = 0; x_block_count < (int)TEMPLATE_X_SIZE;
        x_block += x_block_size, x_block_count++)
      {
        // 해당 x 열의 Y 범위 전체 픽셀 합산
        for (int x = x_block; x < (x_block + x_block_size); x++) {
          for (int y = y_block; y < (y_block + y_block_size); y++) {
            pos = (x + y * IMAGE_WIDTH);  // greyscale: 1byte/pixel
            current_view[data_next] += (double)(view_rgb[pos]);
          }
        }
        // 정규화: /255 (최대 픽셀값) 및 블록 크기로 나눠 [0, 1] 범위로
        current_view[data_next] /= (255.0);
        current_view[data_next] /= (x_block_size * y_block_size);
        data_next++;
      }
    }
  } else {
    for (int y_block = Y_RANGE_MIN, y_block_count = 0; y_block_count < (int)TEMPLATE_Y_SIZE;
      y_block += y_block_size, y_block_count++)
    {
      for (int x_block = X_RANGE_MIN, x_block_count = 0; x_block_count < (int)TEMPLATE_X_SIZE;
        x_block += x_block_size, x_block_count++)
      {
        for (int x = x_block; x < (x_block + x_block_size); x++) {
          for (int y = y_block; y < (y_block + y_block_size); y++) {
            pos = (x + y * IMAGE_WIDTH) * 3;  // BGR: 3byte/pixel
            // B + G + R 채널 합산 → 그레이스케일과 동일한 밝기 정보
            current_view[data_next] +=
              ((double)(view_rgb[pos]) + (double)(view_rgb[pos + 1]) + (double)(view_rgb[pos + 2]));
          }
        }
        // BGR은 3채널이므로 255*3으로 정규화
        current_view[data_next] /= (255.0 * 3.0);
        current_view[data_next] /= (x_block_size * y_block_size);
        data_next++;
      }
    }
  }
}

}  // namespace ratslam
// namespace ratslam
