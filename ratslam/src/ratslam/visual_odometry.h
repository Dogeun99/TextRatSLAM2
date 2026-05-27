/*
 * openRatSLAM
 *
 * VisualOdometry - Visual odometry computation for RatSLAM using image intensity profiles.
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

#ifndef RATSLAM_VISUAL_ODOMETRY_H
#define RATSLAM_VISUAL_ODOMETRY_H

#include <opencv2/opencv.hpp>
#include <vector>

namespace ratslam
{

// ============================================================================
// VisualOdometry — 카메라 영상만으로 로봇의 이동/회전 속도를 추정하는 클래스
//
// 동작 원리 (Intensity Profile Shift Matching):
//   이미지 전체를 비교하지 않고, 두 개의 관심 영역(ROI)으로 나눠 처리한다.
//
//   [전진 추정 — vtrans ROI]
//     해당 영역을 열(column) 방향으로 평균 → 1D intensity profile 생성
//     이전 프레임 profile과 현재 profile의 SAD를 계산
//     SAD 최솟값(mindiff) → vtrans = mindiff * VTRANS_SCALING (m/s)
//     → 배경이 빠르게 변할수록(많이 움직일수록) mindiff가 커짐
//
//   [회전 추정 — vrot ROI]
//     같은 방식으로 1D profile 생성
//     profile을 shift하면서 SAD가 최소가 되는 offset을 탐색
//     offset(픽셀) → vrot = offset * FOV / IMAGE_WIDTH * CAMERA_HZ * π/180 (rad/s)
//     → 카메라가 회전하면 profile이 좌우로 이동하는 것을 감지
//
// 출력:
//   vtrans_ms  — 전진 속도 (m/s), VTRANS_MAX로 클리핑
//   vrot_rads  — 회전 속도 (rad/s), 부호 포함
//
// 주의:
//   이 클래스는 "순간 속도"만 추정한다.
//   누적 위치(x, y, θ)는 ExperienceMap이 on_odo()로 적분해서 관리한다.
// ============================================================================
  class VisualOdometry
  {
public:
    // 두 ROI 영역과 카메라 파라미터를 받아 초기화한다.
    // -1로 지정된 max 값은 on_image() 최초 호출 시 이미지 크기로 대체된다.
    VisualOdometry(
      int vtrans_image_x_min, int vtrans_image_x_max, int vtrans_image_y_min,
      int vtrans_image_y_max,
      int vrot_image_x_min, int vrot_image_x_max, int vrot_image_y_min, int vrot_image_y_max,
      double camera_fov_deg, double camera_hz, double vtrans_scaling, double vtrans_max);

    // 새 프레임을 처리하여 전진/회전 속도를 추정한다.
    // 이전 프레임의 profile을 내부(vtrans_prev_profile, vrot_prev_profile)에 유지하므로
    // 최초 호출 시에는 이전 프레임이 없어 0을 반환한다.
    //
    // 입력:
    //   data         — raw 픽셀 배열 (BGR: 3byte/pixel, greyscale: 1byte/pixel)
    //   greyscale    — true이면 1byte/pixel로 처리
    //   image_width  — 이미지 너비 (픽셀)
    //   image_height — 이미지 높이 (픽셀)
    // 출력 (포인터로 반환):
    //   vtrans_ms    — 전진 속도 (m/s)
    //   vrot_rads    — 회전 속도 (rad/s)
    void on_image(
      const unsigned char * data, bool greyscale, unsigned int image_width,
      unsigned int image_height,
      double * vtrans_ms, double * vrot_rads);

    /**
         * @brief Serialization for VisualOdometry (for ROS 2 and Boost compatibility).
         */
    template < typename Archive >
    void serialize(Archive & ar, const unsigned int version)
    {
      ar & IMAGE_HEIGHT;
      ar & IMAGE_WIDTH;
      ar & VTRANS_IMAGE_X_MIN;
      ar & VTRANS_IMAGE_X_MAX;
      ar & VTRANS_IMAGE_Y_MIN;
      ar & VTRANS_IMAGE_Y_MAX;
      ar & VROT_IMAGE_X_MIN;
      ar & VROT_IMAGE_X_MAX;
      ar & VROT_IMAGE_Y_MIN;
      ar & VROT_IMAGE_Y_MAX;
      ar & CAMERA_FOV_DEG;
      ar & CAMERA_HZ;
      ar & VTRANS_SCALING;
      ar & VTRANS_MAX;
      ar & vtrans_profile;
      ar & vrot_profile;
      ar & vtrans_prev_profile;
      ar & vrot_prev_profile;
      ar & first;
    }

private:
    VisualOdometry() {
    }

    // ── 이미지 크기 (on_image() 최초 호출 시 설정) ──
    int IMAGE_HEIGHT;
    int IMAGE_WIDTH;

    // ── 전진 속도 추정 ROI (vtrans) ──
    // 보통 도로/바닥처럼 전진 시 변화가 큰 영역을 사용
    int VTRANS_IMAGE_X_MIN;
    int VTRANS_IMAGE_X_MAX;
    int VTRANS_IMAGE_Y_MIN;
    int VTRANS_IMAGE_Y_MAX;

    // ── 회전 속도 추정 ROI (vrot) ──
    // 수평선/벽처럼 회전 시 좌우 이동이 잘 보이는 영역을 사용
    int VROT_IMAGE_X_MIN;
    int VROT_IMAGE_X_MAX;
    int VROT_IMAGE_Y_MIN;
    int VROT_IMAGE_Y_MAX;

    // ── 카메라 파라미터 ──
    double CAMERA_FOV_DEG;  // 수평 화각 (도). 픽셀 shift → 회전각 변환에 사용
                            // vrot = offset * FOV_DEG / WIDTH * CAMERA_HZ * π/180
    double CAMERA_HZ;       // 카메라 프레임레이트. 속도(=변위/시간) 계산의 분모

    // ── 전진 속도 변환 파라미터 ──
    double VTRANS_SCALING;  // SAD mindiff → 속도(m/s) 변환 스케일. vtrans = mindiff * VTRANS_SCALING
    double VTRANS_MAX;      // 전진 속도 상한. 노이즈로 인한 비정상 큰 값을 클리핑

    // ── 프레임 간 비교용 profile 버퍼 ──
    // 크기 = 각 ROI의 x 픽셀 수 (= X_RANGE_MAX - X_RANGE_MIN)
    std::vector<double> vtrans_profile;       // 현재 프레임 vtrans 1D profile
    std::vector<double> vrot_profile;         // 현재 프레임 vrot 1D profile
    std::vector<double> vtrans_prev_profile;  // 직전 프레임 vtrans profile (visual_odo 내부에서 갱신)
    std::vector<double> vrot_prev_profile;    // 직전 프레임 vrot profile

    bool first;  // 최초 프레임 여부. true일 때 prev_profile을 현재 profile로 초기화

    // 1D intensity profile 두 개를 shift하며 비교해 vtrans/vrot를 계산한다.
    //
    // 핵심 계산 (visual_odometry.cpp:130~168):
    //   offset = 0 ~ 39 범위로 shift하며 SAD(Sum of Absolute Difference) 계산
    //   양방향(+offset, -offset)을 모두 시도해 최소 SAD를 찾는다.
    //
    //   최소 SAD 값(mindiff) → vtrans:
    //     *vtrans_ms = mindiff * VTRANS_SCALING, clamp to VTRANS_MAX
    //
    //   최소 SAD를 주는 shift(minoffset) → vrot:
    //     *vrot_rads = minoffset * CAMERA_FOV_DEG / IMAGE_WIDTH * CAMERA_HZ * π/180
    //
    //   vrot 계산 시 minoffset의 부호:
    //     data[k] vs olddata[k+offset] → minoffset이 음수 (현재가 오른쪽으로 이동)
    //     data[k+offset] vs olddata[k] → minoffset이 양수 (현재가 왼쪽으로 이동)
    //
    //   주의: vtrans와 vrot를 on_image에서 따로 호출하며,
    //         각 호출에서 사용하지 않는 출력은 dummy 변수로 받아 버린다.
    void visual_odo(
      double * data, unsigned short width, double * olddata, double * vtrans_ms,
      double * vrot_rads);

    // 이미지 ROI를 열(column) 방향으로 블록 평균내어 1D double 배열로 변환한다.
    //
    // 변환 절차:
    //   1) [X_RANGE_MIN:X_RANGE_MAX] × [Y_RANGE_MIN:Y_RANGE_MAX] ROI 크롭
    //   2) 각 열 블록(x_block_size × y_block_size)의 픽셀 합산
    //   3) greyscale:  합 / 255 / (x_block_size * y_block_size)
    //      BGR:        합 / (255*3) / (x_block_size * y_block_size)
    //   결과: 크기 (X_RANGE_MAX - X_RANGE_MIN) 의 double 배열, 범위 [0, 1]
    //
    // local_view_match의 convert_view_to_view_template과 같은 방식이지만
    // TEMPLATE_Y_SIZE=1로 고정 (항상 1D profile 출력)
    void convert_view_to_view_template(
      double * current_view, const unsigned char * view_rgb, bool grayscale, int X_RANGE_MIN,
      int X_RANGE_MAX, int Y_RANGE_MIN, int Y_RANGE_MAX);
  };

}  // namespace ratslam

#endif  // RATSLAM_VISUAL_ODOMETRY_H
