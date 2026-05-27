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

// This file implements the PosecellNetwork class for RatSLAM.
// All code is written to be compatible with ROS 2 and follows ROS 2 C++ style guidelines.
// For code style, see ament_uncrustify, ament_cpplint, and ament_clang_format.

#include "posecell_network.h"

#include <assert.h>
#include <float.h>
#include <stdlib.h>
#include <string.h>

#include "utils.h"

using namespace std;

namespace ratslam
{

PosecellNetwork::PosecellNetwork(
  int pc_dim_xy, int pc_dim_th, int pc_w_e_dim, int pc_w_i_dim, double pc_w_e_var,
  double pc_w_i_var, double pc_global_inhib, double vt_active_decay, double pc_vt_inject_energy,
  double pc_cell_x_size, double exp_delta_pc_threshold, double pc_vt_restore)
{
  // Inicializa os membros com os parâmetros recebidos
  PC_DIM_XY = pc_dim_xy;
  PC_DIM_TH = pc_dim_th;
  PC_W_E_DIM = pc_w_e_dim;
  PC_W_I_DIM = pc_w_i_dim;
  PC_W_E_VAR = pc_w_e_var;
  PC_W_I_VAR = pc_w_i_var;
  PC_GLOBAL_INHIB = pc_global_inhib;
  VT_ACTIVE_DECAY = vt_active_decay;
  PC_VT_INJECT_ENERGY = pc_vt_inject_energy;
  PC_CELL_X_SIZE = pc_cell_x_size;
  EXP_DELTA_PC_THRESHOLD = exp_delta_pc_threshold;
  PC_VT_RESTORE = pc_vt_restore;

  // the starting position within the posecell network
  best_x = floor((double)PC_DIM_XY / 2.0);
  best_y = floor((double)PC_DIM_XY / 2.0);
  best_th = floor((double)PC_DIM_TH / 2.0);

  current_exp = 0;
  current_vt = 0;

  pose_cell_builder();

  odo_update = false;
  vt_update = false;
}

// ============================================================================
// pose_cell_builder — 3D CAN 격자 메모리 할당 및 가중치 커널 초기화
//
// 메모리 구조:
//   posecells[th][y][x] — 3D 포인터 배열, 실제 데이터는 posecells_memory에 연속 저장
//   pca_new[th][y][x]   — excite/inhibit 중간 계산용 버퍼 (같은 크기)
//
// 초기 상태:
//   posecells[(int)best_th][(int)best_y][(int)best_x] = 1.0
//   → 격자 중앙 한 셀에만 에너지를 넣어 activity packet 시작
//
// wrap 배열:
//   excite/inhibit 커널을 적용할 때 격자 경계에서 wrap-around 처리를 위해
//   미리 인덱스 lookup 테이블을 생성한다.
//
// 가중치 커널:
//   PC_W_EXCITE[PC_W_E_DIM³] — 3D 가우시안 (합산 후 정규화 → 확률 분포)
//   PC_W_INHIB[PC_W_I_DIM³]  — 3D 가우시안 (합산 후 정규화 → 확률 분포)
// ============================================================================
void PosecellNetwork::pose_cell_builder()
{
  int i, j;

  // θ 한 칸의 크기 (rad)
  PC_C_SIZE_TH = (2.0 * M_PI) / PC_DIM_TH;

  // 전체 격자 메모리 크기 계산
  posecells_memory_size = sizeof(Posecell) * PC_DIM_XY * PC_DIM_XY * PC_DIM_TH;
  posecells_elements = PC_DIM_XY * PC_DIM_XY * PC_DIM_TH;

  posecells_memory = (Posecell *)malloc((size_t)posecells_memory_size);
  pca_new_memory = (Posecell *)malloc((size_t)posecells_memory_size);

  // 모든 셀을 0으로 초기화
  memset(posecells_memory, 0, (size_t)posecells_memory_size);
  memset(pca_new_memory, 0, (size_t)posecells_memory_size);

  // allocate first level pointers
  posecells = (Posecell ***)malloc(sizeof(Posecell * *) * PC_DIM_TH);
  pca_new = (Posecell ***)malloc(sizeof(Posecell * *) * PC_DIM_TH);

  for (i = 0; i < PC_DIM_TH; i++) {
    // allocate second level pointers
    posecells[i] = (Posecell **)malloc(sizeof(Posecell *) * PC_DIM_XY);
    pca_new[i] = (Posecell **)malloc(sizeof(Posecell *) * PC_DIM_XY);

    for (j = 0; j < PC_DIM_XY; j++) {
      // TRICKY! point second level pointers at already allocated memory
      posecells[i][j] = &posecells_memory[(i * PC_DIM_XY + j) * PC_DIM_XY];
      pca_new[i][j] = &pca_new_memory[(i * PC_DIM_XY + j) * PC_DIM_XY];
    }
  }

  // for path integration
  pca_new_rot_ptr = (Posecell **)malloc(sizeof(Posecell *) * (PC_DIM_XY + 2));
  pca_new_rot_ptr2 = (Posecell **)malloc(sizeof(Posecell *) * (PC_DIM_XY + 2));
  for (i = 0; i < PC_DIM_XY + 2; i++) {
    pca_new_rot_ptr[i] = &pca_new_memory[(i * (PC_DIM_XY + 2))];
    pca_new_rot_ptr2[i] =
      &pca_new_memory[(PC_DIM_XY + 2) * (PC_DIM_XY + 2) + (i * (PC_DIM_XY + 2))];
  }

  posecells_plane_th = (Posecell *)malloc(sizeof(Posecell) * (PC_DIM_XY + 2) * (PC_DIM_XY + 2));

  PC_W_EXCITE = (double *)malloc(sizeof(double) * PC_W_E_DIM * PC_W_E_DIM * PC_W_E_DIM);
  PC_W_INHIB = (double *)malloc(sizeof(double) * PC_W_I_DIM * PC_W_I_DIM * PC_W_I_DIM);

  posecells[(int)best_th][(int)best_y][(int)best_x] = 1;

  // set up the wrap lookups
  PC_W_E_DIM_HALF = (int)floor((double)PC_W_E_DIM / 2.0);
  PC_W_I_DIM_HALF = (int)floor((double)PC_W_I_DIM / 2.0);

  PC_E_XY_WRAP = (int *)malloc((PC_DIM_XY + PC_W_E_DIM - 1) * sizeof(int));
  PC_E_TH_WRAP = (int *)malloc((PC_DIM_TH + PC_W_E_DIM - 1) * sizeof(int));
  PC_I_XY_WRAP = (int *)malloc((PC_DIM_XY + PC_W_I_DIM - 1) * sizeof(int));
  PC_I_TH_WRAP = (int *)malloc((PC_DIM_TH + PC_W_I_DIM - 1) * sizeof(int));

  generate_wrap(
    PC_E_XY_WRAP, PC_DIM_XY - PC_W_E_DIM_HALF, PC_DIM_XY, 0, PC_DIM_XY, 0, PC_W_E_DIM_HALF);
  generate_wrap(
    PC_E_TH_WRAP, PC_DIM_TH - PC_W_E_DIM_HALF, PC_DIM_TH, 0, PC_DIM_TH, 0, PC_W_E_DIM_HALF);
  generate_wrap(
    PC_I_XY_WRAP, PC_DIM_XY - PC_W_I_DIM_HALF, PC_DIM_XY, 0, PC_DIM_XY, 0, PC_W_I_DIM_HALF);
  generate_wrap(
    PC_I_TH_WRAP, PC_DIM_TH - PC_W_I_DIM_HALF, PC_DIM_TH, 0, PC_DIM_TH, 0, PC_W_I_DIM_HALF);

  PC_CELLS_TO_AVG = 3;
  PC_AVG_XY_WRAP = (int *)malloc((PC_DIM_XY + 2 * PC_CELLS_TO_AVG) * sizeof(int));
  PC_AVG_TH_WRAP = (int *)malloc((PC_DIM_TH + 2 * PC_CELLS_TO_AVG) * sizeof(int));

  generate_wrap(
    PC_AVG_XY_WRAP, PC_DIM_XY - PC_CELLS_TO_AVG, PC_DIM_XY, 0, PC_DIM_XY, 0, PC_CELLS_TO_AVG);
  generate_wrap(
    PC_AVG_TH_WRAP, PC_DIM_TH - PC_CELLS_TO_AVG, PC_DIM_TH, 0, PC_DIM_TH, 0, PC_CELLS_TO_AVG);

  // sine and cosine lookups
  PC_XY_SUM_SIN_LOOKUP = (double *)malloc(PC_DIM_XY * sizeof(double));
  PC_XY_SUM_COS_LOOKUP = (double *)malloc(PC_DIM_XY * sizeof(double));
  PC_TH_SUM_SIN_LOOKUP = (double *)malloc(PC_DIM_TH * sizeof(double));
  PC_TH_SUM_COS_LOOKUP = (double *)malloc(PC_DIM_TH * sizeof(double));

  for (i = 0; i < PC_DIM_XY; i++) {
    PC_XY_SUM_SIN_LOOKUP[i] = sin((double)(i + 1) * 2.0 * M_PI / (double)PC_DIM_XY);
    PC_XY_SUM_COS_LOOKUP[i] = cos((double)(i + 1) * 2.0 * M_PI / (double)PC_DIM_XY);
  }

  for (i = 0; i < PC_DIM_TH; i++) {
    PC_TH_SUM_SIN_LOOKUP[i] = sin((double)(i + 1) * 2.0 * M_PI / (double)PC_DIM_TH);
    PC_TH_SUM_COS_LOOKUP[i] = cos((double)(i + 1) * 2.0 * M_PI / (double)PC_DIM_TH);
  }

  double total = 0;
  int k, next = 0;
  int dim_centre = PC_W_E_DIM / 2;

  for (k = 0; k < PC_W_E_DIM; k++) {
    for (j = 0; j < PC_W_E_DIM; j++) {
      for (i = 0; i < PC_W_E_DIM; i++) {
        PC_W_EXCITE[next] = norm2d(PC_W_E_VAR, i, j, k, dim_centre);
        total += PC_W_EXCITE[next];
        next++;
      }
    }
  }

  for (next = 0; next < PC_W_E_DIM * PC_W_E_DIM * PC_W_E_DIM; next++) {
    PC_W_EXCITE[next] /= total;
  }

  total = 0;
  dim_centre = PC_W_I_DIM / 2;
  next = 0;
  for (k = 0; k < PC_W_I_DIM; k++) {
    for (j = 0; j < PC_W_I_DIM; j++) {
      for (i = 0; i < PC_W_I_DIM; i++) {
        PC_W_INHIB[next] = norm2d(PC_W_I_VAR, i, j, k, dim_centre);
        total += PC_W_INHIB[next];
        next++;
      }
    }
  }

  for (next = 0; next < PC_W_I_DIM * PC_W_I_DIM * PC_W_I_DIM; next++) {
    PC_W_INHIB[next] /= total;
  }
}

PosecellNetwork::~PosecellNetwork()
{
  int i;
  for (i = 0; i < PC_DIM_TH; i++) {
    free(posecells[i]);
    free(pca_new[i]);
  }
  free(posecells);
  free(pca_new);
  free(pca_new_rot_ptr);
  free(pca_new_rot_ptr2);
  free(PC_W_EXCITE);
  free(PC_W_INHIB);
  free(PC_E_XY_WRAP);
  free(PC_I_XY_WRAP);
  free(PC_E_TH_WRAP);
  free(PC_I_TH_WRAP);
  free(PC_AVG_XY_WRAP);
  free(PC_AVG_TH_WRAP);
  free(PC_XY_SUM_SIN_LOOKUP);
  free(PC_XY_SUM_COS_LOOKUP);
  free(PC_TH_SUM_SIN_LOOKUP);
  free(PC_TH_SUM_COS_LOOKUP);
  free(posecells_memory);
  free(pca_new_memory);
}

// 지정된 격자 좌표(act_x, act_y, act_z)에 에너지를 직접 주입한다.
// on_view_template()에서 장소 재인식 시 해당 template에 연결된 셀에 호출된다.
// → 이 에너지 주입이 loop closure 시 activity packet을 과거 위치로 당기는 메커니즘
bool PosecellNetwork::inject(int act_x, int act_y, int act_z, double energy)
{
  // 유효 범위 확인 후 에너지 추가 (범위 밖이면 무시)
  if (
    act_x < PC_DIM_XY && act_x >= 0 && act_y < PC_DIM_XY && act_y >= 0 && act_z < PC_DIM_TH &&
    act_z >= 0)
  {
    posecells[act_z][act_y][act_x] += energy;
  }

  return true;
}

// Excitation — activity packet을 주변으로 퍼뜨려 봉우리 형태 유지
// 에너지가 있는 셀마다 PC_W_EXCITE (정규화된 3D 가우시안) 커널을 pca_new에 더한 뒤
// 결과를 posecells에 복사한다.
bool PosecellNetwork::excite(void)
{
  int i, j, k;

  memset(pca_new_memory, 0, posecells_memory_size);

  for (i = 0; i < PC_DIM_XY; i++) {
    for (j = 0; j < PC_DIM_XY; j++) {
      for (k = 0; k < PC_DIM_TH; k++) {
        if (posecells[k][j][i] != 0) {
          pose_cell_excite_helper(i, j, k);
        }
      }
    }
  }

  memcpy(posecells_memory, pca_new_memory, posecells_memory_size);
  return true;
}

// Inhibition — 주변 셀을 억제하여 activity packet을 하나의 봉우리로 집중
// excite와 같은 방식으로 PC_W_INHIB 커널을 적용하되, 결과를 빼는 방식으로 억제한다.
// excite보다 넓은 커널(PC_W_I_DIM > PC_W_E_DIM)을 사용하는 것이 "Mexican hat" 효과의 핵심
bool PosecellNetwork::inhibit(void)
{
  int i, j, k;

  memset(pca_new_memory, 0, posecells_memory_size);

  for (i = 0; i < PC_DIM_XY; i++) {
    for (j = 0; j < PC_DIM_XY; j++) {
      for (k = 0; k < PC_DIM_TH; k++) {
        if (posecells[k][j][i] != 0) {
          pose_cell_inhibit_helper(i, j, k);
        }
      }
    }
  }

  // 원래 값에서 억제 기여분을 차감 (음수 방지는 global_inhibit + normalise에서 처리)
  for (i = 0; i < posecells_elements; i++) {
    posecells_memory[i] -= pca_new_memory[i];
  }

  return true;
}

// Global Inhibition — 전체 셀에서 고정값(PC_GLOBAL_INHIB)을 균일하게 빼서
// 약한 에너지를 가진 셀을 0으로 정리 → activity packet을 sparse하게 유지
bool PosecellNetwork::global_inhibit()
{
  int i;
  for (i = 0; i < posecells_elements; i++) {
    if (posecells_memory[i] >= PC_GLOBAL_INHIB) {
      posecells_memory[i] = (posecells_memory[i] - PC_GLOBAL_INHIB);
    } else {
      posecells_memory[i] = 0;
    }
  }
  return true;
}

// Normalise — 전체 에너지 합이 1이 되도록 스케일 조정
// excite → inhibit → global_inhibit 이후 에너지 총량이 달라지므로 매 스텝 정규화한다.
// total == 0이면 assert로 중단 → PC_GLOBAL_INHIB가 너무 크거나 파라미터 이상 신호
bool PosecellNetwork::normalise(void)
{
  int i;
  double total = 0;
  for (i = 0; i < posecells_elements; i++) {
    total += posecells_memory[i];
  }

  assert(total > 0);

  for (i = 0; i < posecells_elements; i++) {
    posecells_memory[i] /= total;
  }

  return true;
}

// ============================================================================
// path_integration — odom 속도를 받아 activity packet을 격자 위에서 이동시킨다.
//
// X-Y 이동:
//   θ 슬라이스마다 독립적으로 처리한다.
//   vtrans를 PC_CELL_X_SIZE로 나눠 "격자 단위" 이동량으로 변환한다.
//   각 슬라이스를 이동 방향에 맞게 rot90으로 정렬 → bilinear shift → 역회전
//   bilinear shift: 소수 픽셀 이동을 NE/NW/SE/SW 네 방향 가중치(weight)로 분배
//     weight_ne = 1 - weight_sw - weight_se - weight_nw
//
// θ 회전:
//   vrot를 PC_C_SIZE_TH(= 2π/PC_DIM_TH)로 나눠 "슬라이스 단위" 이동량 계산
//   소수 슬라이스 이동을 선형 보간(weight)으로 처리
// ============================================================================
bool PosecellNetwork::path_integration(double vtrans, double vrot)
{
  int dir_pc;
  double angle_to_add = 0;

  // 실세계 속도(m/s * dt) → 격자 단위 변위
  vtrans /= PC_CELL_X_SIZE;

  if (vtrans < 0) {
    vtrans = -vtrans;
    angle_to_add = M_PI;
  }
  // % shift in each th given by the th
  // for dir_pc=1:PARAMS.PC_DIM_TH
  for (dir_pc = 0; dir_pc < PC_DIM_TH; dir_pc++) {
    // % radians
    // dir = (dir_pc - 1) * pc.PC_C_SIZE_TH;
    double dir = dir_pc * PC_C_SIZE_TH + angle_to_add;

    double dir90, weight_sw, weight_se, weight_nw, weight_ne;
    int i, j;

    // % rotate the pc.Posecells instead of implementing for four quadrants
    // pca90 = rot90(pc.Posecells(:,:,dir_pc), floor(dir *2/pi));
    rot90_square(posecells[dir_pc], PC_DIM_XY, (int)floor(dir * 2.0 / M_PI));

    // dir90 = dir - floor(dir *2/pi) * pi/2;
    dir90 = dir - floor(dir * 2 / M_PI) * M_PI / 2;

    // % extend the pc.Posecells one unit in each direction (max supported at the moment)
    // % work out the weight contribution to the NE cell from the SW, NW, SE cells
    // % given vtrans and the direction
    // % weight_sw = v * cos(th) * v * sin(th)
    // % weight_se = (1 - v * cos(th)) * v * sin(th)
    // % weight_nw = (1 - v * sin(th)) * v * sin(th)
    // % weight_ne = 1 - weight_sw - weight_se - weight_nw
    // % think in terms of NE divided into 4 rectangles with the sides
    // % given by vtrans and the angle
    // pca_new=zeros(PARAMS.PC_DIM_XY+2);
    memset(pca_new_memory, 0, sizeof(double) * (PC_DIM_XY + 2) * (PC_DIM_XY + 2));

    // pca_new(2:end-1,2:end-1) = pca90;
    for (j = 0; j < PC_DIM_XY; j++) {
      memcpy(&pca_new_rot_ptr[j + 1][1], &posecells[dir_pc][j][0], sizeof(double) * PC_DIM_XY);
    }

    // weight_sw = vtrans^2 *cos(dir90) * sin(dir90);
    weight_sw = vtrans * vtrans * cos(dir90) * sin(dir90);

    // weight_se = vtrans*sin(dir90) - vtrans^2 *cos(dir90) * sin(dir90);
    weight_se =  //vtrans*sin(dir90) - vtrans*vtrans*cos(dir90)*sin(dir90);
      vtrans * sin(dir90) * (1.0 - vtrans * cos(dir90));

    // weight_nw = vtrans*cos(dir90) - vtrans^2 *cos(dir90) * sin(dir90);
    weight_nw =  // vtrans*cos(dir90) - vtrans*vtrans*cos(dir90)*sin(dir90);
      vtrans * cos(dir90) * (1.0 - vtrans * sin(dir90));

    // weight_ne = 1.0 - weight_sw - weight_se - weight_nw;
    weight_ne = 1.0 - weight_sw - weight_se - weight_nw;

    /* if (weight_sw < 0 || weight_se < 0 || weight_nw < 0 || weight_ne < 0)
     {
     printf("WARNING: weights are negative, vtrans(%f) is either negative or too big\n", vtrans);
     printf("WARNING: continuing, but expect possible failures soon! Update POSECELL_VTRANS_SCALING to fix this.\n", vtrans);
     }*/

    // % circular shift and multiple by the contributing weight
    // % copy those shifted elements for the wrap around
    // pca_new = pca_new.*weight_ne + [pca_new(:,end) pca_new(:,1:end-1)].*weight_nw + [pca_new(end,:); pca_new(1:end-1,:)].*weight_se + circshift(pca_new, [1 1]).*weight_sw;
    // first element
    pca_new_rot_ptr2[0][0] = pca_new_rot_ptr[0][0] * weight_ne +
      pca_new_rot_ptr[0][PC_DIM_XY + 1] * weight_se +
      pca_new_rot_ptr[PC_DIM_XY + 1][0] * weight_nw;

    // first row
    for (i = 1; i < PC_DIM_XY + 2; i++) {
      pca_new_rot_ptr2[0][i] = pca_new_rot_ptr[0][i] * weight_ne +
        pca_new_rot_ptr[0][i - 1] * weight_se +
        pca_new_rot_ptr[PC_DIM_XY + 1][i] * weight_nw;
    }

    for (j = 1; j < PC_DIM_XY + 2; j++) {
      // first column
      pca_new_rot_ptr2[j][0] = pca_new_rot_ptr[j][0] * weight_ne +
        pca_new_rot_ptr[j][PC_DIM_XY + 1] * weight_se +
        pca_new_rot_ptr[j - 1][0] * weight_nw;

      // all the rest
      for (i = 1; i < PC_DIM_XY + 2; i++) {
        pca_new_rot_ptr2[j][i] = pca_new_rot_ptr[j][i] * weight_ne +
          pca_new_rot_ptr[j][i - 1] * weight_se +
          pca_new_rot_ptr[j - 1][i] * weight_nw;
      }
    }

    circshift2d(pca_new_rot_ptr[0], posecells_plane_th, PC_DIM_XY + 2, PC_DIM_XY + 2, 1, 1);

    for (i = 0; i < (PC_DIM_XY + 2) * (PC_DIM_XY + 2); i++) {
      pca_new_rot_ptr2[0][i] += pca_new_rot_ptr[0][i] * weight_sw;
    }

    // pca90 = pca_new(2:end-1,2:end-1);
    for (j = 0; j < PC_DIM_XY; j++) {
      for (i = 0; i < PC_DIM_XY; i++) {
        posecells[dir_pc][j][i] = pca_new_rot_ptr2[j + 1][i + 1];
      }
    }

    // pca90(2:end,1) = pca90(2:end,1) + pca_new(3:end-1,end);
    for (i = 1; i < PC_DIM_XY; i++) {
      posecells[dir_pc][0][i] += pca_new_rot_ptr2[PC_DIM_XY + 1][i + 1];
    }

    // pca90(1,2:end) = pca90(1,2:end) + pca_new(end,3:end-1);
    for (j = 1; j < PC_DIM_XY; j++) {
      posecells[dir_pc][j][0] += pca_new_rot_ptr2[j + 1][PC_DIM_XY + 1];
    }

    // pca90(1,1) = pca90(1,1) + pca_new(end:end);
    posecells[dir_pc][0][0] += pca_new_rot_ptr2[PC_DIM_XY + 1][PC_DIM_XY + 1];

    // % unrotate the pose cell xy layer
    // pc.Posecells(:,:,dir_pc) = rot90(pca90, 4 - floor(dir * 2/pi));
    rot90_square(posecells[dir_pc], PC_DIM_XY, 4 - (int)floor(dir * 2.0 / M_PI));
    //end

    // end
  }

  // % Path Integration - Theta
  // % Shift the pose cells +/- theta given by vrot
  // if vrot ~= 0
  if (vrot != 0) {
    int i, j, k;
    double weight;
    double sign_vrot;
    int shifty1, shifty2;
    int newk1, newk2;

    // % mod to work out the partial shift amount
    // weight = mod(abs(vrot)/pc.PC_C_SIZE_TH, 1);
    weight = abs(vrot) / PC_C_SIZE_TH;

    while (weight > 1) {
      weight -= 1;
    }

    // if weight == 0
    if (weight == 0) {
      //     weight = 1.0;
      weight = 1.0;
    }
    // end

    memcpy(pca_new_memory, posecells_memory, posecells_memory_size);
    sign_vrot = vrot < 0 ? -1 : 1;
    shifty1 = (int)(sign_vrot * floor(abs(vrot) / PC_C_SIZE_TH));
    shifty2 = (int)(sign_vrot * ceil(abs(vrot) / PC_C_SIZE_TH));

    while (shifty1 > 0) {
      shifty1 -= PC_DIM_TH;
    }

    while (shifty2 > 0) {
      shifty2 -= PC_DIM_TH;
    }

    for (j = 0; j < PC_DIM_XY; j++) {
      for (i = 0; i < PC_DIM_XY; i++) {
        for (k = 0; k < PC_DIM_TH; k++) {
          newk1 = (k - shifty1) % PC_DIM_TH;
          newk2 = (k - shifty2) % PC_DIM_TH;
          assert(newk1 < PC_DIM_TH);
          assert(newk2 < PC_DIM_TH);
          assert(newk1 >= 0);
          assert(newk2 >= 0);
          posecells[k][j][i] =
            pca_new[newk1][j][i] * (1.0 - weight) + pca_new[newk2][j][i] * weight;
          // assert(posecells[k][j][i] >= 0);
        }
      }
    }
    // end
  }

  return true;
}

// ============================================================================
// find_best — activity packet의 중심(best_x, best_y, best_th)을 추정한다.
//
// 알고리즘: Population Vector Decoding (원형 격자에서의 중심 추정)
//   1) 전체 격자에서 최대 활성 셀 탐색 → 대략적인 중심 위치(x, y, th) 파악
//   2) 최대 셀 ± PC_CELLS_TO_AVG 범위에서 각 축별 에너지 합산 (x_sums, y_sums, z_sums)
//   3) 각 축에 대해 원형 통계 (circular mean):
//      Σ sin(2π * i / DIM) * sums[i] / Σ cos(2π * i / DIM) * sums[i] → atan2
//      → wrap-around 경계에서도 정확한 소수점 좌표 추정 가능
//   4) 결과를 best_x, best_y, best_th에 저장
//
// 반환값: 최대 활성 셀의 에너지 값 (시각화 및 디버깅용)
// ============================================================================
double PosecellNetwork::find_best()
{
  int i, j, k;
  double x = -1, y = -1, th = -1;

  double * x_sums, * y_sums, * z_sums;
  double sum_x1, sum_x2, sum_y1, sum_y2;

  // 1단계: 가장 활성화된 셀을 찾아 중심 후보로 설정
  double max = 0;
  for (k = 0; k < PC_DIM_TH; k++) {
    for (j = 0; j < PC_DIM_XY; j++) {
      for (i = 0; i < PC_DIM_XY; i++) {
        if (posecells[k][j][i] > max) {
          max = posecells[k][j][i];
          x = (double)i;
          y = (double)j;
          th = (double)k;
        }
      }
    }
  }

  // 2단계: 최대 셀 ± PC_CELLS_TO_AVG(=3) 범위에서 각 축별 에너지 합산
  // pca_new 버퍼를 임시 합산 배열로 재사용 (메모리 절약)
  memset(pca_new_memory, 0, posecells_memory_size);

  x_sums = pca_new[0][0];  // x 축 에너지 합산 배열
  y_sums = pca_new[1][0];  // y 축 에너지 합산 배열
  z_sums = pca_new[2][0];  // θ 축 에너지 합산 배열

  for (k = (int)th; k < th + PC_CELLS_TO_AVG * 2 + 1; k++) {
    for (j = (int)y; j < y + PC_CELLS_TO_AVG * 2 + 1; j++) {
      for (i = (int)x; i < x + PC_CELLS_TO_AVG * 2 + 1; i++) {
        // PC_AVG_*_WRAP: 범위 초과 시 wrap-around 처리된 인덱스
        z_sums[PC_AVG_TH_WRAP[k]] +=
          posecells[PC_AVG_TH_WRAP[k]][PC_AVG_XY_WRAP[j]][PC_AVG_XY_WRAP[i]];
        y_sums[PC_AVG_XY_WRAP[j]] +=
          posecells[PC_AVG_TH_WRAP[k]][PC_AVG_XY_WRAP[j]][PC_AVG_XY_WRAP[i]];
        x_sums[PC_AVG_XY_WRAP[i]] +=
          posecells[PC_AVG_TH_WRAP[k]][PC_AVG_XY_WRAP[j]][PC_AVG_XY_WRAP[i]];
      }
    }
  }

  // 3단계: Population Vector Decoding으로 소수점 좌표 추정
  // 원형 격자에서 sin/cos 가중 평균 → atan2 → 연속 좌표값
  // (단순 argmax를 쓰면 격자 경계에서 불연속 오류 발생 가능)
  sum_x1 = 0;
  sum_x2 = 0;
  sum_y1 = 0;
  sum_y2 = 0;
  for (i = 0; i < PC_DIM_XY; i++) {
    sum_x1 += PC_XY_SUM_SIN_LOOKUP[i] * x_sums[i];
    sum_x2 += PC_XY_SUM_COS_LOOKUP[i] * x_sums[i];
    sum_y1 += PC_XY_SUM_SIN_LOOKUP[i] * y_sums[i];
    sum_y2 += PC_XY_SUM_COS_LOOKUP[i] * y_sums[i];
  }

  x = atan2(sum_x1, sum_x2) * (PC_DIM_XY) / (2.0 * M_PI) - 1.0;
  while (x < 0) {
    x += PC_DIM_XY;
  }
  while (x > PC_DIM_XY) {
    x -= PC_DIM_XY;
  }

  y = atan2(sum_y1, sum_y2) * (PC_DIM_XY) / (2.0 * M_PI) - 1.0;
  while (y < 0) {
    y += PC_DIM_XY;
  }

  while (y > PC_DIM_XY) {
    y -= PC_DIM_XY;
  }

  sum_x1 = 0;
  sum_x2 = 0;
  for (i = 0; i < PC_DIM_TH; i++) {
    sum_x1 += PC_TH_SUM_SIN_LOOKUP[i] * z_sums[i];
    sum_x2 += PC_TH_SUM_COS_LOOKUP[i] * z_sums[i];
  }
  th = atan2(sum_x1, sum_x2) * (PC_DIM_TH) / (2.0 * M_PI) - 1.0;
  while (th < 0) {
    th += PC_DIM_TH;
  }
  while (th > PC_DIM_TH) {
    th -= PC_DIM_TH;
  }

  if (x < 0 || y < 0 || th < 0 || x > PC_DIM_XY || y > PC_DIM_XY || th > PC_DIM_TH) {
    cout << "ERROR: " << x << ", " << y << ", " << th << " out of range" << endl;
  }

  best_x = x;
  best_y = y;
  best_th = th;

  return max;
}

double * PosecellNetwork::get_cells(void) {return posecells_memory;}

bool PosecellNetwork::set_cells(double * cells)
{
  if (memcpy(posecells_memory, cells, posecells_memory_size) != NULL) {
    return true;
  } else {
    return false;
  }
}

double PosecellNetwork::get_delta_pc(double x, double y, double th)
{
  double pc_th_corrected = best_th - vt_delta_pc_th;
  if (pc_th_corrected < 0) {
    pc_th_corrected = PC_DIM_TH + pc_th_corrected;
  }
  if (pc_th_corrected >= PC_DIM_TH) {
    pc_th_corrected = pc_th_corrected - PC_DIM_TH;
  }
  return sqrt(
    pow(get_min_delta(best_x, x, PC_DIM_XY), 2) + pow(get_min_delta(best_y, y, PC_DIM_XY), 2) +
    pow(get_min_delta(pc_th_corrected, th, PC_DIM_TH), 2));
}

double PosecellNetwork::get_min_delta(double d1, double d2, double max)
{
  double absval = abs(d1 - d2);
  return min(absval, max - absval);
}

bool PosecellNetwork::pose_cell_excite_helper(int x, int y, int z)
{
  int xl, yl, zl, xw, yw, zw, excite_index = 0;

  // loop in all dimensions
  for (zl = z; zl < z + PC_W_E_DIM; zl++) {
    for (yl = y; yl < y + PC_W_E_DIM; yl++) {
      for (xl = x; xl < x + PC_W_E_DIM; xl++) {
        // generate indices by wrapping where necessary
        xw = PC_E_XY_WRAP[xl];
        yw = PC_E_XY_WRAP[yl];
        zw = PC_E_TH_WRAP[zl];

        // for every pose cell, multiply the current energy by
        // a pdf to spread the energy (PC_W_EXCITE is a 3d pdf)
        pca_new[zw][yw][xw] += posecells[z][y][x] * PC_W_EXCITE[excite_index++];
      }
    }
  }

  return true;
}

bool PosecellNetwork::pose_cell_inhibit_helper(int x, int y, int z)
{
  int xl, yl, zl, xw, yw, zw, inhib_index = 0;

  // loop through all the dimensions
  for (zl = z; zl < z + PC_W_I_DIM; zl++) {
    for (yl = y; yl < y + PC_W_I_DIM; yl++) {
      for (xl = x; xl < x + PC_W_I_DIM; xl++) {
        // generate indices by wrapping where necessary
        xw = PC_I_XY_WRAP[xl];
        yw = PC_I_XY_WRAP[yl];
        zw = PC_I_TH_WRAP[zl];

        // spread the energy using a pdf
        pca_new[zw][yw][xw] += posecells[z][y][x] * PC_W_INHIB[inhib_index++];
      }
    }
  }

  return true;
}

void PosecellNetwork::circshift2d(
  double * array, double * array_buffer, int dimx, int dimy, int shiftx, int shifty)
{
  if (shifty == 0) {
    if (shiftx == 0) {
      return;
    }

    memcpy(array_buffer, array, dimx * dimy * sizeof(double));
  } else if (shifty > 0) {
    memcpy(array_buffer, &array[(dimy - shifty) * dimx], shifty * dimx * sizeof(double));
    memcpy(&array_buffer[shifty * dimx], array, (dimy - shifty) * dimx * sizeof(double));
  } else {
    memcpy(array_buffer, &array[-shifty * dimx], (dimx + shifty) * dimy * sizeof(double));
    memcpy(&array_buffer[(dimx + shifty) * dimx], array, -shifty * dimx * sizeof(double));
  }

  if (shiftx == 0) {
    memcpy(array, array_buffer, dimx * dimy * sizeof(double));
  } else if (shiftx > 0) {
    int i;
    for (i = 0; i < dimy; i++) {
      memcpy(&array[i * dimx], &array_buffer[i * dimx + dimx - shiftx], shiftx * sizeof(double));
      memcpy(&array[i * dimx + shiftx], &array_buffer[i * dimx], (dimx - shiftx) * sizeof(double));
    }
  } else {
    int i;
    for (i = 0; i < dimy; i++) {
      memcpy(&array[i * dimx], &array_buffer[i * dimx - shiftx], (dimx + shiftx) * sizeof(double));
      memcpy(&array[i * dimx + dimx + shiftx], &array_buffer[i * dimx], -shiftx * sizeof(double));
    }
  }
}

int PosecellNetwork::rot90_square(double ** array, int dim, int rot)
{
  double centre = (double)(dim - 1) / 2.0f;

  double a, b, c, d;

  double tmp_new, tmp_old;

  int i, j, quad, id, jd, is1, js1;

  if (rot < 0) {
    rot += 4;
  }

  switch (rot % 4) {
    case 0:
      return 1;
    case 1:
      a = 0;
      b = -1;
      c = 1;
      d = 0;
      break;
    case 2:
      a = -1;
      b = 0;
      c = 0;
      d = -1;
      break;
    case 3:
      a = 0;
      b = 1;
      c = -1;
      d = 0;
      break;
    default:
      return 1;
  }

  if (rot % 2 == 1) {
    for (j = 0; j < (int)(centre) + (1 - dim % 2); j++) {
      for (i = 0; i < (int)centre + 1; i++) {
        id = i;
        jd = j;
        tmp_old = array[j][i];
        for (quad = 0; quad < 4; quad++) {
          is1 = id;
          js1 = jd;
          id = (int)(a * ((float)(is1) - centre) + b * ((float)(js1) - centre) + centre);
          jd = (int)(c * ((float)(is1) - centre) + d * ((float)(js1) - centre) + centre);
          tmp_new = array[jd][id];
          array[jd][id] = tmp_old;
          tmp_old = tmp_new;
        }
      }
    }
  } else {
    rot90_square(array, dim, 1);
    rot90_square(array, dim, 1);
  }
  return true;
}

int PosecellNetwork::generate_wrap(
  int * wrap, int start1, int end1, int start2, int end2, int start3, int end3)
{
  int i, j;
  i = 0;
  for (j = start1; j < end1; i++, j++) {
    wrap[i] = j;
  }

  for (j = start2; j < end2; i++, j++) {
    wrap[i] = j;
  }

  for (j = start3; j < end3; i++, j++) {
    wrap[i] = j;
  }
  return 1;
}

double PosecellNetwork::norm2d(double var, int x, int y, int z, int dim_centre)
{
  return 1.0 / (var * sqrt(2.0 * M_PI)) *
         exp(
    (-(x - dim_centre) * (x - dim_centre) - (y - dim_centre) * (y - dim_centre) -
    (z - dim_centre) * (z - dim_centre)) /
    (2.0 * var * var));
}

void PosecellNetwork::create_experience()
{
  PosecellVisualTemplate * pcvt = &visual_templates[current_vt];
  experiences.resize(experiences.size() + 1);
  current_exp = experiences.size() - 1;
  PosecellExperience * exp = &experiences[current_exp];
  exp->x_pc = x();
  exp->y_pc = y();
  exp->th_pc = th();
  exp->vt_id = current_vt;
  pcvt->exps.push_back(current_exp);
}

// ============================================================================
// get_action — activity packet 상태를 분석해서 Experience Map에 보낼 액션을 결정한다.
//
// 호출 조건: odo_update && vt_update 가 모두 true일 때만 실행
//   (on_odo와 on_view_template 양쪽이 모두 처리된 뒤에만 판단)
//
// 판단 로직:
//   1) experience가 없으면 → CREATE_NODE (최초 노드 생성)
//   2) 현재 template에 연결된 experience가 없으면 → CREATE_NODE
//   3) delta_pc(activity packet이 마지막 experience에서 얼마나 이동했는지) 확인:
//      - delta_pc > EXP_DELTA_PC_THRESHOLD 또는 template이 바뀐 경우:
//        현재 template에 연결된 모든 experience 중 가장 가까운 것을 탐색
//        a) 가장 가까운 delta_pc < threshold → CREATE_EDGE (loop closure!)
//        b) 매칭 없음 → CREATE_NODE (새 장소)
//        c) 매칭 있고 이미 현재 exp → 조건부 CREATE_NODE
//        d) 매칭 있고 다른 exp → SET_NODE (기존 장소로 이동)
// ============================================================================
PosecellNetwork::PosecellAction PosecellNetwork::get_action()
{
  PosecellExperience * experience;
  double delta_pc;
  PosecellAction action = NO_ACTION;

  // on_odo와 on_view_template 양쪽이 모두 갱신됐을 때만 판단
  if (odo_update && vt_update) {
    odo_update = false;
    vt_update = false;
  } else {
    return action;  // 둘 중 하나가 아직 미갱신이면 NO_ACTION
  }

  if (visual_templates.size() == 0) {
    action = NO_ACTION;
    return action;
  }

  if (experiences.size() == 0) {
    // 최초 experience 생성
    create_experience();
    action = CREATE_NODE;
  } else {
    experience = &experiences[current_exp];

    // 현재 activity packet이 마지막 experience 위치에서 얼마나 이동했는지 (격자 단위)
    delta_pc = get_delta_pc(experience->x_pc, experience->y_pc, experience->th_pc);

    PosecellVisualTemplate * pcvt = &visual_templates[current_vt];
    if (pcvt->exps.size() == 0) {
      // 이 template에 연결된 experience가 없음 → 새 experience 생성
      create_experience();
      action = CREATE_NODE;
    } else if (delta_pc > EXP_DELTA_PC_THRESHOLD || current_vt != prev_vt) {
      // activity packet이 충분히 이동했거나, template이 바뀐 경우
      // → 현재 template에 연결된 experience 중 가장 가까운 것 탐색
      int matched_exp_id = -1;
      unsigned int i;
      int min_delta_id = -1;
      double min_delta = DBL_MAX;
      double delta_pc;

      for (i = 0; i < pcvt->exps.size(); i++) {
        if (current_exp == pcvt->exps[i]) {
          continue;  // 현재 experience는 비교 제외
        }

        experience = &experiences[pcvt->exps[i]];
        delta_pc = get_delta_pc(experience->x_pc, experience->y_pc, experience->th_pc);

        if (delta_pc < min_delta) {
          min_delta = delta_pc;
          min_delta_id = pcvt->exps[i];
        }
      }

      // 가장 가까운 experience가 threshold 이내 → loop closure!
      if (min_delta < EXP_DELTA_PC_THRESHOLD) {
        matched_exp_id = min_delta_id;
        action = CREATE_EDGE;  // 현재 experience와 매칭된 experience를 연결
      }

      if (current_exp != (unsigned)matched_exp_id) {
        if (matched_exp_id == -1) {
          // 매칭 없음 → 새 장소
          create_experience();
          action = CREATE_NODE;
        } else {
          // 다른 experience로 전환
          current_exp = matched_exp_id;
          if (action == NO_ACTION) {
            action = SET_NODE;
          }
        }
      } else if (current_vt == prev_vt) {
        // 같은 experience이지만 template도 같은 경우 → 새 experience 생성
        create_experience();
        action = CREATE_NODE;
      }
    }
  }

  return action;
}

// odom을 받아 Pose Cell 네트워크를 한 스텝 업데이트한다.
// 매 odom 메시지마다 호출되며, 내부적으로 CAN 역학과 path integration을 순서대로 수행한다.
//
// 처리 순서 (순서가 중요):
//   1) excite        — activity packet 형태 유지 (에너지 퍼뜨림)
//   2) inhibit       — Mexican hat 효과로 봉우리 하나로 집중
//   3) global_inhibit — 약한 에너지 셀 정리
//   4) normalise     — 전체 에너지 합 = 1로 정규화
//   5) path_integration — odom 속도만큼 activity packet을 격자에서 이동
//   6) find_best     — activity packet 중심(best_x, best_y, best_th) 업데이트
//   7) odo_update = true → get_action()에서 양쪽 업데이트 확인 후 액션 결정
void PosecellNetwork::on_odo(double vtrans, double vrot, double time_diff_s)
{
  // 속도 → 변위 (거리/각도)
  vtrans = vtrans * time_diff_s;
  vrot = vrot * time_diff_s;

  excite();
  inhibit();
  global_inhibit();
  normalise();
  path_integration(vtrans, vrot);
  find_best();
  odo_update = true;  // get_action()에서 odom 업데이트 완료를 확인하는 플래그
}

void PosecellNetwork::create_view_template()
{
  PosecellVisualTemplate * pcvt;
  visual_templates.resize(visual_templates.size() + 1);
  pcvt = &visual_templates[visual_templates.size() - 1];
  pcvt->pc_x = x();
  pcvt->pc_y = y();
  pcvt->pc_th = th();
  pcvt->decay = VT_ACTIVE_DECAY;
}

// ============================================================================
// on_view_template — 장소 재인식 결과를 Pose Cell 네트워크에 주입한다.
//
// 동작:
//   1) 새 template이면 create_view_template()으로 현재 activity packet 위치에 등록
//   2) 기존 template이면:
//      - 최근 10개 template은 에너지 주입 제외 (막 생성된 곳으로 돌아가는 것을 방지)
//      - decay가 낮은(오래 전에 방문한) template일수록 더 많은 에너지 주입
//      - 에너지 공식: PC_VT_INJECT_ENERGY * (30 - exp(1.2 * decay)) / 30
//        → decay가 작을수록 exp가 작고 에너지가 큼 (오래된 장소일수록 강하게 당김)
//      - vt_rad(회전 보정)를 반영해 θ 좌표를 보정한 뒤 inject() 호출
//   3) 모든 template의 decay를 PC_VT_RESTORE만큼 감소 (시간 감쇠)
//      decay < VT_ACTIVE_DECAY 이면 VT_ACTIVE_DECAY로 clamp
//   4) vt_update = true → get_action()에서 양쪽 업데이트 확인 후 액션 결정
// ============================================================================
void PosecellNetwork::on_view_template(unsigned int vt, double vt_rad)
{
  PosecellVisualTemplate * pcvt;

  if (vt >= visual_templates.size()) {
    // 새 template: 현재 activity packet 중심 좌표에 visual template 등록
    create_view_template();
    assert(vt == visual_templates.size() - 1);
  } else {
    pcvt = &visual_templates[vt];

    // 최근 10개 template에는 에너지 주입 안 함
    // (방금 생성된 노드로 activity packet이 강제 이동하는 것 방지)
    if (vt < (visual_templates.size() - 10)) {
      if (vt != current_vt) {
        // 다른 template으로 전환 → decay 변경 없음
      } else {
        pcvt->decay += VT_ACTIVE_DECAY;  // 현재 template 재인식 → decay 증가 (에너지 약화)
      }

      // 에너지 주입량 계산
      // decay가 낮을수록(오래된 장소) exp가 작아져 에너지가 커짐
      // "magic line" — Michael Milford의 경험적 공식
      double energy = PC_VT_INJECT_ENERGY * 1.0 / 30.0 * (30.0 - exp(1.2 * pcvt->decay));
      if (energy > 0) {
        // vt_rad(이미지 shift에서 추정된 회전 오프셋)를 격자 단위로 변환
        vt_delta_pc_th = vt_rad / (2.0 * M_PI) * PC_DIM_TH;

        // template 저장 시점의 θ 좌표에 회전 보정 적용
        double pc_th_corrected = pcvt->pc_th + vt_rad / (2.0 * M_PI) * PC_DIM_TH;
        // θ 축 wrap-around 처리
        if (pc_th_corrected < 0) {
          pc_th_corrected = PC_DIM_TH + pc_th_corrected;
        }
        if (pc_th_corrected >= PC_DIM_TH) {
          pc_th_corrected = pc_th_corrected - PC_DIM_TH;
        }
        // 해당 셀에 에너지 주입 → activity packet이 이 방향으로 당겨짐 (loop closure 효과)
        inject((int)pcvt->pc_x, (int)pcvt->pc_y, (int)pc_th_corrected, energy);
      }
    }
  }

  // 모든 template의 decay를 PC_VT_RESTORE씩 감소 (시간 경과에 따른 감쇠)
  // 바닥값은 VT_ACTIVE_DECAY로 clamp
  for (unsigned int i = 0; i < visual_templates.size(); i++) {
    visual_templates[i].decay -= PC_VT_RESTORE;
    if (visual_templates[i].decay < VT_ACTIVE_DECAY) {
      visual_templates[i].decay = VT_ACTIVE_DECAY;
    }
  }

  prev_vt = current_vt;
  current_vt = vt;

  vt_update = true;  // get_action()에서 양쪽 업데이트 확인을 위한 플래그
}

}  // namespace ratslam
