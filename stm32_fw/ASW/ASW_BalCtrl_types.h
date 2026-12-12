/*
 * ASW_BalCtrl_types.h
 *
 * Code generation for model "ASW_BalCtrl".
 *
 * Model version              : 1.1
 * Simulink Coder version : 26.1 (R2026a) 20-Nov-2025
 * C source code generated on : Sat Dec 12 21:03:49 2026
 *
 * Target selection: grt.tlc
 * Note: GRT includes extra infrastructure and instrumentation for prototyping
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef ASW_BalCtrl_types_h_
#define ASW_BalCtrl_types_h_
#include "rtwtypes.h"
#ifndef DEFINED_TYPEDEF_FOR_BalCtrl_In_Bus_
#define DEFINED_TYPEDEF_FOR_BalCtrl_In_Bus_

typedef struct {
  real32_T pitch_rad;
  real32_T pitch_rate_rads;
  real32_T yaw_rate_rads;
  real32_T enc_delta_l_rad;
  real32_T enc_delta_r_rad;
  real32_T v_ref_mps;
  real32_T yaw_rate_ref_rads;
  uint8_T enable_cmd;
  real32_T theta_zero_offset_rad;
} BalCtrl_In_Bus;

#endif

#ifndef DEFINED_TYPEDEF_FOR_BalCtrl_Out_Bus_
#define DEFINED_TYPEDEF_FOR_BalCtrl_Out_Bus_

typedef struct {
  real32_T duty_l;
  real32_T duty_r;
  uint8_T motor_enable;
  uint8_T bal_state;
  real32_T dbg_theta_rad;
  real32_T dbg_dtheta_rads;
  real32_T dbg_x_m;
  real32_T dbg_dx_mps;
  real32_T dbg_ex_m;
  real32_T dbg_yaw_rad;
  real32_T dbg_u_bal_duty;
  real32_T dbg_u_yaw_duty;
} BalCtrl_Out_Bus;

#endif

/* Parameters (default storage) */
typedef struct P_ASW_BalCtrl_T_ P_ASW_BalCtrl_T;

/* Forward declaration for rtModel */
typedef struct tag_RTM_ASW_BalCtrl_T RT_MODEL_ASW_BalCtrl_T;

#endif                                 /* ASW_BalCtrl_types_h_ */
