/*
 * ASW_BalCtrl_data.c
 *
 * Code generation for model "ASW_BalCtrl".
 *
 * Model version              : 1.1
 * Simulink Coder version : 26.1 (R2026a) 20-Nov-2025
 * C source code generated on : Sun Dec 13 21:42:26 2026
 *
 * Target selection: grt.tlc
 * Note: GRT includes extra infrastructure and instrumentation for prototyping
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "ASW_BalCtrl.h"

/* Block parameters (default storage) */
P_ASW_BalCtrl_T ASW_BalCtrl_P = {
  /* Variable: P_DeadzoneBand
   * Referenced by:
   *   '<S5>/L_CBand'
   *   '<S5>/R_CBand'
   */
  0.035F,

  /* Variable: P_DeadzoneDuty
   * Referenced by:
   *   '<S5>/L_GainDZ'
   *   '<S5>/R_GainDZ'
   */
  0.0F,

  /* Variable: P_DutyMax
   * Referenced by:
   *   '<S5>/L_CDutyMax'
   *   '<S5>/R_CDutyMax'
   */
  0.65F,

  /* Variable: P_EdxMaxMps
   * Referenced by: '<S4>/C_EdxMax'
   */
  0.2F,

  /* Variable: P_ExMaxM
   * Referenced by: '<S3>/X_CMax'
   */
  0.25F,

  /* Variable: P_EyawMaxRad
   * Referenced by: '<S3>/Y_CMax'
   */
  0.5F,

  /* Variable: P_FallAngleRad
   * Referenced by: '<Root>/02_Safety_FSM'
   */
  0.663225114F,

  /* Variable: P_K_Lqr
   * Referenced by: '<S4>/GainKLqr'
   */
  { -0.500228763F, -1.15708721F, -1.42103875F, -0.0988425761F },

  /* Variable: P_KdYaw
   * Referenced by: '<S4>/GainKdYaw'
   */
  0.06F,

  /* Variable: P_KpYaw
   * Referenced by: '<S4>/GainKpYaw'
   */
  0.18F,

  /* Variable: P_R_Wheel
   * Referenced by:
   *   '<S1>/GainRdx'
   *   '<S1>/GainRx'
   */
  0.02815F,

  /* Variable: P_StartAngleRad
   * Referenced by: '<Root>/02_Safety_FSM'
   */
  0.17453292F,

  /* Variable: P_ThetaZeroRad
   * Referenced by: '<S1>/C_ThetaZero'
   */
  0.0F,

  /* Variable: P_Ts
   * Referenced by:
   *   '<S1>/C_Ts1'
   *   '<S1>/C_TsYaw'
   *   '<S3>/RL_V_CTs'
   *   '<S3>/RL_Y_CTs'
   *   '<S3>/X_CTs'
   *   '<S3>/Y_CTs'
   */
  0.005F,

  /* Variable: P_VrefAccelMax
   * Referenced by: '<S3>/RL_V_CAcc'
   */
  0.45F,

  /* Variable: P_YawAccelMax
   * Referenced by: '<S3>/RL_Y_CAcc'
   */
  3.0F,

  /* Variable: P_YawDutyMax
   * Referenced by: '<S4>/C_YawMax'
   */
  0.25F,

  /* Variable: P_TestPitchOnly
   * Referenced by: '<S4>/C_PitchOnly'
   */
  0U,

  /* Expression: single(1)
   * Referenced by: '<S5>/L_SatOne'
   */
  1.0F,

  /* Expression: single(-1)
   * Referenced by: '<S5>/L_SatOne'
   */
  -1.0F,

  /* Expression: single(1)
   * Referenced by: '<S5>/R_SatOne'
   */
  1.0F,

  /* Expression: single(-1)
   * Referenced by: '<S5>/R_SatOne'
   */
  -1.0F,

  /* Expression: single(0)
   * Referenced by: '<S4>/C_ZeroS'
   */
  0.0F,

  /* Expression: single(0.5)
   * Referenced by: '<S1>/HalfEnc'
   */
  0.5F,

  /* Expression: single(0)
   * Referenced by: '<S1>/UD_PhiEnc'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/X_UDRef'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/RL_V_UD'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/RL_V_CZero'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/X_CZero'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/EncWin_Z1'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/EncWin_Z2'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/EncWin_Z3'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/EncWin_Z4'
   */
  0.0F,

  /* Expression: single(5.0)
   * Referenced by: '<S1>/GainFiveTs'
   */
  5.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/GyrWin_Z1'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/GyrWin_Z2'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/GyrWin_Z3'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S1>/GyrWin_Z4'
   */
  0.0F,

  /* Expression: single(0.2)
   * Referenced by: '<S1>/GainGyrAvg'
   */
  0.2F,

  /* Expression: single(0)
   * Referenced by: '<S1>/UD_Yaw'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/Y_UDRef'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/RL_Y_UD'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/RL_Y_CZero'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S3>/Y_CZero'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S5>/L_CZero'
   */
  0.0F,

  /* Expression: single(0)
   * Referenced by: '<S5>/R_CZero'
   */
  0.0F
};
