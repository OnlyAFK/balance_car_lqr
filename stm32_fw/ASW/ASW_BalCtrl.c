/*
 * ASW_BalCtrl.c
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

#include "ASW_BalCtrl.h"
#include "rtwtypes.h"
#include <math.h>
#include "ASW_BalCtrl_types.h"
#include <string.h>

/* Named constants for Chart: '<Root>/02_Safety_FSM' */
#define ASW_BalCtrl_IN_BALANCING       ((uint8_T)1U)
#define ASW_BalCtrl_IN_FALLEN          ((uint8_T)2U)
#define ASW_BalCtrl_IN_IDLE            ((uint8_T)3U)
#define ASW_BalCtrl_IN_NO_ACTIVE_CHILD ((uint8_T)0U)

/* Block states (default storage) */
DW_ASW_BalCtrl_T ASW_BalCtrl_DW;

/* External inputs (root inport signals with default storage) */
ExtU_ASW_BalCtrl_T ASW_BalCtrl_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_ASW_BalCtrl_T ASW_BalCtrl_Y;

/* Real-time model */
static RT_MODEL_ASW_BalCtrl_T ASW_BalCtrl_M_;
RT_MODEL_ASW_BalCtrl_T *const ASW_BalCtrl_M = &ASW_BalCtrl_M_;
const BalCtrl_In_Bus ASW_BalCtrl_rtZBalCtrl_In_Bus = { 0.0F,/* pitch_rad */
  0.0F,                                /* pitch_rate_rads */
  0.0F,                                /* yaw_rate_rads */
  0.0F,                                /* enc_delta_l_rad */
  0.0F,                                /* enc_delta_r_rad */
  0.0F,                                /* v_ref_mps */
  0.0F,                                /* yaw_rate_ref_rads */
  0U,                                  /* enable_cmd */
  0.0F                                 /* theta_zero_offset_rad */
};

const BalCtrl_Out_Bus ASW_BalCtrl_rtZBalCtrl_Out_Bus = { 0.0F,/* duty_l */
  0.0F,                                /* duty_r */
  0U,                                  /* motor_enable */
  0U,                                  /* bal_state */
  0.0F,                                /* dbg_theta_rad */
  0.0F,                                /* dbg_dtheta_rads */
  0.0F,                                /* dbg_x_m */
  0.0F,                                /* dbg_dx_mps */
  0.0F,                                /* dbg_ex_m */
  0.0F,                                /* dbg_yaw_rad */
  0.0F,                                /* dbg_u_bal_duty */
  0.0F                                 /* dbg_u_yaw_duty */
};

/* Model step function */
void ASW_BalCtrl_step(void)
{
  real32_T rtb_AbsTheta;
  real32_T rtb_AccPhiEnc;
  real32_T rtb_AccYaw;
  real32_T rtb_EncWin_Z1;
  real32_T rtb_EncWin_Z2;
  real32_T rtb_EncWin_Z3;
  real32_T rtb_GainRdx;
  real32_T rtb_GainRx;
  real32_T rtb_GyrWin_Z1;
  real32_T rtb_GyrWin_Z2;
  real32_T rtb_GyrWin_Z3;
  real32_T rtb_HalfEnc;
  real32_T rtb_MixL;
  real32_T rtb_NegYaw;
  real32_T rtb_SubTheta;
  real32_T rtb_Y_ExOut;
  real32_T tmp;
  real32_T u0;
  uint8_T rtb_motor_enable;
  boolean_T guard1;

  /* Gain: '<S1>/HalfEnc' incorporates:
   *  Inport: '<Root>/In'
   *  Sum: '<S1>/SumEnc'
   */
  rtb_HalfEnc = (ASW_BalCtrl_U.In.enc_delta_l_rad +
                 ASW_BalCtrl_U.In.enc_delta_r_rad) * ASW_BalCtrl_P.HalfEnc_Gain;

  /* Sum: '<S1>/AccPhiEnc' incorporates:
   *  UnitDelay: '<S1>/UD_PhiEnc'
   */
  rtb_AccPhiEnc = rtb_HalfEnc + ASW_BalCtrl_DW.UD_PhiEnc_DSTATE;

  /* Sum: '<S1>/SubTheta' incorporates:
   *  Constant: '<S1>/C_ThetaZero'
   *  Inport: '<Root>/In'
   *  Sum: '<S1>/SumZero'
   */
  rtb_SubTheta = ASW_BalCtrl_U.In.pitch_rad -
    (ASW_BalCtrl_U.In.theta_zero_offset_rad + ASW_BalCtrl_P.P_ThetaZeroRad);

  /* Gain: '<S1>/GainRx' incorporates:
   *  Sum: '<S1>/SumPhiAbs'
   */
  rtb_GainRx = (rtb_AccPhiEnc + rtb_SubTheta) * ASW_BalCtrl_P.P_R_Wheel;

  /* Abs: '<Root>/AbsTheta' */
  rtb_AbsTheta = fabsf(rtb_SubTheta);

  /* Chart: '<Root>/02_Safety_FSM' */
  guard1 = false;
  if (ASW_BalCtrl_DW.is_active_c3_ASW_BalCtrl == 0) {
    ASW_BalCtrl_DW.is_active_c3_ASW_BalCtrl = 1U;
    ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_IDLE;
    ASW_BalCtrl_Y.Out.bal_state = 0U;
    rtb_motor_enable = 0U;

    /* Switch: '<S3>/X_ExOut' incorporates:
     *  Constant: '<S3>/X_CZero'
     */
    rtb_AbsTheta = ASW_BalCtrl_P.X_CZero_Value;
  } else {
    switch (ASW_BalCtrl_DW.is_c3_ASW_BalCtrl) {
     case ASW_BalCtrl_IN_BALANCING:
      ASW_BalCtrl_Y.Out.bal_state = 1U;
      rtb_motor_enable = 1U;
      if (rtb_AbsTheta > ASW_BalCtrl_P.P_FallAngleRad) {
        ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_FALLEN;
        ASW_BalCtrl_Y.Out.bal_state = 2U;
        rtb_motor_enable = 0U;

        /* Switch: '<S3>/X_ExOut' incorporates:
         *  Constant: '<S3>/X_CZero'
         */
        rtb_AbsTheta = ASW_BalCtrl_P.X_CZero_Value;
      } else if (ASW_BalCtrl_U.In.enable_cmd == 0) {
        ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_IDLE;
        ASW_BalCtrl_Y.Out.bal_state = 0U;
        rtb_motor_enable = 0U;

        /* Switch: '<S3>/X_ExOut' incorporates:
         *  Constant: '<S3>/X_CZero'
         */
        rtb_AbsTheta = ASW_BalCtrl_P.X_CZero_Value;
      } else {
        guard1 = true;
      }
      break;

     case ASW_BalCtrl_IN_FALLEN:
      ASW_BalCtrl_Y.Out.bal_state = 2U;
      rtb_motor_enable = 0U;
      if (ASW_BalCtrl_U.In.enable_cmd == 0) {
        ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_IDLE;
        ASW_BalCtrl_Y.Out.bal_state = 0U;
      }

      /* Switch: '<S3>/X_ExOut' incorporates:
       *  Constant: '<S3>/X_CZero'
       */
      rtb_AbsTheta = ASW_BalCtrl_P.X_CZero_Value;
      break;

     default:
      /* case IN_IDLE: */
      ASW_BalCtrl_Y.Out.bal_state = 0U;
      rtb_motor_enable = 0U;
      if ((ASW_BalCtrl_U.In.enable_cmd == 1) && (rtb_AbsTheta <
           ASW_BalCtrl_P.P_StartAngleRad)) {
        ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_BALANCING;
        ASW_BalCtrl_Y.Out.bal_state = 1U;
        rtb_motor_enable = 1U;
        guard1 = true;
      } else {
        /* Switch: '<S3>/X_ExOut' incorporates:
         *  Constant: '<S3>/X_CZero'
         */
        rtb_AbsTheta = ASW_BalCtrl_P.X_CZero_Value;
      }
      break;
    }
  }

  if (guard1) {
    /* Sum: '<S3>/X_ErrRaw' incorporates:
     *  Constant: '<S3>/X_CTs'
     *  Inport: '<Root>/In'
     *  Product: '<S3>/X_ProdV'
     *  Sum: '<S3>/X_RefPred'
     *  Switch: '<S3>/X_ExOut'
     *  UnitDelay: '<S3>/X_UDRef'
     */
    rtb_AbsTheta = rtb_GainRx - (ASW_BalCtrl_U.In.v_ref_mps * ASW_BalCtrl_P.P_Ts
      + ASW_BalCtrl_DW.X_UDRef_DSTATE);

    /* Switch: '<S6>/Switch2' incorporates:
     *  Constant: '<S3>/X_CMax'
     *  RelationalOperator: '<S6>/LowerRelop1'
     *  RelationalOperator: '<S6>/UpperRelop'
     *  Switch: '<S3>/X_ExOut'
     *  Switch: '<S6>/Switch'
     *  UnaryMinus: '<S3>/X_NegMax'
     */
    if (rtb_AbsTheta > ASW_BalCtrl_P.P_ExMaxM) {
      rtb_AbsTheta = ASW_BalCtrl_P.P_ExMaxM;
    } else if (rtb_AbsTheta < -ASW_BalCtrl_P.P_ExMaxM) {
      /* Switch: '<S6>/Switch' incorporates:
       *  UnaryMinus: '<S3>/X_NegMax'
       */
      rtb_AbsTheta = -ASW_BalCtrl_P.P_ExMaxM;
    }

    /* End of Switch: '<S6>/Switch2' */
  }

  /* End of Chart: '<Root>/02_Safety_FSM' */

  /* UnitDelay: '<S1>/EncWin_Z1' */
  rtb_EncWin_Z1 = ASW_BalCtrl_DW.EncWin_Z1_DSTATE;

  /* UnitDelay: '<S1>/EncWin_Z2' */
  rtb_EncWin_Z2 = ASW_BalCtrl_DW.EncWin_Z2_DSTATE;

  /* UnitDelay: '<S1>/EncWin_Z3' */
  rtb_EncWin_Z3 = ASW_BalCtrl_DW.EncWin_Z3_DSTATE;

  /* UnitDelay: '<S1>/GyrWin_Z1' */
  rtb_GyrWin_Z1 = ASW_BalCtrl_DW.GyrWin_Z1_DSTATE;

  /* UnitDelay: '<S1>/GyrWin_Z2' */
  rtb_GyrWin_Z2 = ASW_BalCtrl_DW.GyrWin_Z2_DSTATE;

  /* UnitDelay: '<S1>/GyrWin_Z3' */
  rtb_GyrWin_Z3 = ASW_BalCtrl_DW.GyrWin_Z3_DSTATE;

  /* Gain: '<S1>/GainRdx' incorporates:
   *  Constant: '<S1>/C_Ts1'
   *  Gain: '<S1>/GainFiveTs'
   *  Gain: '<S1>/GainGyrAvg'
   *  Inport: '<Root>/In'
   *  Product: '<S1>/DivEncVel'
   *  Sum: '<S1>/EncWin_Sum'
   *  Sum: '<S1>/GyrWin_Sum'
   *  Sum: '<S1>/SumVelAbs'
   *  UnitDelay: '<S1>/EncWin_Z1'
   *  UnitDelay: '<S1>/EncWin_Z2'
   *  UnitDelay: '<S1>/EncWin_Z3'
   *  UnitDelay: '<S1>/EncWin_Z4'
   *  UnitDelay: '<S1>/GyrWin_Z1'
   *  UnitDelay: '<S1>/GyrWin_Z2'
   *  UnitDelay: '<S1>/GyrWin_Z3'
   *  UnitDelay: '<S1>/GyrWin_Z4'
   */
  rtb_GainRdx = (((((rtb_HalfEnc + ASW_BalCtrl_DW.EncWin_Z1_DSTATE) +
                    ASW_BalCtrl_DW.EncWin_Z2_DSTATE) +
                   ASW_BalCtrl_DW.EncWin_Z3_DSTATE) +
                  ASW_BalCtrl_DW.EncWin_Z4_DSTATE) /
                 (ASW_BalCtrl_P.GainFiveTs_Gain * ASW_BalCtrl_P.P_Ts) +
                 ((((ASW_BalCtrl_U.In.pitch_rate_rads +
                     ASW_BalCtrl_DW.GyrWin_Z1_DSTATE) +
                    ASW_BalCtrl_DW.GyrWin_Z2_DSTATE) +
                   ASW_BalCtrl_DW.GyrWin_Z3_DSTATE) +
                  ASW_BalCtrl_DW.GyrWin_Z4_DSTATE) *
                 ASW_BalCtrl_P.GainGyrAvg_Gain) * ASW_BalCtrl_P.P_R_Wheel;

  /* Switch: '<S4>/SwEx' incorporates:
   *  Constant: '<S4>/C_PitchOnly'
   *  Constant: '<S4>/C_ZeroS'
   *  Inport: '<Root>/In'
   *  Sum: '<S4>/SubDx'
   *  Switch: '<S4>/SwEdx'
   */
  if (ASW_BalCtrl_P.P_TestPitchOnly != 0) {
    tmp = ASW_BalCtrl_P.C_ZeroS_Value;
    rtb_AccYaw = ASW_BalCtrl_P.C_ZeroS_Value;
  } else {
    tmp = rtb_AbsTheta;
    rtb_AccYaw = rtb_GainRdx - ASW_BalCtrl_U.In.v_ref_mps;
  }

  /* Gain: '<S4>/GainKLqr' incorporates:
   *  Inport: '<Root>/In'
   *  SignalConversion generated from: '<S4>/GainKLqr'
   *  Switch: '<S4>/SwEdx'
   *  Switch: '<S4>/SwEx'
   */
  tmp = ((ASW_BalCtrl_P.P_K_Lqr[0] * tmp + ASW_BalCtrl_P.P_K_Lqr[1] * rtb_AccYaw)
         + ASW_BalCtrl_P.P_K_Lqr[2] * rtb_SubTheta) + ASW_BalCtrl_P.P_K_Lqr[3] *
    ASW_BalCtrl_U.In.pitch_rate_rads;

  /* Sum: '<S1>/AccYaw' incorporates:
   *  Constant: '<S1>/C_TsYaw'
   *  Inport: '<Root>/In'
   *  Product: '<S1>/ProdYaw'
   *  UnitDelay: '<S1>/UD_Yaw'
   */
  rtb_AccYaw = ASW_BalCtrl_U.In.yaw_rate_rads * ASW_BalCtrl_P.P_Ts +
    ASW_BalCtrl_DW.UD_Yaw_DSTATE;

  /* Switch: '<S3>/Y_ExOut' incorporates:
   *  Constant: '<S3>/Y_CZero'
   */
  if (rtb_motor_enable != 0) {
    /* Sum: '<S3>/Y_ErrRaw' incorporates:
     *  Constant: '<S3>/Y_CTs'
     *  Inport: '<Root>/In'
     *  Product: '<S3>/Y_ProdV'
     *  Sum: '<S3>/Y_RefPred'
     *  UnitDelay: '<S3>/Y_UDRef'
     */
    rtb_Y_ExOut = rtb_AccYaw - (ASW_BalCtrl_U.In.yaw_rate_ref_rads *
      ASW_BalCtrl_P.P_Ts + ASW_BalCtrl_DW.Y_UDRef_DSTATE);

    /* Switch: '<S7>/Switch2' incorporates:
     *  Constant: '<S3>/Y_CMax'
     *  RelationalOperator: '<S7>/LowerRelop1'
     *  RelationalOperator: '<S7>/UpperRelop'
     *  Switch: '<S7>/Switch'
     *  UnaryMinus: '<S3>/Y_NegMax'
     */
    if (rtb_Y_ExOut > ASW_BalCtrl_P.P_EyawMaxRad) {
      rtb_Y_ExOut = ASW_BalCtrl_P.P_EyawMaxRad;
    } else if (rtb_Y_ExOut < -ASW_BalCtrl_P.P_EyawMaxRad) {
      /* Switch: '<S7>/Switch' incorporates:
       *  UnaryMinus: '<S3>/Y_NegMax'
       */
      rtb_Y_ExOut = -ASW_BalCtrl_P.P_EyawMaxRad;
    }

    /* End of Switch: '<S7>/Switch2' */
  } else {
    rtb_Y_ExOut = ASW_BalCtrl_P.Y_CZero_Value;
  }

  /* End of Switch: '<S3>/Y_ExOut' */

  /* UnaryMinus: '<S4>/NegYaw' incorporates:
   *  Gain: '<S4>/GainKdYaw'
   *  Gain: '<S4>/GainKpYaw'
   *  Inport: '<Root>/In'
   *  Sum: '<S4>/SubYawRate'
   *  Sum: '<S4>/SumYawPD'
   */
  rtb_NegYaw = -((ASW_BalCtrl_U.In.yaw_rate_rads -
                  ASW_BalCtrl_U.In.yaw_rate_ref_rads) * ASW_BalCtrl_P.P_KdYaw +
                 ASW_BalCtrl_P.P_KpYaw * rtb_Y_ExOut);

  /* Switch: '<S8>/Switch2' incorporates:
   *  Constant: '<S4>/C_YawMax'
   *  RelationalOperator: '<S8>/LowerRelop1'
   *  RelationalOperator: '<S8>/UpperRelop'
   *  Switch: '<S8>/Switch'
   *  UnaryMinus: '<S4>/NegYaw'
   *  UnaryMinus: '<S4>/NegYawMax'
   */
  if (rtb_NegYaw > ASW_BalCtrl_P.P_YawDutyMax) {
    rtb_NegYaw = ASW_BalCtrl_P.P_YawDutyMax;
  } else if (rtb_NegYaw < -ASW_BalCtrl_P.P_YawDutyMax) {
    /* Switch: '<S8>/Switch' incorporates:
     *  UnaryMinus: '<S4>/NegYawMax'
     */
    rtb_NegYaw = -ASW_BalCtrl_P.P_YawDutyMax;
  }

  /* End of Switch: '<S8>/Switch2' */

  /* Switch: '<S5>/L_Gate' incorporates:
   *  Constant: '<S5>/R_CZero'
   *  Switch: '<S5>/R_Gate'
   */
  if (rtb_motor_enable != 0) {
    /* Sum: '<S5>/MixL' incorporates:
     *  UnaryMinus: '<S4>/NegBal'
     */
    rtb_MixL = -tmp - rtb_NegYaw;

    /* Product: '<S5>/L_DivBand' incorporates:
     *  Constant: '<S5>/L_CBand'
     */
    u0 = rtb_MixL / ASW_BalCtrl_P.P_DeadzoneBand;

    /* Saturate: '<S5>/L_SatOne' */
    if (u0 > ASW_BalCtrl_P.L_SatOne_UpperSat) {
      u0 = ASW_BalCtrl_P.L_SatOne_UpperSat;
    } else if (u0 < ASW_BalCtrl_P.L_SatOne_LowerSat) {
      u0 = ASW_BalCtrl_P.L_SatOne_LowerSat;
    }

    /* Sum: '<S5>/L_AddDZ' incorporates:
     *  Gain: '<S5>/L_GainDZ'
     *  Saturate: '<S5>/L_SatOne'
     */
    rtb_MixL += ASW_BalCtrl_P.P_DeadzoneDuty * u0;

    /* Switch: '<S9>/Switch2' incorporates:
     *  Constant: '<S5>/L_CDutyMax'
     *  RelationalOperator: '<S9>/LowerRelop1'
     *  RelationalOperator: '<S9>/UpperRelop'
     *  Switch: '<S9>/Switch'
     *  UnaryMinus: '<S5>/L_NegDutyMax'
     */
    if (rtb_MixL > ASW_BalCtrl_P.P_DutyMax) {
      /* BusCreator: '<Root>/OutBusCre' incorporates:
       *  Outport: '<Root>/Out'
       */
      ASW_BalCtrl_Y.Out.duty_l = ASW_BalCtrl_P.P_DutyMax;
    } else if (rtb_MixL < -ASW_BalCtrl_P.P_DutyMax) {
      /* Switch: '<S9>/Switch' incorporates:
       *  BusCreator: '<Root>/OutBusCre'
       *  Outport: '<Root>/Out'
       *  UnaryMinus: '<S5>/L_NegDutyMax'
       */
      ASW_BalCtrl_Y.Out.duty_l = -ASW_BalCtrl_P.P_DutyMax;
    } else {
      /* BusCreator: '<Root>/OutBusCre' incorporates:
       *  Outport: '<Root>/Out'
       *  Switch: '<S9>/Switch'
       */
      ASW_BalCtrl_Y.Out.duty_l = rtb_MixL;
    }

    /* End of Switch: '<S9>/Switch2' */

    /* Sum: '<S5>/MixR' incorporates:
     *  UnaryMinus: '<S4>/NegBal'
     */
    rtb_MixL = -tmp + rtb_NegYaw;

    /* Product: '<S5>/R_DivBand' incorporates:
     *  Constant: '<S5>/R_CBand'
     */
    u0 = rtb_MixL / ASW_BalCtrl_P.P_DeadzoneBand;

    /* Saturate: '<S5>/R_SatOne' */
    if (u0 > ASW_BalCtrl_P.R_SatOne_UpperSat) {
      u0 = ASW_BalCtrl_P.R_SatOne_UpperSat;
    } else if (u0 < ASW_BalCtrl_P.R_SatOne_LowerSat) {
      u0 = ASW_BalCtrl_P.R_SatOne_LowerSat;
    }

    /* Sum: '<S5>/R_AddDZ' incorporates:
     *  Gain: '<S5>/R_GainDZ'
     *  Saturate: '<S5>/R_SatOne'
     */
    rtb_MixL += ASW_BalCtrl_P.P_DeadzoneDuty * u0;

    /* Switch: '<S10>/Switch2' incorporates:
     *  Constant: '<S5>/R_CDutyMax'
     *  RelationalOperator: '<S10>/LowerRelop1'
     *  RelationalOperator: '<S10>/UpperRelop'
     *  Switch: '<S10>/Switch'
     *  UnaryMinus: '<S5>/R_NegDutyMax'
     */
    if (rtb_MixL > ASW_BalCtrl_P.P_DutyMax) {
      ASW_BalCtrl_Y.Out.duty_r = ASW_BalCtrl_P.P_DutyMax;
    } else if (rtb_MixL < -ASW_BalCtrl_P.P_DutyMax) {
      /* Switch: '<S10>/Switch' incorporates:
       *  UnaryMinus: '<S5>/R_NegDutyMax'
       */
      ASW_BalCtrl_Y.Out.duty_r = -ASW_BalCtrl_P.P_DutyMax;
    } else {
      ASW_BalCtrl_Y.Out.duty_r = rtb_MixL;
    }

    /* End of Switch: '<S10>/Switch2' */
  } else {
    /* BusCreator: '<Root>/OutBusCre' incorporates:
     *  Constant: '<S5>/L_CZero'
     *  Outport: '<Root>/Out'
     */
    ASW_BalCtrl_Y.Out.duty_l = ASW_BalCtrl_P.L_CZero_Value;
    ASW_BalCtrl_Y.Out.duty_r = ASW_BalCtrl_P.R_CZero_Value;
  }

  /* End of Switch: '<S5>/L_Gate' */

  /* BusCreator: '<Root>/OutBusCre' incorporates:
   *  Inport: '<Root>/In'
   *  Outport: '<Root>/Out'
   *  UnaryMinus: '<S4>/NegBal'
   */
  ASW_BalCtrl_Y.Out.motor_enable = rtb_motor_enable;
  ASW_BalCtrl_Y.Out.dbg_theta_rad = rtb_SubTheta;
  ASW_BalCtrl_Y.Out.dbg_dtheta_rads = ASW_BalCtrl_U.In.pitch_rate_rads;
  ASW_BalCtrl_Y.Out.dbg_x_m = rtb_GainRx;
  ASW_BalCtrl_Y.Out.dbg_dx_mps = rtb_GainRdx;
  ASW_BalCtrl_Y.Out.dbg_ex_m = rtb_AbsTheta;
  ASW_BalCtrl_Y.Out.dbg_yaw_rad = rtb_AccYaw;
  ASW_BalCtrl_Y.Out.dbg_u_bal_duty = -tmp;
  ASW_BalCtrl_Y.Out.dbg_u_yaw_duty = rtb_NegYaw;

  /* Update for UnitDelay: '<S1>/UD_PhiEnc' */
  ASW_BalCtrl_DW.UD_PhiEnc_DSTATE = rtb_AccPhiEnc;

  /* Update for UnitDelay: '<S3>/X_UDRef' incorporates:
   *  Sum: '<S3>/X_BackCalc'
   */
  ASW_BalCtrl_DW.X_UDRef_DSTATE = rtb_GainRx - rtb_AbsTheta;

  /* Update for UnitDelay: '<S1>/EncWin_Z1' */
  ASW_BalCtrl_DW.EncWin_Z1_DSTATE = rtb_HalfEnc;

  /* Update for UnitDelay: '<S1>/EncWin_Z2' */
  ASW_BalCtrl_DW.EncWin_Z2_DSTATE = rtb_EncWin_Z1;

  /* Update for UnitDelay: '<S1>/EncWin_Z3' */
  ASW_BalCtrl_DW.EncWin_Z3_DSTATE = rtb_EncWin_Z2;

  /* Update for UnitDelay: '<S1>/EncWin_Z4' */
  ASW_BalCtrl_DW.EncWin_Z4_DSTATE = rtb_EncWin_Z3;

  /* Update for UnitDelay: '<S1>/GyrWin_Z1' incorporates:
   *  Inport: '<Root>/In'
   */
  ASW_BalCtrl_DW.GyrWin_Z1_DSTATE = ASW_BalCtrl_U.In.pitch_rate_rads;

  /* Update for UnitDelay: '<S1>/GyrWin_Z2' */
  ASW_BalCtrl_DW.GyrWin_Z2_DSTATE = rtb_GyrWin_Z1;

  /* Update for UnitDelay: '<S1>/GyrWin_Z3' */
  ASW_BalCtrl_DW.GyrWin_Z3_DSTATE = rtb_GyrWin_Z2;

  /* Update for UnitDelay: '<S1>/GyrWin_Z4' */
  ASW_BalCtrl_DW.GyrWin_Z4_DSTATE = rtb_GyrWin_Z3;

  /* Update for UnitDelay: '<S1>/UD_Yaw' */
  ASW_BalCtrl_DW.UD_Yaw_DSTATE = rtb_AccYaw;

  /* Update for UnitDelay: '<S3>/Y_UDRef' incorporates:
   *  Sum: '<S3>/Y_BackCalc'
   */
  ASW_BalCtrl_DW.Y_UDRef_DSTATE = rtb_AccYaw - rtb_Y_ExOut;
}

/* Model initialize function */
void ASW_BalCtrl_initialize(void)
{
  /* Registration code */

  /* initialize error status */
  rtmSetErrorStatus(ASW_BalCtrl_M, (NULL));

  /* states (dwork) */
  (void) memset((void *)&ASW_BalCtrl_DW, 0,
                sizeof(DW_ASW_BalCtrl_T));

  /* external inputs */
  ASW_BalCtrl_U.In = ASW_BalCtrl_rtZBalCtrl_In_Bus;

  /* external outputs */
  ASW_BalCtrl_Y.Out = ASW_BalCtrl_rtZBalCtrl_Out_Bus;

  /* InitializeConditions for UnitDelay: '<S1>/UD_PhiEnc' */
  ASW_BalCtrl_DW.UD_PhiEnc_DSTATE = ASW_BalCtrl_P.UD_PhiEnc_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S3>/X_UDRef' */
  ASW_BalCtrl_DW.X_UDRef_DSTATE = ASW_BalCtrl_P.X_UDRef_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/EncWin_Z1' */
  ASW_BalCtrl_DW.EncWin_Z1_DSTATE = ASW_BalCtrl_P.EncWin_Z1_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/EncWin_Z2' */
  ASW_BalCtrl_DW.EncWin_Z2_DSTATE = ASW_BalCtrl_P.EncWin_Z2_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/EncWin_Z3' */
  ASW_BalCtrl_DW.EncWin_Z3_DSTATE = ASW_BalCtrl_P.EncWin_Z3_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/EncWin_Z4' */
  ASW_BalCtrl_DW.EncWin_Z4_DSTATE = ASW_BalCtrl_P.EncWin_Z4_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/GyrWin_Z1' */
  ASW_BalCtrl_DW.GyrWin_Z1_DSTATE = ASW_BalCtrl_P.GyrWin_Z1_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/GyrWin_Z2' */
  ASW_BalCtrl_DW.GyrWin_Z2_DSTATE = ASW_BalCtrl_P.GyrWin_Z2_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/GyrWin_Z3' */
  ASW_BalCtrl_DW.GyrWin_Z3_DSTATE = ASW_BalCtrl_P.GyrWin_Z3_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/GyrWin_Z4' */
  ASW_BalCtrl_DW.GyrWin_Z4_DSTATE = ASW_BalCtrl_P.GyrWin_Z4_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S1>/UD_Yaw' */
  ASW_BalCtrl_DW.UD_Yaw_DSTATE = ASW_BalCtrl_P.UD_Yaw_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S3>/Y_UDRef' */
  ASW_BalCtrl_DW.Y_UDRef_DSTATE = ASW_BalCtrl_P.Y_UDRef_InitialCondition;

  /* SystemInitialize for Chart: '<Root>/02_Safety_FSM' */
  ASW_BalCtrl_Y.Out.bal_state = 0U;
  ASW_BalCtrl_DW.is_active_c3_ASW_BalCtrl = 0U;
  ASW_BalCtrl_DW.is_c3_ASW_BalCtrl = ASW_BalCtrl_IN_NO_ACTIVE_CHILD;
}

/* Model terminate function */
void ASW_BalCtrl_terminate(void)
{
  /* (no terminate code required) */
}
