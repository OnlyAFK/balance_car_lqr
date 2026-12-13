/*
 * ASW_BalCtrl.h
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

#ifndef ASW_BalCtrl_h_
#define ASW_BalCtrl_h_
#ifndef ASW_BalCtrl_COMMON_INCLUDES_
#define ASW_BalCtrl_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#endif                                 /* ASW_BalCtrl_COMMON_INCLUDES_ */

#include "ASW_BalCtrl_types.h"
#include <stddef.h>
#include <string.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real32_T UD_PhiEnc_DSTATE;           /* '<S1>/UD_PhiEnc' */
  real32_T X_UDRef_DSTATE;             /* '<S3>/X_UDRef' */
  real32_T RL_V_UD_DSTATE;             /* '<S3>/RL_V_UD' */
  real32_T EncWin_Z1_DSTATE;           /* '<S1>/EncWin_Z1' */
  real32_T EncWin_Z2_DSTATE;           /* '<S1>/EncWin_Z2' */
  real32_T EncWin_Z3_DSTATE;           /* '<S1>/EncWin_Z3' */
  real32_T EncWin_Z4_DSTATE;           /* '<S1>/EncWin_Z4' */
  real32_T GyrWin_Z1_DSTATE;           /* '<S1>/GyrWin_Z1' */
  real32_T GyrWin_Z2_DSTATE;           /* '<S1>/GyrWin_Z2' */
  real32_T GyrWin_Z3_DSTATE;           /* '<S1>/GyrWin_Z3' */
  real32_T GyrWin_Z4_DSTATE;           /* '<S1>/GyrWin_Z4' */
  real32_T UD_Yaw_DSTATE;              /* '<S1>/UD_Yaw' */
  real32_T Y_UDRef_DSTATE;             /* '<S3>/Y_UDRef' */
  real32_T RL_Y_UD_DSTATE;             /* '<S3>/RL_Y_UD' */
  uint8_T is_active_c3_ASW_BalCtrl;    /* '<Root>/02_Safety_FSM' */
  uint8_T is_c3_ASW_BalCtrl;           /* '<Root>/02_Safety_FSM' */
} DW_ASW_BalCtrl_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  BalCtrl_In_Bus In;                   /* '<Root>/In' */
} ExtU_ASW_BalCtrl_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  BalCtrl_Out_Bus Out;                 /* '<Root>/Out' */
} ExtY_ASW_BalCtrl_T;

/* Parameters (default storage) */
struct P_ASW_BalCtrl_T_ {
  real32_T P_DeadzoneBand;             /* Variable: P_DeadzoneBand
                                        * Referenced by:
                                        *   '<S5>/L_CBand'
                                        *   '<S5>/R_CBand'
                                        */
  real32_T P_DeadzoneDuty;             /* Variable: P_DeadzoneDuty
                                        * Referenced by:
                                        *   '<S5>/L_GainDZ'
                                        *   '<S5>/R_GainDZ'
                                        */
  real32_T P_DutyMax;                  /* Variable: P_DutyMax
                                        * Referenced by:
                                        *   '<S5>/L_CDutyMax'
                                        *   '<S5>/R_CDutyMax'
                                        */
  real32_T P_EdxMaxMps;                /* Variable: P_EdxMaxMps
                                        * Referenced by: '<S4>/C_EdxMax'
                                        */
  real32_T P_ExMaxM;                   /* Variable: P_ExMaxM
                                        * Referenced by: '<S3>/X_CMax'
                                        */
  real32_T P_EyawMaxRad;               /* Variable: P_EyawMaxRad
                                        * Referenced by: '<S3>/Y_CMax'
                                        */
  real32_T P_FallAngleRad;             /* Variable: P_FallAngleRad
                                        * Referenced by: '<Root>/02_Safety_FSM'
                                        */
  real32_T P_K_Lqr[4];                 /* Variable: P_K_Lqr
                                        * Referenced by: '<S4>/GainKLqr'
                                        */
  real32_T P_KdYaw;                    /* Variable: P_KdYaw
                                        * Referenced by: '<S4>/GainKdYaw'
                                        */
  real32_T P_KpYaw;                    /* Variable: P_KpYaw
                                        * Referenced by: '<S4>/GainKpYaw'
                                        */
  real32_T P_R_Wheel;                  /* Variable: P_R_Wheel
                                        * Referenced by:
                                        *   '<S1>/GainRdx'
                                        *   '<S1>/GainRx'
                                        */
  real32_T P_StartAngleRad;            /* Variable: P_StartAngleRad
                                        * Referenced by: '<Root>/02_Safety_FSM'
                                        */
  real32_T P_ThetaZeroRad;             /* Variable: P_ThetaZeroRad
                                        * Referenced by: '<S1>/C_ThetaZero'
                                        */
  real32_T P_Ts;                       /* Variable: P_Ts
                                        * Referenced by:
                                        *   '<S1>/C_Ts1'
                                        *   '<S1>/C_TsYaw'
                                        *   '<S3>/RL_V_CTs'
                                        *   '<S3>/RL_Y_CTs'
                                        *   '<S3>/X_CTs'
                                        *   '<S3>/Y_CTs'
                                        */
  real32_T P_VrefAccelMax;             /* Variable: P_VrefAccelMax
                                        * Referenced by: '<S3>/RL_V_CAcc'
                                        */
  real32_T P_YawAccelMax;              /* Variable: P_YawAccelMax
                                        * Referenced by: '<S3>/RL_Y_CAcc'
                                        */
  real32_T P_YawDutyMax;               /* Variable: P_YawDutyMax
                                        * Referenced by: '<S4>/C_YawMax'
                                        */
  uint8_T P_TestPitchOnly;             /* Variable: P_TestPitchOnly
                                        * Referenced by: '<S4>/C_PitchOnly'
                                        */
  real32_T L_SatOne_UpperSat;          /* Expression: single(1)
                                        * Referenced by: '<S5>/L_SatOne'
                                        */
  real32_T L_SatOne_LowerSat;          /* Expression: single(-1)
                                        * Referenced by: '<S5>/L_SatOne'
                                        */
  real32_T R_SatOne_UpperSat;          /* Expression: single(1)
                                        * Referenced by: '<S5>/R_SatOne'
                                        */
  real32_T R_SatOne_LowerSat;          /* Expression: single(-1)
                                        * Referenced by: '<S5>/R_SatOne'
                                        */
  real32_T C_ZeroS_Value;              /* Expression: single(0)
                                        * Referenced by: '<S4>/C_ZeroS'
                                        */
  real32_T HalfEnc_Gain;               /* Expression: single(0.5)
                                        * Referenced by: '<S1>/HalfEnc'
                                        */
  real32_T UD_PhiEnc_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/UD_PhiEnc'
                                        */
  real32_T X_UDRef_InitialCondition;   /* Expression: single(0)
                                        * Referenced by: '<S3>/X_UDRef'
                                        */
  real32_T RL_V_UD_InitialCondition;   /* Expression: single(0)
                                        * Referenced by: '<S3>/RL_V_UD'
                                        */
  real32_T RL_V_CZero_Value;           /* Expression: single(0)
                                        * Referenced by: '<S3>/RL_V_CZero'
                                        */
  real32_T X_CZero_Value;              /* Expression: single(0)
                                        * Referenced by: '<S3>/X_CZero'
                                        */
  real32_T EncWin_Z1_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/EncWin_Z1'
                                        */
  real32_T EncWin_Z2_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/EncWin_Z2'
                                        */
  real32_T EncWin_Z3_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/EncWin_Z3'
                                        */
  real32_T EncWin_Z4_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/EncWin_Z4'
                                        */
  real32_T GainFiveTs_Gain;            /* Expression: single(5.0)
                                        * Referenced by: '<S1>/GainFiveTs'
                                        */
  real32_T GyrWin_Z1_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/GyrWin_Z1'
                                        */
  real32_T GyrWin_Z2_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/GyrWin_Z2'
                                        */
  real32_T GyrWin_Z3_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/GyrWin_Z3'
                                        */
  real32_T GyrWin_Z4_InitialCondition; /* Expression: single(0)
                                        * Referenced by: '<S1>/GyrWin_Z4'
                                        */
  real32_T GainGyrAvg_Gain;            /* Expression: single(0.2)
                                        * Referenced by: '<S1>/GainGyrAvg'
                                        */
  real32_T UD_Yaw_InitialCondition;    /* Expression: single(0)
                                        * Referenced by: '<S1>/UD_Yaw'
                                        */
  real32_T Y_UDRef_InitialCondition;   /* Expression: single(0)
                                        * Referenced by: '<S3>/Y_UDRef'
                                        */
  real32_T RL_Y_UD_InitialCondition;   /* Expression: single(0)
                                        * Referenced by: '<S3>/RL_Y_UD'
                                        */
  real32_T RL_Y_CZero_Value;           /* Expression: single(0)
                                        * Referenced by: '<S3>/RL_Y_CZero'
                                        */
  real32_T Y_CZero_Value;              /* Expression: single(0)
                                        * Referenced by: '<S3>/Y_CZero'
                                        */
  real32_T L_CZero_Value;              /* Expression: single(0)
                                        * Referenced by: '<S5>/L_CZero'
                                        */
  real32_T R_CZero_Value;              /* Expression: single(0)
                                        * Referenced by: '<S5>/R_CZero'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_ASW_BalCtrl_T {
  const char_T *errorStatus;
};

/* Block parameters (default storage) */
extern P_ASW_BalCtrl_T ASW_BalCtrl_P;

/* Block states (default storage) */
extern DW_ASW_BalCtrl_T ASW_BalCtrl_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_ASW_BalCtrl_T ASW_BalCtrl_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_ASW_BalCtrl_T ASW_BalCtrl_Y;

/* External data declarations for dependent source files */
extern const BalCtrl_In_Bus ASW_BalCtrl_rtZBalCtrl_In_Bus;/* BalCtrl_In_Bus ground */
extern const BalCtrl_Out_Bus ASW_BalCtrl_rtZBalCtrl_Out_Bus;/* BalCtrl_Out_Bus ground */

/* Model entry point functions */
extern void ASW_BalCtrl_initialize(void);
extern void ASW_BalCtrl_step(void);
extern void ASW_BalCtrl_terminate(void);

/* Real-time Model object */
extern RT_MODEL_ASW_BalCtrl_T *const ASW_BalCtrl_M;

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'ASW_BalCtrl'
 * '<S1>'   : 'ASW_BalCtrl/01_Input_Kinematics'
 * '<S2>'   : 'ASW_BalCtrl/02_Safety_FSM'
 * '<S3>'   : 'ASW_BalCtrl/03_Ref_AntiWindup'
 * '<S4>'   : 'ASW_BalCtrl/04_LQR_and_Yaw_Ctrl'
 * '<S5>'   : 'ASW_BalCtrl/05_Mixer_Deadzone_Output'
 * '<S6>'   : 'ASW_BalCtrl/03_Ref_AntiWindup/RL_V_SatStep'
 * '<S7>'   : 'ASW_BalCtrl/03_Ref_AntiWindup/RL_Y_SatStep'
 * '<S8>'   : 'ASW_BalCtrl/03_Ref_AntiWindup/X_SatErr'
 * '<S9>'   : 'ASW_BalCtrl/03_Ref_AntiWindup/Y_SatErr'
 * '<S10>'  : 'ASW_BalCtrl/04_LQR_and_Yaw_Ctrl/SatEdx'
 * '<S11>'  : 'ASW_BalCtrl/04_LQR_and_Yaw_Ctrl/SatYaw'
 * '<S12>'  : 'ASW_BalCtrl/05_Mixer_Deadzone_Output/L_SatDuty'
 * '<S13>'  : 'ASW_BalCtrl/05_Mixer_Deadzone_Output/R_SatDuty'
 */
#endif                                 /* ASW_BalCtrl_h_ */
