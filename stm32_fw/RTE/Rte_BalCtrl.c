#include "Rte_BalCtrl.h"
#include "ASW_BalCtrl.h"
#include "stm32f10x.h"

static Rte_BalCtrl_In_t  s_rte_in;
static Rte_BalCtrl_Out_t s_rte_out;

void Rte_BalCtrl_Init(void)
{
    ASW_BalCtrl_initialize();

    s_rte_in.pitch_rad             = 0.0f;
    s_rte_in.pitch_rate_rads       = 0.0f;
    s_rte_in.yaw_rate_rads         = 0.0f;
    s_rte_in.enc_delta_l_rad       = 0.0f;
    s_rte_in.enc_delta_r_rad       = 0.0f;
    s_rte_in.v_ref_mps             = 0.0f;
    s_rte_in.yaw_rate_ref_rads     = 0.0f;
    s_rte_in.enable_cmd            = 0U;
    s_rte_in.theta_zero_offset_rad = 0.0f;

    s_rte_out.duty_l          = 0.0f;
    s_rte_out.duty_r          = 0.0f;
    s_rte_out.motor_enable    = 0U;
    s_rte_out.bal_state       = RTE_BAL_STATE_IDLE;
    s_rte_out.dbg_theta_rad   = 0.0f;
    s_rte_out.dbg_dtheta_rads = 0.0f;
    s_rte_out.dbg_x_m         = 0.0f;
    s_rte_out.dbg_dx_mps      = 0.0f;
    s_rte_out.dbg_ex_m        = 0.0f;
    s_rte_out.dbg_yaw_rad     = 0.0f;
    s_rte_out.dbg_u_bal_duty  = 0.0f;
    s_rte_out.dbg_u_yaw_duty  = 0.0f;
}

void Rte_Write_BalCtrl_In(const Rte_BalCtrl_In_t *in)
{
    if (in == 0) {
        return;
    }
    s_rte_in = *in;
}

void Rte_BalCtrl_Step_5ms(void)
{
    ASW_BalCtrl_U.In.pitch_rad             = s_rte_in.pitch_rad;
    ASW_BalCtrl_U.In.pitch_rate_rads       = s_rte_in.pitch_rate_rads;
    ASW_BalCtrl_U.In.yaw_rate_rads         = s_rte_in.yaw_rate_rads;
    ASW_BalCtrl_U.In.enc_delta_l_rad       = s_rte_in.enc_delta_l_rad;
    ASW_BalCtrl_U.In.enc_delta_r_rad       = s_rte_in.enc_delta_r_rad;
    ASW_BalCtrl_U.In.v_ref_mps             = s_rte_in.v_ref_mps;
    ASW_BalCtrl_U.In.yaw_rate_ref_rads     = s_rte_in.yaw_rate_ref_rads;
    ASW_BalCtrl_U.In.enable_cmd            = s_rte_in.enable_cmd;
    ASW_BalCtrl_U.In.theta_zero_offset_rad = s_rte_in.theta_zero_offset_rad;

    ASW_BalCtrl_step();

    s_rte_out.duty_l          = ASW_BalCtrl_Y.Out.duty_l;
    s_rte_out.duty_r          = ASW_BalCtrl_Y.Out.duty_r;
    s_rte_out.motor_enable    = ASW_BalCtrl_Y.Out.motor_enable;
    s_rte_out.bal_state       = ASW_BalCtrl_Y.Out.bal_state;
    s_rte_out.dbg_theta_rad   = ASW_BalCtrl_Y.Out.dbg_theta_rad;
    s_rte_out.dbg_dtheta_rads = ASW_BalCtrl_Y.Out.dbg_dtheta_rads;
    s_rte_out.dbg_x_m         = ASW_BalCtrl_Y.Out.dbg_x_m;
    s_rte_out.dbg_dx_mps      = ASW_BalCtrl_Y.Out.dbg_dx_mps;
    s_rte_out.dbg_ex_m        = ASW_BalCtrl_Y.Out.dbg_ex_m;
    s_rte_out.dbg_yaw_rad     = ASW_BalCtrl_Y.Out.dbg_yaw_rad;
    s_rte_out.dbg_u_bal_duty  = ASW_BalCtrl_Y.Out.dbg_u_bal_duty;
    s_rte_out.dbg_u_yaw_duty  = ASW_BalCtrl_Y.Out.dbg_u_yaw_duty;
}

void Rte_Read_BalCtrl_Out(Rte_BalCtrl_Out_t *out)
{
    if (out == 0) {
        return;
    }
    *out = s_rte_out;
}

void Rte_Read_BalCtrl_Out_Safe(Rte_BalCtrl_Out_t *out)
{
    uint32_t primask;
    if (out == 0) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *out = s_rte_out;
    if (primask == 0U) {
        __enable_irq();
    }
}

void Rte_Get_BalCtrl_Cal(Rte_BalCtrl_Cal_t *cal)
{
    uint32_t primask;
    if (cal == 0) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    cal->k_lqr[0]        = ASW_BalCtrl_P.P_K_Lqr[0];
    cal->k_lqr[1]        = ASW_BalCtrl_P.P_K_Lqr[1];
    cal->k_lqr[2]        = ASW_BalCtrl_P.P_K_Lqr[2];
    cal->k_lqr[3]        = ASW_BalCtrl_P.P_K_Lqr[3];
    cal->theta_zero_rad  = ASW_BalCtrl_P.P_ThetaZeroRad;
    cal->duty_max        = ASW_BalCtrl_P.P_DutyMax;
    cal->deadzone_duty   = ASW_BalCtrl_P.P_DeadzoneDuty;
    cal->kp_yaw          = ASW_BalCtrl_P.P_KpYaw;
    cal->kd_yaw          = ASW_BalCtrl_P.P_KdYaw;
    cal->vref_accel_max  = ASW_BalCtrl_P.P_VrefAccelMax;
    cal->edx_max_mps     = ASW_BalCtrl_P.P_EdxMaxMps;
    cal->test_pitch_only = ASW_BalCtrl_P.P_TestPitchOnly;
    if (primask == 0U) {
        __enable_irq();
    }
}

void Rte_Set_BalCtrl_Cal(const Rte_BalCtrl_Cal_t *cal)
{
    uint32_t primask;
    if (cal == 0) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    ASW_BalCtrl_P.P_K_Lqr[0]      = cal->k_lqr[0];
    ASW_BalCtrl_P.P_K_Lqr[1]      = cal->k_lqr[1];
    ASW_BalCtrl_P.P_K_Lqr[2]      = cal->k_lqr[2];
    ASW_BalCtrl_P.P_K_Lqr[3]      = cal->k_lqr[3];
    ASW_BalCtrl_P.P_ThetaZeroRad  = cal->theta_zero_rad;
    ASW_BalCtrl_P.P_DutyMax       = cal->duty_max;
    ASW_BalCtrl_P.P_DeadzoneDuty  = cal->deadzone_duty;
    ASW_BalCtrl_P.P_KpYaw         = cal->kp_yaw;
    ASW_BalCtrl_P.P_KdYaw         = cal->kd_yaw;
    ASW_BalCtrl_P.P_VrefAccelMax  = cal->vref_accel_max;
    ASW_BalCtrl_P.P_EdxMaxMps     = cal->edx_max_mps;
    ASW_BalCtrl_P.P_TestPitchOnly = cal->test_pitch_only;
    if (primask == 0U) {
        __enable_irq();
    }
}

void Rte_Set_TestPitchOnly(uint8_t enable)
{
    ASW_BalCtrl_P.P_TestPitchOnly = (enable != 0U) ? 1U : 0U;
}

uint8_t Rte_Get_TestPitchOnly(void)
{
    return ASW_BalCtrl_P.P_TestPitchOnly;
}
