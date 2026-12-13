#ifndef RTE_BALCTRL_H
#define RTE_BALCTRL_H

#include <stdint.h>

#define RTE_BAL_STATE_IDLE       ((uint8_t)0U)
#define RTE_BAL_STATE_BALANCING  ((uint8_t)1U)
#define RTE_BAL_STATE_FALLEN     ((uint8_t)2U)

typedef struct {
    float   pitch_rad;
    float   pitch_rate_rads;
    float   yaw_rate_rads;
    float   enc_delta_l_rad;
    float   enc_delta_r_rad;
    float   v_ref_mps;
    float   yaw_rate_ref_rads;
    uint8_t enable_cmd;
    float   theta_zero_offset_rad;
} Rte_BalCtrl_In_t;

typedef struct {
    float   duty_l;
    float   duty_r;
    uint8_t motor_enable;
    uint8_t bal_state;
    float   dbg_theta_rad;
    float   dbg_dtheta_rads;
    float   dbg_x_m;
    float   dbg_dx_mps;
    float   dbg_ex_m;
    float   dbg_yaw_rad;
    float   dbg_u_bal_duty;
    float   dbg_u_yaw_duty;
} Rte_BalCtrl_Out_t;

typedef struct {
    float   k_lqr[4];
    float   theta_zero_rad;
    float   duty_max;
    float   deadzone_duty;
    float   kp_yaw;
    float   kd_yaw;
    float   vref_accel_max;
    float   edx_max_mps;
    uint8_t test_pitch_only;
} Rte_BalCtrl_Cal_t;

void Rte_BalCtrl_Init(void);
void Rte_Write_BalCtrl_In(const Rte_BalCtrl_In_t *in);
void Rte_BalCtrl_Step_5ms(void);
void Rte_Read_BalCtrl_Out(Rte_BalCtrl_Out_t *out);
void Rte_Read_BalCtrl_Out_Safe(Rte_BalCtrl_Out_t *out);

void Rte_Get_BalCtrl_Cal(Rte_BalCtrl_Cal_t *cal);
void Rte_Set_BalCtrl_Cal(const Rte_BalCtrl_Cal_t *cal);
void Rte_Set_TestPitchOnly(uint8_t enable);
uint8_t Rte_Get_TestPitchOnly(void);

#endif
