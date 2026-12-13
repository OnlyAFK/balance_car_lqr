#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "NRF24L01.h"
#include "Rte_BalCtrl.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

/* ==================== BSW 极性与比例宏（SOP 第 1~2 步核对） ==================== */
#define IMU_PITCH_SIGN       (+1.0f)   /* 车身前倾时 pitch/dtheta 必须为正 */
#define IMU_YAW_SIGN         (+1.0f)   /* 俯视逆时针左转时 yaw_rate 必须为正 */
#define ENC_DIR_L            (+1.0f)   /* 左轮向前滚时 enc_delta_l 必须为正 */
#define ENC_DIR_R            (+1.0f)   /* 右轮向前滚时 enc_delta_r 必须为正 */
#define MOTOR_DIR_L          (+1.0f)   /* duty_l > 0 时左轮必须朝车头前进方向转 */
#define MOTOR_DIR_R          (+1.0f)   /* duty_r > 0 时右轮必须朝车头前进方向转 */

#define CTRL_TS_S            (0.005f)  /* 200 Hz */
#define COMP_ALPHA           (0.005f)  /* 互补滤波时间常数 tau ≈ 1.0 s，抗加速干扰 */
#define RAD_TO_DEG           (57.2957795f)
#define DEG_TO_RAD           (0.0174532925f)
#define RF_TIMEOUT_MS        (500U)
#define REMOTE_V_MAX_MPS     (0.30f)
#define REMOTE_YAW_MAX_RADS  (1.60f)

/* ==================== BSW 运行期状态（中断与主循环共享） ==================== */
static volatile uint8_t  g_enable_cmd         = 0U;
static volatile float    g_v_ref_mps          = 0.0f;
static volatile float    g_yaw_rate_ref_rads  = 0.0f;
static volatile float    g_theta_zero_off_rad = 0.0f;
static volatile float    g_openloop_test_l    = 0.0f;
static volatile float    g_openloop_test_r    = 0.0f;

static volatile uint16_t g_rf_idle_ms         = RF_TIMEOUT_MS;
static volatile uint8_t  g_vofa_tick          = 0U;
static volatile uint8_t  g_timer_err_flag     = 0U;
static volatile uint16_t g_isr_time_us        = 0U;

static float s_gy_bias   = 0.0f;
static float s_gz_bias   = 0.0f;
static float s_pitch_rad = 0.0f;

static void BSW_CalibIMU_OnBoot(void)
{
	int16_t ax, ay, az, gx, gy, gz;
	float sum_gy = 0.0f, sum_gz = 0.0f;
	float sum_ax = 0.0f, sum_az = 0.0f;
	uint16_t i;

	OLED_Clear();
	OLED_Printf(0, 16, OLED_8X16, "Calib IMU...");
	OLED_Printf(0, 36, OLED_6X8,  "Keep robot still!");
	OLED_Update();

	Delay_ms(200);
	for (i = 0U; i < 100U; i++) {
		MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);
		sum_gy += (float)gy;
		sum_gz += (float)gz;
		sum_ax += (float)ax;
		sum_az += (float)az;
		Delay_ms(5);
	}

	s_gy_bias   = sum_gy * 0.01f;
	s_gz_bias   = sum_gz * 0.01f;
	s_pitch_rad = IMU_PITCH_SIGN * (-atan2f(sum_ax, sum_az));
}

static void BSW_ToggleEnable(void)
{
	if (g_enable_cmd == 0U) {
		g_openloop_test_l = 0.0f;
		g_openloop_test_r = 0.0f;
		g_enable_cmd = 1U;
	} else {
		g_enable_cmd = 0U;
	}
}

static void BSW_HandleKeys(void)
{
	uint8_t key = Key_GetNum();
	if (key == 1U) {
		BSW_ToggleEnable();
	} else if (key == 2U) {
		Rte_Set_TestPitchOnly(Rte_Get_TestPitchOnly() ? 0U : 1U);
	} else if (key == 3U) {
		g_theta_zero_off_rad += 0.2f * DEG_TO_RAD;
	} else if (key == 4U) {
		g_theta_zero_off_rad -= 0.2f * DEG_TO_RAD;
	}
}

static void BSW_HandleNRF24L01(const Rte_BalCtrl_Out_t *out)
{
	if (NRF24L01_Receive() != 1U) {
		return;
	}

	uint8_t mode = NRF24L01_RxPacket[0];
	if (mode == 0x00U || mode == 0x01U) {
		int8_t  lv   = (int8_t)NRF24L01_RxPacket[2];
		int8_t  rh   = (int8_t)NRF24L01_RxPacket[3];
		uint8_t key0 = NRF24L01_RxPacket[5];

		g_rf_idle_ms        = 0U;
		g_v_ref_mps         = ((float)lv * 0.01f) * REMOTE_V_MAX_MPS;
		g_yaw_rate_ref_rads = -((float)rh * 0.01f) * REMOTE_YAW_MAX_RADS;

		/* 兼容原厂出厂遥控器 (00-遥控器测试程序) 按键位掩码协议 */
		if ((key0 & 0x04U) != 0U) {
			BSW_ToggleEnable();
		}
		if ((key0 & 0x01U) != 0U) {
			g_theta_zero_off_rad += 0.2f * DEG_TO_RAD;
		}
		if ((key0 & 0x02U) != 0U) {
			g_theta_zero_off_rad -= 0.2f * DEG_TO_RAD;
		}
		if ((key0 & 0x08U) != 0U) {
			Rte_Set_TestPitchOnly(Rte_Get_TestPitchOnly() ? 0U : 1U);
		}

		if (mode == 0x01U) {
			NRF24L01_TxPacket[0] = 0x00U;
			NRF24L01_TxPacket[1] = out->bal_state;
			NRF24L01_TxPacket[2] = (uint8_t)(int8_t)(out->duty_l * 100.0f);
			NRF24L01_TxPacket[3] = (uint8_t)(int8_t)(out->duty_r * 100.0f);
			*(float *)&NRF24L01_TxPacket[4]  = out->dbg_theta_rad * RAD_TO_DEG;
			*(float *)&NRF24L01_TxPacket[8]  = out->dbg_x_m;
			*(float *)&NRF24L01_TxPacket[12] = out->dbg_dx_mps;
			NRF24L01_Send();
		}
	}
}

static void BSW_HandleBluetooth(void)
{
	if (BlueSerial_RxFlag != 1U) {
		return;
	}

	char *tag = strtok(BlueSerial_RxPacket, ",");
	if (tag != 0) {
		if (strcmp(tag, "slider") == 0) {
			char *name = strtok(NULL, ",");
			char *val  = strtok(NULL, ",");
			if (name != 0 && val != 0) {
				float fval = (float)atof(val);
				Rte_BalCtrl_Cal_t cal;
				Rte_Get_BalCtrl_Cal(&cal);

				if (strcmp(name, "ThetaZero") == 0) {
					g_theta_zero_off_rad = fval * DEG_TO_RAD;
				} else if (strcmp(name, "Kx") == 0) {
					cal.k_lqr[0] = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "Kdx") == 0) {
					cal.k_lqr[1] = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "Kth") == 0) {
					cal.k_lqr[2] = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "Kdth") == 0) {
					cal.k_lqr[3] = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "DutyMax") == 0) {
					if (fval < 0.0f) { fval = 0.0f; }
					if (fval > 0.95f) { fval = 0.95f; }
					cal.duty_max = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "Deadzone") == 0) {
					if (fval < 0.0f) { fval = 0.0f; }
					if (fval > 0.10f) { fval = 0.10f; }
					cal.deadzone_duty = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "KpYaw") == 0) {
					cal.kp_yaw = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "KdYaw") == 0) {
					cal.kd_yaw = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "VrefAcc") == 0) {
					if (fval < 0.1f) { fval = 0.1f; }
					if (fval > 2.0f) { fval = 2.0f; }
					cal.vref_accel_max = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "EdxMax") == 0) {
					if (fval < 0.05f) { fval = 0.05f; }
					if (fval > 0.60f) { fval = 0.60f; }
					cal.edx_max_mps = fval;
					Rte_Set_BalCtrl_Cal(&cal);
				} else if (strcmp(name, "PitchOnly") == 0) {
					Rte_Set_TestPitchOnly(fval > 0.5f ? 1U : 0U);
				} else if (strcmp(name, "TestL") == 0 && g_enable_cmd == 0U) {
					if (fval > 0.25f) { fval = 0.25f; }
					if (fval < -0.25f) { fval = -0.25f; }
					g_openloop_test_l = fval;
				} else if (strcmp(name, "TestR") == 0 && g_enable_cmd == 0U) {
					if (fval > 0.25f) { fval = 0.25f; }
					if (fval < -0.25f) { fval = -0.25f; }
					g_openloop_test_r = fval;
				}
			}
		} else if (strcmp(tag, "joystick") == 0) {
			(void)strtok(NULL, ",");
			char *s_lv = strtok(NULL, ",");
			char *s_rh = strtok(NULL, ",");
			if (s_lv != 0 && s_rh != 0) {
				g_rf_idle_ms        = 0U;
				g_v_ref_mps         = ((float)atoi(s_lv) * 0.01f) * REMOTE_V_MAX_MPS;
				g_yaw_rate_ref_rads = -((float)atoi(s_rh) * 0.01f) * REMOTE_YAW_MAX_RADS;
			}
		} else if (strcmp(tag, "key") == 0) {
			char *name = strtok(NULL, ",");
			char *act  = strtok(NULL, ",");
			if (name != 0 && act != 0 && strcmp(act, "up") == 0) {
				if (strcmp(name, "1") == 0) {
					BSW_ToggleEnable();
				}
			}
		}
	}

	BlueSerial_RxFlag = 0U;
}

static void BSW_UpdateOLED(const Rte_BalCtrl_Out_t *out)
{
	const char *st_str = "IDLE";
	if (out->bal_state == RTE_BAL_STATE_BALANCING) {
		st_str = "BAL ";
	} else if (out->bal_state == RTE_BAL_STATE_FALLEN) {
		st_str = "FALL";
	}

	OLED_Clear();
	OLED_Printf(0,  0, OLED_6X8, "ST:%s  MD:%s", st_str, Rte_Get_TestPitchOnly() ? "PIT " : "FULL");
	OLED_Printf(0, 10, OLED_6X8, "th:%+06.2f d:%+06.1f",
		out->dbg_theta_rad * RAD_TO_DEG, out->dbg_dtheta_rads * RAD_TO_DEG);
	OLED_Printf(0, 20, OLED_6X8, "x :%+06.3f v:%+06.2f",
		out->dbg_x_m, out->dbg_dx_mps);
	OLED_Printf(0, 30, OLED_6X8, "ex:%+06.3f y:%+06.1f",
		out->dbg_ex_m, out->dbg_yaw_rad * RAD_TO_DEG);
	OLED_Printf(0, 40, OLED_6X8, "DL:%+04.0f%%  DR:%+04.0f%%",
		out->duty_l * 100.0f, out->duty_r * 100.0f);
	OLED_Printf(0, 52, OLED_6X8, "z0:%+05.1f ISR:%3du E:%1d",
		g_theta_zero_off_rad * RAD_TO_DEG, (unsigned int)g_isr_time_us, (int)g_timer_err_flag);
	OLED_Update();
}

int main(void)
{
	Rte_BalCtrl_Out_t out_snap;
	uint8_t oled_div = 0U;

	OLED_Init();
	MPU6050_Init();
	BlueSerial_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	NRF24L01_Init();

	Rte_BalCtrl_Init();
	BSW_CalibIMU_OnBoot();
	(void)Encoder_Get(1);
	(void)Encoder_Get(2);

	Timer_Init();

	while (1) {
		Rte_Read_BalCtrl_Out_Safe(&out_snap);

		if (out_snap.motor_enable != 0U) {
			LED_ON();
		} else {
			LED_OFF();
		}

		BSW_HandleKeys();
		BSW_HandleNRF24L01(&out_snap);
		BSW_HandleBluetooth();

		/* VOFA+ FireWater 实时波形上报 (~50 Hz @ 115200 bps) */
		if (g_vofa_tick != 0U) {
			g_vofa_tick = 0U;
			Serial_Printf("%.3f,%.2f,%.4f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%u\n",
				out_snap.dbg_theta_rad * RAD_TO_DEG,
				out_snap.dbg_dtheta_rads * RAD_TO_DEG,
				out_snap.dbg_x_m,
				out_snap.dbg_dx_mps,
				out_snap.dbg_ex_m,
				out_snap.dbg_u_bal_duty,
				out_snap.dbg_u_yaw_duty,
				out_snap.duty_l,
				out_snap.duty_r,
				(unsigned int)out_snap.bal_state);

			oled_div++;
			if (oled_div >= 5U) {
				oled_div = 0U;
				BSW_UpdateOLED(&out_snap);
			}
		}
	}
}

void TIM1_UP_IRQHandler(void)
{
	static uint8_t s_ctrl_div = 0U;
	static uint8_t s_vofa_div = 0U;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET) {
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		Key_Tick();

		if (g_rf_idle_ms < RF_TIMEOUT_MS) {
			g_rf_idle_ms++;
		} else {
			g_v_ref_mps         = 0.0f;
			g_yaw_rate_ref_rads = 0.0f;
		}

		s_vofa_div++;
		if (s_vofa_div >= 20U) {
			s_vofa_div  = 0U;
			g_vofa_tick = 1U;
		}

		s_ctrl_div++;
		if (s_ctrl_div >= 5U) {
			int16_t ax, ay, az, gx, gy, gz;
			int16_t cnt_l, cnt_r;
			float pitch_acc, pitch_rate, yaw_rate;
			Rte_BalCtrl_In_t  in;
			Rte_BalCtrl_Out_t out;

			s_ctrl_div = 0U;

			MPU6050_GetData(&ax, &ay, &az, &gx, &gy, &gz);
			cnt_l = Encoder_Get(1);
			cnt_r = Encoder_Get(2);

			pitch_acc  = IMU_PITCH_SIGN * (-atan2f((float)ax, (float)az));
			pitch_rate = IMU_PITCH_SIGN * ((float)gy - s_gy_bias) * MPU6050_GYRO_RADS_PER_LSB;
			yaw_rate   = IMU_YAW_SIGN   * ((float)gz - s_gz_bias) * MPU6050_GYRO_RADS_PER_LSB;

			s_pitch_rad = (1.0f - COMP_ALPHA) * (s_pitch_rad + pitch_rate * CTRL_TS_S)
			            + COMP_ALPHA * pitch_acc;

			in.pitch_rad             = s_pitch_rad;
			in.pitch_rate_rads       = pitch_rate;
			in.yaw_rate_rads         = yaw_rate;
			in.enc_delta_l_rad       = ENC_DIR_L * (float)cnt_l * ENCODER_RAD_PER_CNT;
			in.enc_delta_r_rad       = ENC_DIR_R * (float)cnt_r * ENCODER_RAD_PER_CNT;
			in.v_ref_mps             = g_v_ref_mps;
			in.yaw_rate_ref_rads     = g_yaw_rate_ref_rads;
			in.enable_cmd            = g_enable_cmd;
			in.theta_zero_offset_rad = g_theta_zero_off_rad;

			Rte_Write_BalCtrl_In(&in);
			Rte_BalCtrl_Step_5ms();
			Rte_Read_BalCtrl_Out(&out);

			if (out.motor_enable != 0U) {
				Motor_SetDuty(1, MOTOR_DIR_L * out.duty_l);
				Motor_SetDuty(2, MOTOR_DIR_R * out.duty_r);
			} else if (g_enable_cmd == 0U &&
			           (g_openloop_test_l != 0.0f || g_openloop_test_r != 0.0f)) {
				Motor_SetDuty(1, MOTOR_DIR_L * g_openloop_test_l);
				Motor_SetDuty(2, MOTOR_DIR_R * g_openloop_test_r);
			} else {
				Motor_SetDuty(1, 0.0f);
				Motor_SetDuty(2, 0.0f);
			}

			g_isr_time_us = TIM_GetCounter(TIM1);
			if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET) {
				g_timer_err_flag = 1U;
				TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
			}
		}
	}
}
