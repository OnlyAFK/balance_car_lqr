%% step1_design_lqr_to_sldd.m
% 离线物理建模 + 200Hz 精确离散 LQR 增益计算 + 参数拉偏鲁棒性验算
% 并直接将全部 Bus 类型与标定量写入 mbd/dd/BalCtrl_DD.sldd
% 注意：本脚本仅用于离线设计/调参，模型代码生成阶段完全不依赖任何 .m 脚本！

clear; clc;

script_dir = fileparts(mfilename('fullpath'));
mbd_dir    = fileparts(script_dir);
dd_path    = fullfile(mbd_dir, 'dd', 'BalCtrl_DD.sldd');

%% 1. 实物物理参数（江协 STM32F103 平衡车，2S 18650，TB6612 + 6V620RPM 编码电机）
phys.g          = 9.81;              % 重力加速度 [m/s^2]
phys.Ts         = 0.005;             % 控制周期 200 Hz [s]

% 机械参数（已实测 R, H, W, 粗测 l；质量与惯量按拆机件估算，后续做大范围拉偏验证）
phys.R          = 0.0563 / 2;        % 轮子半径 [m] (实测外径 56.3 mm)
phys.m_w        = 0.080;             % 双轮合计质量 [kg] (含橡胶胎与黄铜联轴器)
phys.I_w        = 0.55 * phys.m_w * phys.R^2;  % 双轮合计惯量 [kg*m^2]
phys.m_b        = 0.450;             % 车身质量 [kg] (电机+2S电池+亚克力+PCB)
phys.l          = 0.022;             % 轮轴到车身质心高度 [m] (粗测 ~22 mm)
phys.H          = 0.130;             % 车身高度 [m]
phys.W          = 0.06173;           % 车身前后厚度 [m]
phys.I_b        = 0.00090;           % 车身绕质心转动惯量 [kg*m^2] (~1/12*m_b*(H^2+W^2)*1.15)

% 电机与驱动参数（6V 620RPM 减速电机 + TB6612FNG，2S 18650 供电）
phys.N_gear     = 2783 / 300;        % 实测减速比 = 9.276667
phys.CPR_wheel  = 44 * phys.N_gear;  % 轮子转一圈编码器总计数 = 408.1733
phys.V_bus      = 7.8;               % 2S 18650 标称中位电压 [V] (满电 8.4V, 低电 6.8V)
phys.omega_nl6V = 620 * 2*pi / 60;   % 6V 空载输出轴角速度 [rad/s] = 64.926
phys.R_a        = 3.5;               % 单电机电枢内阻估测 [Ohm]
phys.R_on       = 0.5;               % TB6612FNG 上下管导通内阻 [Ohm]
phys.R_tot      = phys.R_a + phys.R_on;
phys.eta_gear   = 0.78;              % 三级金属齿轮箱效率
phys.Ke_out     = (6.0 - 0.12*phys.R_a) / phys.omega_nl6V; % 输出轴反电动势常数 [V/(rad/s)]
phys.Kt_out     = phys.eta_gear * phys.Ke_out;             % 输出轴有效转矩常数 [N*m/A]

%% 2. 构建精确轮式倒立摆状态空间模型（含轮子折算惯量、定子反作用力矩 -T、有刷反电动势）
% 正方向约定：
%   +x:     车轮向前滚动位移 [m]
%   +theta: 车身向前倾 [rad]
%   +T:     双轮合计向前滚的电机扭矩（定子作用在机身上为 -T）[N*m]
%   +d:     归一化平均 PWM 占空比 [-1, +1]（+d 驱动两轮向前滚）
% 状态向量 X = [x; dx; theta; dtheta]

[A_T, B_T, A_c, B_c, mech] = build_wheeled_pendulum_ss(phys);

fprintf('============================================================\n');
fprintf('  轮式倒立摆精确连续模型校验 (R=%.5fm, l=%.3fm, m_b=%.2fkg)\n', ...
    phys.R, phys.l, phys.m_b);
fprintf('============================================================\n');
fprintf('M_eq = %.5f kg, J_eq = %.6f kg*m^2, Delta = %.6e\n', mech.M_eq, mech.J_eq, mech.Delta);
fprintf('K_u  = %.4f N*m/duty, B_emf = %.5f N*m/(rad/s)\n', mech.K_u, mech.B_emf);
fprintf('开环不稳定极点(纯力矩): %.3f rad/s (%.2f Hz)\n', max(real(eig(A_T))), max(real(eig(A_T)))/(2*pi));
fprintf('开环不稳定极点(含反电势): %.3f rad/s (%.2f Hz)\n', max(real(eig(A_c))), max(real(eig(A_c)))/(2*pi));

%% 3. ZOH 精确离散化 (Ts = 0.005 s, 200 Hz) 与保守首飞离散 LQR 求解
sys_c = ss(A_c, B_c, eye(4), zeros(4,1));
sys_d = c2d(sys_c, phys.Ts, 'zoh');
Ad = sys_d.A;
Bd = sys_d.B;

% v3 抗延迟 + 强定点权重：提高 Q(1,1) 将 |k_x| 增至 ~0.78 以缩小静摩擦位置游动死区，同时保持 q4 极小
Q_lqr = diag([70.0, 24.0, 110.0, 0.002]);
R_lqr = 100.0;

[K_d, ~, poles_d] = dlqr(Ad, Bd, Q_lqr, R_lqr);

fprintf('\n--- 200 Hz 离散 LQR 增益（控制律 d_bal = -K_d * (X - X_ref)）---\n');
fprintf('k_x      = %+10.5f  [duty / m]\n',     K_d(1));
fprintf('k_dx     = %+10.5f  [duty / (m/s)]\n', K_d(2));
fprintf('k_theta  = %+10.5f  [duty / rad]  (约 %.2f %% PWM / deg)\n', K_d(3), -K_d(3)*pi/180*100);
fprintf('k_dtheta = %+10.5f  [duty / (rad/s)]\n', K_d(4));

% 强制校验 1：四个增益必须全部严格为负
assert(all(K_d < 0), '校验失败：在该正方向约定下 K_d 的四个增益必须全部为负！');
fprintf('[PASS] 校验1：K_d 四个增益全部严格为负（含 k_x < 0 非最小相位特性）。\n');

% 强制校验 2：离散闭环极点模长全部严格 < 1
pole_mag = abs(poles_d);
fprintf('离散闭环极点模长: [%.5f, %.5f, %.5f, %.5f] (max = %.5f)\n', ...
    pole_mag(1), pole_mag(2), pole_mag(3), pole_mag(4), max(pole_mag));
assert(all(pole_mag < 1.0), '校验失败：存在模长 >= 1 的不稳定闭环极点！');
fprintf('[PASS] 校验2：所有离散闭环极点严格位于单位圆内。\n');

% 等效纯力矩增益参考（供工程师直觉核对）
K_T_equiv = K_d * mech.K_u;
fprintf('等效双轮总力矩增益参考 K_T ≈ [%.4f, %.4f, %.4f, %.4f] N*m/state\n', K_T_equiv);

%% 4. 未知参数大范围拉偏 + 10ms 真实硬件延迟鲁棒性扫描（针对无法实测重量、电阻与粗测质心）
mb_grid   = [0.32, 0.45, 0.65];           % 车身质量 ±40%
l_grid    = [0.015, 0.022, 0.035, 0.050]; % 质心高 15~50 mm
Rtot_grid = [1.8, 4.0, 6.0];              % 回路总电阻 1.8~6.0 Ohm（覆盖电机更强/更弱 3 倍范围）
Vbus_grid = [6.8, 7.8, 8.4];              % 2S 18650 欠压到满电

max_rho_all = 0;
fail_cnt    = 0;
total_cnt   = 0;

for mb_i = mb_grid
    for l_i = l_grid
        for Rt_i = Rtot_grid
            for Vb_i = Vbus_grid
                total_cnt = total_cnt + 1;
                p_var       = phys;
                p_var.m_b   = mb_i;
                p_var.l     = l_i;
                p_var.I_b   = phys.I_b * (mb_i / phys.m_b);
                p_var.R_tot = Rt_i;
                p_var.V_bus = Vb_i;
                [~, ~, Ac_v, Bc_v] = build_wheeled_pendulum_ss(p_var);
                sd_v = c2d(ss(Ac_v, Bc_v, eye(4), zeros(4,1)), phys.Ts, 'zoh');
                % 串联 2 拍（10ms）延迟模型，并同时验算 1.0x 与 1.43x 死区过零斜率
                A_aug = [sd_v.A, sd_v.B, zeros(4,1); zeros(1,4), 0, 1; zeros(1,6)];
                B_aug = [zeros(4,1); 0; 1];
                rho1  = max(abs(eig(A_aug - B_aug * [K_d, 0, 0])));
                rho2  = max(abs(eig(A_aug - B_aug * [1.43 * K_d, 0, 0])));
                rho   = max(rho1, rho2);
                max_rho_all = max(max_rho_all, rho);
                if rho >= 1.0
                    fail_cnt = fail_cnt + 1;
                end
            end
        end
    end
end

fprintf('\n--- 参数不确定性 + 10ms 真实延迟拉偏扫描 (%d 组极端组合) ---\n', total_cnt);
fprintf('覆盖范围: m_b=[%.2f..%.2f]kg, l=[%.0f..%.0f]mm, R_tot=[%.1f..%.1f]Ohm, V_bus=[%.1f..%.1f]V\n', ...
    mb_grid(1), mb_grid(end), l_grid(1)*1e3, l_grid(end)*1e3, ...
    Rtot_grid(1), Rtot_grid(end), Vbus_grid(1), Vbus_grid(end));
fprintf('含 10ms 延迟最坏闭环谱半径 max|eig| = %.5f, 失稳组合数 = %d / %d\n', max_rho_all, fail_cnt, total_cnt);
assert(fail_cnt == 0, '存在含延迟拉偏失稳工况，请进一步调保守 Q/R 权重！');
fprintf('[PASS] 校验3：全部 %d 组含 10ms 硬件延迟的极端拉偏工况均严格稳定！\n', total_cnt);

%% 5. 写入 Simulink Data Dictionary: mbd/dd/BalCtrl_DD.sldd（100% 唯一真源）
if exist(dd_path, 'file')
    Simulink.data.dictionary.closeAll('-discard');
    delete(dd_path);
end
ddObj  = Simulink.data.dictionary.create(dd_path);
dSec   = getSection(ddObj, 'Design Data');

% --- 5.1 定义输入总线 BalCtrl_In_Bus ---
in_specs = {
    'pitch_rad',             'single'
    'pitch_rate_rads',       'single'
    'yaw_rate_rads',         'single'
    'enc_delta_l_rad',       'single'
    'enc_delta_r_rad',       'single'
    'v_ref_mps',             'single'
    'yaw_rate_ref_rads',     'single'
    'enable_cmd',            'uint8'
    'theta_zero_offset_rad', 'single'
};
inBus = Simulink.Bus;
inBus.Description = 'ASW_BalCtrl 200Hz input bus from RTE/BSW';
inElems(size(in_specs,1)) = Simulink.BusElement;
for i = 1:size(in_specs,1)
    inElems(i)            = Simulink.BusElement;
    inElems(i).Name       = in_specs{i,1};
    inElems(i).DataType   = in_specs{i,2};
    inElems(i).Dimensions = 1;
    inElems(i).Complexity = 'real';
end
inBus.Elements = inElems;
assignin(dSec, 'BalCtrl_In_Bus', inBus);

% --- 5.2 定义输出总线 BalCtrl_Out_Bus ---
out_specs = {
    'duty_l',         'single'
    'duty_r',         'single'
    'motor_enable',   'uint8'
    'bal_state',      'uint8'
    'dbg_theta_rad',  'single'
    'dbg_dtheta_rads','single'
    'dbg_x_m',        'single'
    'dbg_dx_mps',     'single'
    'dbg_ex_m',       'single'
    'dbg_yaw_rad',    'single'
    'dbg_u_bal_duty', 'single'
    'dbg_u_yaw_duty', 'single'
};
outBus = Simulink.Bus;
outBus.Description = 'ASW_BalCtrl 200Hz output & diagnostic bus to RTE/BSW';
outElems(size(out_specs,1)) = Simulink.BusElement;
for i = 1:size(out_specs,1)
    outElems(i)            = Simulink.BusElement;
    outElems(i).Name       = out_specs{i,1};
    outElems(i).DataType   = out_specs{i,2};
    outElems(i).Dimensions = 1;
    outElems(i).Complexity = 'real';
end
outBus.Elements = outElems;
assignin(dSec, 'BalCtrl_Out_Bus', outBus);

% --- 5.3 定义全部标定量 Simulink.Parameter（全单精度 single / uint8，零 double）---
add_param(dSec, 'P_Ts',            single(phys.Ts),            'single', 'Discrete control step [s] (200Hz)');
add_param(dSec, 'P_R_Wheel',       single(phys.R),             'single', 'Wheel radius [m] (56.3mm/2)');
add_param(dSec, 'P_K_Lqr',         single(K_d(:).'),           'single', 'Discrete LQR gain [k_x, k_dx, k_theta, k_dtheta], all negative');
add_param(dSec, 'P_ThetaZeroRad',  single(0.0),                'single', 'Nominal mechanical pitch zero bias [rad]');
add_param(dSec, 'P_ExMaxM',        single(0.25),               'single', 'Position error anti-windup clamp [m]');
add_param(dSec, 'P_EyawMaxRad',    single(0.50),               'single', 'Yaw angle error anti-windup clamp [rad]');
add_param(dSec, 'P_StartAngleRad', single(deg2rad(10.0)),      'single', 'Soft-start max tilt threshold [rad] (10 deg)');
add_param(dSec, 'P_FallAngleRad',  single(deg2rad(38.0)),      'single', 'Fall cutoff tilt threshold [rad] (38 deg)');
add_param(dSec, 'P_KpYaw',         single(0.18),               'single', 'Yaw heading P gain [duty/rad]');
add_param(dSec, 'P_KdYaw',         single(0.06),               'single', 'Yaw rate D damping gain [duty/(rad/s)]');
add_param(dSec, 'P_YawDutyMax',    single(0.25),               'single', 'Yaw differential duty saturation (reserves pitch margin)');
add_param(dSec, 'P_DutyMax',       single(0.65),               'single', 'Single-wheel max safe duty clamp (initial conservative 65%)');
add_param(dSec, 'P_DeadzoneDuty',  single(0.015),              'single', '温和死区补偿(1.5%)，配合0.035宽过渡带最大斜率仅1.43倍');
add_param(dSec, 'P_DeadzoneBand',  single(0.035),              'single', '宽过渡带(0.035)防止过零高频抖动');
add_param(dSec, 'P_VrefAccelMax',  single(0.45),               'single', '遥控前进速度最大加速度斜坡 [m/s^2]');
add_param(dSec, 'P_YawAccelMax',   single(3.0),                'single', '遥控转向角速度最大角加速度斜坡 [rad/s^2]');
add_param(dSec, 'P_EdxMaxMps',     single(0.20),               'single', '速度误差限幅 [m/s]，等价封顶加速最大前倾角防猛推栽倒');
add_param(dSec, 'P_TestPitchOnly', uint8(0),                   'uint8',  '1=zero k_x and k_dx for pitch-only first bringup');

% --- 5.4 离线物理模型参数（仅用于 MIL Plant 仿真，不进入 SWC 代码生成）---
assignin(dSec, 'MIL_Phys', phys);

saveChanges(ddObj);
close(ddObj);

fprintf('\n[DONE] 已生成唯一真源数据字典: %s\n', dd_path);

%% 局部辅助函数
function [A_T, B_T, A_c, B_c, mech] = build_wheeled_pendulum_ss(p)
    M_eq  = p.m_w + p.I_w / (p.R^2) + p.m_b;
    J_eq  = p.I_b + p.m_b * (p.l^2);
    Delta = M_eq * J_eq - (p.m_b * p.l)^2;

    A_T = [0, 1, 0, 0;
           0, 0, -(p.m_b * p.l)^2 * p.g / Delta, 0;
           0, 0, 0, 1;
           0, 0,  M_eq * p.m_b * p.g * p.l / Delta, 0];

    B_T = [0;
           (J_eq / p.R + p.m_b * p.l) / Delta;
           0;
          -(p.m_b * p.l / p.R + M_eq) / Delta];

    % 双轮并联有刷直流电机电压方程：T = K_u * d - B_emf * (dx/R - dtheta)
    K_u   = 2.0 * p.Kt_out * p.V_bus / p.R_tot;
    B_emf = 2.0 * p.Kt_out * p.Ke_out / p.R_tot;

    C_emf = [0, -B_emf / p.R, 0, +B_emf];
    A_c   = A_T + B_T * C_emf;
    B_c   = B_T * K_u;

    mech.M_eq  = M_eq;
    mech.J_eq  = J_eq;
    mech.Delta = Delta;
    mech.K_u   = K_u;
    mech.B_emf = B_emf;
end

function add_param(dSec, name, val, dtype, desc)
    p = Simulink.Parameter(val);
    p.DataType    = dtype;
    p.Description = desc;
    p.CoderInfo.StorageClass = 'Auto';  % 兼容纯 Simulink Coder (grt.tlc)，不依赖 Embedded Coder
    assignin(dSec, name, p);
end
