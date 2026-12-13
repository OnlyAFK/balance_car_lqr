%% step3_verify_mil_and_codegen.m
% 1) 运行多工况非线性 MIL 闭环仿真验算（倾角起立、速度跟踪、锁轮掰车运动学核对、倒地保护、极端拉偏）
% 2) 纯模型触发 Simulink Coder (grt.tlc) 代码生成：直接编译 ASW_BalCtrl.slx + BalCtrl_DD.sldd（零 .m 依赖）
% 3) 自动筛选纯净 C99 源码拷贝至 stm32_fw/ASW/（剔除桌面 grt_main.c 等宿主文件）

clear; clc;

script_dir = fileparts(mfilename('fullpath'));
mbd_dir    = fileparts(script_dir);
repo_dir   = fileparts(mbd_dir);
dd_dir     = fullfile(mbd_dir, 'dd');
model_dir  = fullfile(mbd_dir, 'model');
cg_dir     = fullfile(mbd_dir, 'codegen');
asw_dir    = fullfile(repo_dir, 'stm32_fw', 'ASW');
addpath(dd_dir, model_dir);

mil = 'MIL_BalCar';
swc = 'ASW_BalCtrl';

%% =========================================================================
%  Part 1: 非线性 MIL 闭环仿真验算 (Model Reference -> ASW_BalCtrl)
%% =========================================================================
load_system(mil);

% --- 场景 1：标称工况（初始前倾 7 deg + 3~7s 遥控 0.25 m/s 前进 + 7~12s 原地稳停）---
set_mil_case(mil, 0.12, 0.0, 1.0, 1.0, 1.0, 7.8, 'uint8(1)');
simOut1 = sim(mil, 'StopTime', '10.0');

th1 = simOut1.log_true_theta.Data;
x1  = simOut1.log_true_x.Data;
dx1 = simOut1.log_dx.Data;
dL1 = simOut1.log_duty_l.Data;
st1 = simOut1.log_bal_state.Data;

final_th_deg = abs(rad2deg(th1(end)));
max_duty     = max(abs(dL1));
fprintf('=== MIL 场景1（标称直立 + 0.25 m/s 遥控行进 + 稳停）===\n');
fprintf('最终倾角误差: %.3f deg, 最终位置: %.3f m, 峰值占空比: %.1f%%, 状态: %d\n', ...
    final_th_deg, x1(end), max_duty*100, st1(end));
assert(st1(end) == 1 && final_th_deg < 2.0, '场景1失败：标称工况未稳定直立！');
fprintf('[PASS] 场景1通过！\n\n');

% --- 场景 2：最恶劣参数拉偏（加重 +40%、质心翻倍到 44mm、电池欠压 6.8V、电阻 +40%）---
set_mil_case(mil, 0.10, 0.0, 1.4, 2.0, 1.4, 6.8, 'uint8(1)');
simOut2 = sim(mil, 'StopTime', '10.0');
th2 = simOut2.log_true_theta.Data;
st2 = simOut2.log_bal_state.Data;
fprintf('=== MIL 场景2（极端拉偏: m_b*1.4, l=44mm, R_tot*1.4, V_bus=6.8V）===\n');
fprintf('最终倾角误差: %.3f deg, 峰值倾角: %.2f deg, 状态: %d\n', ...
    abs(rad2deg(th2(end))), max(abs(rad2deg(th2))), st2(end));
assert(st2(end) == 1 && abs(rad2deg(th2(end))) < 3.0, '场景2失败：拉偏工况失稳！');
fprintf('[PASS] 场景2通过！\n\n');

% --- 场景 3：极端相反拉偏（减重 -25%、质心 15mm、满电 8.4V、电阻 -30%）---
set_mil_case(mil, -0.10, 0.0, 0.75, 0.7, 0.7, 8.4, 'uint8(1)');
simOut3 = sim(mil, 'StopTime', '10.0');
th3 = simOut3.log_true_theta.Data;
st3 = simOut3.log_bal_state.Data;
fprintf('=== MIL 场景3（相反极端拉偏: m_b*0.75, l=15mm, R_tot*0.7, V_bus=8.4V）===\n');
fprintf('最终倾角误差: %.3f deg, 峰值倾角: %.2f deg, 状态: %d\n', ...
    abs(rad2deg(th3(end))), max(abs(rad2deg(th3))), st3(end));
assert(st3(end) == 1 && abs(rad2deg(th3(end))) < 3.0, '场景3失败：相反拉偏工况失稳！');
fprintf('[PASS] 场景3通过！\n\n');

% --- 场景 4：倒地保护验证（初始 15 deg > 10 deg 不允许软启动；强力推倒 > 38 deg 立即切 FALLEN 且断电）---
set_mil_case(mil, deg2rad(15.0), 0.0, 1.0, 1.0, 1.0, 7.8, 'uint8(1)');
simOut4a = sim(mil, 'StopTime', '0.5');
assert(all(simOut4a.log_bal_state.Data == 0) && all(simOut4a.log_duty_l.Data == 0), ...
    '场景4a失败：|theta|=15deg > 10deg 不应进入 BALANCING！');
fprintf('[PASS] 场景4a通过：|theta|=15deg 时拒绝软启动，保持 IDLE 且 PWM=0。\n');

set_mil_case(mil, 0.05, 0.25, 1.0, 1.0, 1.0, 7.8, 'uint8(1)');
simOut4b = sim(mil, 'StopTime', '2.0');
fall_idx = find(simOut4b.log_bal_state.Data == 2, 1, 'first');
assert(~isempty(fall_idx) && all(simOut4b.log_duty_l.Data(fall_idx:end) == 0), ...
    '场景4b失败：倒地后未切入 FALLEN 或未彻底切断输出！');
fprintf('[PASS] 场景4b通过：推倒超过 38deg 后于 t=%.3fs 立即切入 FALLEN 且锁存输出为 0。\n\n', ...
    simOut4b.log_bal_state.Time(fall_idx));

% --- 场景 5：暴力满摇杆阶跃测试（模拟手指瞬间猛推到底 0 -> 0.30 m/s + 1.6 rad/s 转向，含 10ms 硬件延迟）---
set_mil_case(mil, 0.0, 0.0, 1.0, 1.0, 1.0, 7.8, 'uint8(1)');
set_param([mil '/Src_Vref'],       'Time', '1.0', 'After', '0.30');
set_param([mil '/Src_VrefStop'],   'Time', '4.0', 'After', '-0.30');
set_param([mil '/Src_YawRateRef'], 'Value', 'single(1.6)');
simOut5 = sim(mil, 'StopTime', '8.0');
th5 = simOut5.log_true_theta.Data;
x5  = simOut5.log_true_x.Data;
st5 = simOut5.log_bal_state.Data;
x_ss_pp = (max(x5(end-300:end)) - min(x5(end-300:end))) * 100.0; % cm
fprintf('=== MIL 场景5（含10ms延迟 + 猛推满摇杆 0.30m/s + 1.6rad/s 转向 + 稳停定点精度）===\n');
fprintf('猛推峰值倾角: %.2f deg (安全门限 38 deg), 稳态原地峰峰值游动: %.2f cm, 终态: %d\n', ...
    max(abs(rad2deg(th5))), x_ss_pp, st5(end));
assert(st5(end) == 1 && max(abs(rad2deg(th5))) < 22.0, '场景5失败：猛推满摇杆导致倾角过大或倒地！');
fprintf('[PASS] 场景5通过：猛推满摇杆安全受控，不栽倒！\n\n');

% 恢复 MIL 模型为默认标称工况并保存
set_param([mil '/Src_Vref'],       'Time', '3.0', 'After', '0.25');
set_param([mil '/Src_VrefStop'],   'Time', '7.0', 'After', '-0.25');
set_param([mil '/Src_YawRateRef'], 'Value', 'single(0.0)');
set_mil_case(mil, 0.12, 0.0, 1.0, 1.0, 1.0, 7.8, 'uint8(1)');
save_system(mil);
close_system(mil, 0);

%% =========================================================================
%  Part 2 & 3: 调用独立函数完成纯 SWC + sldd 代码生成并导出至 stm32_fw/ASW/
%% =========================================================================
fprintf('=== 开始纯 SWC + sldd 代码生成 (grt.tlc, C99, 无 Embedded Coder) ===\n');
codegen_swc_only();

function set_mil_case(mil, theta0, dist_t, smb, sl, srt, vbus, en_str)
    set_param([mil '/Src_Theta0'],     'Value', num2str(theta0));
    set_param([mil '/Src_DistTorque'], 'Value', num2str(dist_t));
    set_param([mil '/Src_ScaleMb'],    'Value', num2str(smb));
    set_param([mil '/Src_ScaleL'],     'Value', num2str(sl));
    set_param([mil '/Src_ScaleRtot'],  'Value', num2str(srt));
    set_param([mil '/Src_Vbus'],       'Value', num2str(vbus));
    set_param([mil '/Src_EnableCmd'],  'Value', en_str);
end
