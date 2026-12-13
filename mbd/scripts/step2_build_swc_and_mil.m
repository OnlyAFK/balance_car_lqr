%% step2_build_swc_and_mil.m
% 程序化构建：
%   1) mbd/model/ASW_BalCtrl.slx  — 100% 纯 SWC + Stateflow + BalCtrl_DD.sldd (纯 Simulink Coder grt.tlc)
%   2) mbd/model/MIL_BalCar.slx   — 非线性轮式倒立摆 + 有刷反电势/死区/408CPR量化 MIL 闭环验证模型
% 注意：运行一次本脚本生成 .slx 后，后续打开模型或生成代码完全不依赖本 .m 脚本！

clear; clc;

script_dir = fileparts(mfilename('fullpath'));
mbd_dir    = fileparts(script_dir);
dd_dir     = fullfile(mbd_dir, 'dd');
model_dir  = fullfile(mbd_dir, 'model');
addpath(dd_dir, model_dir);

dd_file = 'BalCtrl_DD.sldd';
assert(exist(fullfile(dd_dir, dd_file), 'file') == 2, ...
    '未找到 BalCtrl_DD.sldd，请先运行 step1_design_lqr_to_sldd.m');

%% =========================================================================
%  Part A: 构建纯应用层 SWC 模型 ASW_BalCtrl.slx
%% =========================================================================
swc = 'ASW_BalCtrl';
swc_path = fullfile(model_dir, [swc '.slx']);

if bdIsLoaded(swc), close_system(swc, 0); end
if exist(swc_path, 'file'), delete(swc_path); end

new_system(swc);
load_system('sflib');

% 1) 绑定唯一真源数据字典 BalCtrl_DD.sldd
set_param(swc, 'DataDictionary', dd_file);
set_param(swc, 'EnableAccessToBaseWorkspace', 'off'); % 严格禁止隐式依赖 Base Workspace！

% 2) 配置纯 Simulink Coder (grt.tlc) — 无 Embedded Coder，无硬件依赖，零 malloc，C99
set_param(swc, 'SolverType',                   'Fixed-step');
set_param(swc, 'Solver',                       'FixedStepDiscrete');
set_param(swc, 'FixedStep',                    '0.005');
set_param(swc, 'StopTime',                     '10.0');
set_param(swc, 'SystemTargetFile',             'grt.tlc');
set_param(swc, 'TargetLang',                   'C');
set_param(swc, 'TargetLangStandard',           'C99 (ISO)');
set_param(swc, 'GenCodeOnly',                  'on');
set_param(swc, 'MatFileLogging',               'off');
set_param(swc, 'GRTInterface',                 'off');
set_param(swc, 'CombineOutputUpdateFcns',      'on');
set_param(swc, 'GenerateAllocFcn',             'off');
set_param(swc, 'SupportNonFinite',             'off');
set_param(swc, 'DefaultParameterBehavior',     'Tunable'); % .sldd 参数全部生成到 ASW_BalCtrl_P
set_param(swc, 'ProdHWDeviceType',             'ARM Compatible->ARM Cortex-M');
set_param(swc, 'ProdEqTarget',                 'on');
set_param(swc, 'DefaultUnderspecifiedDataType','single');
set_param(swc, 'ExtMode',                      'off');
set_param(swc, 'GenerateReport',               'off');
set_param(swc, 'LaunchReport',                 'off');
set_param(swc, 'RTWVerbose',                   'off');
set_param(swc, 'StrictBusMsg',                 'ErrorLevel1');
set_param(swc, 'ModelReferenceNumInstancesAllowed', 'Single');

% 3) 顶层输入/输出端口（Bus）
add_block('simulink/Sources/In1', [swc '/In'], ...
    'Position', [40, 260, 70, 274], ...
    'OutDataTypeStr', 'Bus: BalCtrl_In_Bus', ...
    'BusOutputAsStruct', 'on');

add_block('simulink/Signal Routing/Bus Selector', [swc '/InBusSel'], ...
    'Position', [130, 120, 140, 420], ...
    'OutputSignals', ['pitch_rad,pitch_rate_rads,yaw_rate_rads,' ...
                      'enc_delta_l_rad,enc_delta_r_rad,v_ref_mps,' ...
                      'yaw_rate_ref_rads,enable_cmd,theta_zero_offset_rad']);
add_line(swc, 'In/1', 'InBusSel/1', 'autorouting', 'on');

add_block('simulink/Sinks/Out1', [swc '/Out'], ...
    'Position', [1260, 260, 1290, 274], ...
    'OutDataTypeStr', 'Bus: BalCtrl_Out_Bus');

%% --- Subsystem 1: 01_Input_Kinematics (相对编码器运动学还原 + 25ms同步滑窗测速) ---
ss1 = [swc '/01_Input_Kinematics'];
add_block('simulink/Ports & Subsystems/Subsystem', ss1, 'Position', [240, 120, 410, 320]);
delete_default_contents(ss1);

in1_names = {'pitch_rad','pitch_rate_rads','yaw_rate_rads','enc_delta_l_rad','enc_delta_r_rad','theta_zero_offset_rad'};
for i = 1:numel(in1_names)
    add_block('simulink/Sources/In1', [ss1 '/' in1_names{i}], 'Position', [30, 40+60*(i-1), 60, 54+60*(i-1)]);
end
out1_names = {'theta','dtheta','x','dx','yaw_rad'};
for i = 1:numel(out1_names)
    add_block('simulink/Sinks/Out1', [ss1 '/' out1_names{i}], 'Position', [820, 40+70*(i-1), 850, 54+70*(i-1)]);
end

% theta = pitch_rad - (P_ThetaZeroRad + theta_zero_offset_rad)
add_block('simulink/Sources/Constant', [ss1 '/C_ThetaZero'], ...
    'Value', 'P_ThetaZeroRad', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [120, 380, 200, 405]);
add_block('simulink/Math Operations/Add', [ss1 '/SumZero'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [240, 355, 270, 395]);
add_block('simulink/Math Operations/Add', [ss1 '/SubTheta'], ...
    'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [320, 40, 350, 80]);
add_line(ss1, 'theta_zero_offset_rad/1', 'SumZero/1', 'autorouting', 'on');
add_line(ss1, 'C_ThetaZero/1',           'SumZero/2', 'autorouting', 'on');
add_line(ss1, 'pitch_rad/1',             'SubTheta/1','autorouting', 'on');
add_line(ss1, 'SumZero/1',               'SubTheta/2','autorouting', 'on');
add_line(ss1, 'SubTheta/1',              'theta/1',   'autorouting', 'on');

% dtheta = pitch_rate_rads (严格直通原始陀螺仪，不做数值差分)
add_line(ss1, 'pitch_rate_rads/1', 'dtheta/1', 'autorouting', 'on');

% d_phi_enc = 0.5 * (enc_delta_l_rad + enc_delta_r_rad)
add_block('simulink/Math Operations/Add', [ss1 '/SumEnc'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [150, 220, 180, 260]);
add_block('simulink/Math Operations/Gain', [ss1 '/HalfEnc'], ...
    'Gain', 'single(0.5)', 'OutDataTypeStr', 'single', 'Position', [220, 225, 275, 255]);
add_line(ss1, 'enc_delta_l_rad/1', 'SumEnc/1',  'autorouting', 'on');
add_line(ss1, 'enc_delta_r_rad/1', 'SumEnc/2',  'autorouting', 'on');
add_line(ss1, 'SumEnc/1',          'HalfEnc/1', 'autorouting', 'on');

% 连续累加相对转角 phi_enc_acc[k] = phi_enc_acc[k-1] + d_phi_enc[k]
add_block('simulink/Math Operations/Add', [ss1 '/AccPhiEnc'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [350, 225, 380, 265]);
add_block('simulink/Discrete/Unit Delay', [ss1 '/UD_PhiEnc'], ...
    'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [350, 290, 385, 320]);
add_line(ss1, 'HalfEnc/1',    'AccPhiEnc/1', 'autorouting', 'on');
add_line(ss1, 'UD_PhiEnc/1',  'AccPhiEnc/2', 'autorouting', 'on');
add_line(ss1, 'AccPhiEnc/1',  'UD_PhiEnc/1', 'autorouting', 'on');

% 相对编码器运动学还原绝对滚转角: phi_abs = phi_enc_acc + theta; x = P_R_Wheel * phi_abs
add_block('simulink/Math Operations/Add', [ss1 '/SumPhiAbs'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [480, 180, 510, 220]);
add_block('simulink/Math Operations/Gain', [ss1 '/GainRx'], ...
    'Gain', 'P_R_Wheel', 'OutDataTypeStr', 'single', 'Position', [580, 185, 670, 215]);
add_line(ss1, 'AccPhiEnc/1', 'SumPhiAbs/1', 'autorouting', 'on');
add_line(ss1, 'SubTheta/1',  'SumPhiAbs/2', 'autorouting', 'on');
add_line(ss1, 'SumPhiAbs/1', 'GainRx/1',    'autorouting', 'on');
add_line(ss1, 'GainRx/1',    'x/1',         'autorouting', 'on');

% 同步 5 拍 (25ms) 滑窗平均:
%   vel_enc_ma5 = (sum_{i=0..4} d_phi_enc[k-i]) / (5 * P_Ts)
%   dtheta_ma5  = (sum_{i=0..4} dtheta[k-i]) / 5
%   dx = P_R_Wheel * (vel_enc_ma5 + dtheta_ma5)
build_ma5_sum(ss1, 'EncWin', 'HalfEnc/1',        340, 440);
build_ma5_sum(ss1, 'GyrWin', 'pitch_rate_rads/1',340, 540);

add_block('simulink/Sources/Constant', [ss1 '/C_Ts1'], ...
    'Value', 'P_Ts', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [450, 495, 510, 515]);
add_block('simulink/Math Operations/Gain', [ss1 '/GainFiveTs'], ...
    'Gain', 'single(5.0)', 'OutDataTypeStr', 'single', 'Position', [530, 492, 580, 518]);
add_block('simulink/Math Operations/Divide', [ss1 '/DivEncVel'], ...
    'Inputs', '*/', 'OutDataTypeStr', 'single', 'Position', [605, 445, 635, 485]);
add_line(ss1, 'C_Ts1/1',       'GainFiveTs/1', 'autorouting', 'on');
add_line(ss1, 'EncWin_Sum/1',  'DivEncVel/1',  'autorouting', 'on');
add_line(ss1, 'GainFiveTs/1',  'DivEncVel/2',  'autorouting', 'on');

add_block('simulink/Math Operations/Gain', [ss1 '/GainGyrAvg'], ...
    'Gain', 'single(0.2)', 'OutDataTypeStr', 'single', 'Position', [580, 545, 640, 575]);
add_line(ss1, 'GyrWin_Sum/1', 'GainGyrAvg/1', 'autorouting', 'on');

add_block('simulink/Math Operations/Add', [ss1 '/SumVelAbs'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [670, 465, 700, 505]);
add_block('simulink/Math Operations/Gain', [ss1 '/GainRdx'], ...
    'Gain', 'P_R_Wheel', 'OutDataTypeStr', 'single', 'Position', [725, 470, 795, 500]);
add_line(ss1, 'DivEncVel/1',  'SumVelAbs/1', 'autorouting', 'on');
add_line(ss1, 'GainGyrAvg/1', 'SumVelAbs/2', 'autorouting', 'on');
add_line(ss1, 'SumVelAbs/1',  'GainRdx/1',   'autorouting', 'on');
add_line(ss1, 'GainRdx/1',    'dx/1',        'autorouting', 'on');

% 偏航角连续积分 yaw_rad[k] = yaw_rad[k-1] + yaw_rate_rads * P_Ts
add_block('simulink/Sources/Constant', [ss1 '/C_TsYaw'], ...
    'Value', 'P_Ts', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [150, 145, 210, 165]);
add_block('simulink/Math Operations/Product', [ss1 '/ProdYaw'], ...
    'OutDataTypeStr', 'single', 'Position', [240, 125, 270, 160]);
add_block('simulink/Math Operations/Add', [ss1 '/AccYaw'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [320, 125, 350, 165]);
add_block('simulink/Discrete/Unit Delay', [ss1 '/UD_Yaw'], ...
    'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [320, 175, 355, 200]);
add_line(ss1, 'yaw_rate_rads/1', 'ProdYaw/1', 'autorouting', 'on');
add_line(ss1, 'C_TsYaw/1',       'ProdYaw/2', 'autorouting', 'on');
add_line(ss1, 'ProdYaw/1',       'AccYaw/1',  'autorouting', 'on');
add_line(ss1, 'UD_Yaw/1',        'AccYaw/2',  'autorouting', 'on');
add_line(ss1, 'AccYaw/1',        'UD_Yaw/1',  'autorouting', 'on');
add_line(ss1, 'AccYaw/1',        'yaw_rad/1', 'autorouting', 'on');

%% --- Subsystem 2: 02_Safety_FSM (Stateflow Chart: IDLE / BALANCING / FALLEN) ---
add_block('simulink/Math Operations/Abs', [swc '/AbsTheta'], ...
    'OutDataTypeStr', 'single', 'Position', [450, 355, 480, 385]);
add_block('sflib/Chart', [swc '/02_Safety_FSM'], 'Position', [520, 340, 670, 440]);

rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', [swc '/02_Safety_FSM']);
ch.ActionLanguage  = 'MATLAB';
ch.ChartUpdate     = 'INHERITED';

% Stateflow I/O & Data Dictionary 标定参数
sf_add_data(ch, 'enable_cmd',      'Input',     'uint8');
sf_add_data(ch, 'abs_theta',       'Input',     'single');
sf_add_data(ch, 'P_StartAngleRad', 'Parameter', 'single');
sf_add_data(ch, 'P_FallAngleRad',  'Parameter', 'single');
sf_add_data(ch, 'bal_state',       'Output',    'uint8');
sf_add_data(ch, 'motor_enable',    'Output',    'uint8');

% 三个安全状态
stIdle = Stateflow.State(ch);
stIdle.Name        = 'IDLE';
stIdle.Position    = [50, 80, 180, 90];
stIdle.LabelString = sprintf('IDLE\nentry:\nbal_state = uint8(0);\nmotor_enable = uint8(0);');

stBal = Stateflow.State(ch);
stBal.Name        = 'BALANCING';
stBal.Position    = [340, 80, 200, 90];
stBal.LabelString = sprintf('BALANCING\nentry:\nbal_state = uint8(1);\nmotor_enable = uint8(1);');

stFall = Stateflow.State(ch);
stFall.Name        = 'FALLEN';
stFall.Position    = [200, 260, 190, 90];
stFall.LabelString = sprintf('FALLEN\nentry:\nbal_state = uint8(2);\nmotor_enable = uint8(0);');

% 默认转移 -> IDLE
tDef = Stateflow.Transition(ch);
tDef.Destination        = stIdle;
tDef.DestinationOClock  = 0;
tDef.SourceEndpoint     = [140, 30];
tDef.MidPoint           = [140, 55];

% IDLE -> BALANCING (仅使能且 |theta| < 10 deg)
t1 = Stateflow.Transition(ch);
t1.Source            = stIdle;
t1.Destination       = stBal;
t1.SourceOClock      = 3;
t1.DestinationOClock = 9;
t1.LabelString       = '[(enable_cmd == uint8(1)) && (abs_theta < P_StartAngleRad)]';

% BALANCING -> FALLEN (|theta| > 38 deg，最高优先级)
t2 = Stateflow.Transition(ch);
t2.Source            = stBal;
t2.Destination       = stFall;
t2.SourceOClock      = 6;
t2.DestinationOClock = 3;
t2.LabelString       = '[abs_theta > P_FallAngleRad]';
t2.ExecutionOrder    = 1;

% BALANCING -> IDLE (主动失能)
t3 = Stateflow.Transition(ch);
t3.Source            = stBal;
t3.Destination       = stIdle;
t3.SourceOClock      = 9;
t3.DestinationOClock = 3;
t3.LabelString       = '[enable_cmd == uint8(0)]';
t3.ExecutionOrder    = 2;

% FALLEN -> IDLE (必须先失能复位，禁止倒地后自动反弹)
t4 = Stateflow.Transition(ch);
t4.Source            = stFall;
t4.Destination       = stIdle;
t4.SourceOClock      = 9;
t4.DestinationOClock = 6;
t4.LabelString       = '[enable_cmd == uint8(0)]';

%% --- Subsystem 3: 03_Ref_AntiWindup (加速度斜坡柔化 + 限幅反扣防积分饱和 + 软启动无扰对齐) ---
ss3 = [swc '/03_Ref_AntiWindup'];
add_block('simulink/Ports & Subsystems/Subsystem', ss3, 'Position', [520, 110, 700, 300]);
delete_default_contents(ss3);

in3_names = {'x','yaw_rad','v_ref_mps','yaw_rate_ref_rads','motor_enable'};
for i = 1:numel(in3_names)
    add_block('simulink/Sources/In1', [ss3 '/' in3_names{i}], 'Position', [30, 40+65*(i-1), 60, 54+65*(i-1)]);
end
add_block('simulink/Sinks/Out1', [ss3 '/e_x'],           'Position', [1060, 95,  1090, 109]);
add_block('simulink/Sinks/Out1', [ss3 '/e_yaw'],         'Position', [1060, 285, 1090, 299]);
add_block('simulink/Sinks/Out1', [ss3 '/v_ref_filt'],    'Position', [1060, 155, 1090, 169]);
add_block('simulink/Sinks/Out1', [ss3 '/yaw_rate_filt'], 'Position', [1060, 345, 1090, 359]);

% 遥控速度与转向角速度斜坡限幅（防猛推摇杆阶跃阶跃掀翻，失能时自动归零）
build_rate_limiter(ss3, 'RL_V', 'v_ref_mps/1',         'motor_enable/1', 'P_VrefAccelMax', 40);
build_rate_limiter(ss3, 'RL_Y', 'yaw_rate_ref_rads/1', 'motor_enable/1', 'P_YawAccelMax',  230);
add_line(ss3, 'RL_V_Out/1', 'v_ref_filt/1',    'autorouting', 'on');
add_line(ss3, 'RL_Y_Out/1', 'yaw_rate_filt/1', 'autorouting', 'on');

% X 通道防饱和跟踪器（基于斜坡柔化后的 v_ref_filt）
build_antiwindup_tracker(ss3, 'X', 'x/1', 'RL_V_Out/1', 'motor_enable/1', 'P_ExMaxM', 40);
add_line(ss3, 'X_ExOut/1', 'e_x/1', 'autorouting', 'on');

% Yaw 通道防饱和跟踪器（基于斜坡柔化后的 yaw_rate_filt）
build_antiwindup_tracker(ss3, 'Y', 'yaw_rad/1', 'RL_Y_Out/1', 'motor_enable/1', 'P_EyawMaxRad', 230);
add_line(ss3, 'Y_ExOut/1', 'e_yaw/1', 'autorouting', 'on');

%% --- Subsystem 4: 04_LQR_and_Yaw_Ctrl (离散 LQR + e_dx倾角保护限幅 + TEST_PITCH_ONLY + Yaw PD) ---
ss4 = [swc '/04_LQR_and_Yaw_Ctrl'];
add_block('simulink/Ports & Subsystems/Subsystem', ss4, 'Position', [760, 110, 940, 320]);
delete_default_contents(ss4);

in4_names = {'e_x','dx','v_ref_mps','theta','dtheta','e_yaw','yaw_rate_rads','yaw_rate_ref_rads'};
for i = 1:numel(in4_names)
    add_block('simulink/Sources/In1', [ss4 '/' in4_names{i}], 'Position', [30, 30+45*(i-1), 60, 44+45*(i-1)]);
end
add_block('simulink/Sinks/Out1', [ss4 '/u_bal'], 'Position', [820, 105, 850, 119]);
add_block('simulink/Sinks/Out1', [ss4 '/u_yaw'], 'Position', [820, 295, 850, 309]);

% e_dx = clamp(dx - v_ref_filt, -P_EdxMaxMps, +P_EdxMaxMps) —— 等价封顶加速最大前倾角，防猛推栽倒
add_block('simulink/Math Operations/Add', [ss4 '/SubDx'], ...
    'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [120, 75, 150, 115]);
add_block('simulink/Sources/Constant', [ss4 '/C_EdxMax'], ...
    'Value', 'P_EdxMaxMps', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [105, 140, 185, 160]);
add_block('simulink/Math Operations/Unary Minus', [ss4 '/NegEdxMax'], ...
    'Position', [190, 170, 220, 195]);
add_block('simulink/Discontinuities/Saturation Dynamic', [ss4 '/SatEdx'], ...
    'OutDataTypeStr', 'single', 'Position', [215, 85, 250, 125]);
add_line(ss4, 'dx/1',        'SubDx/1',     'autorouting', 'on');
add_line(ss4, 'v_ref_mps/1', 'SubDx/2',     'autorouting', 'on');
add_line(ss4, 'C_EdxMax/1',  'SatEdx/1',    'autorouting', 'on');
add_line(ss4, 'SubDx/1',     'SatEdx/2',    'autorouting', 'on');
add_line(ss4, 'C_EdxMax/1',  'NegEdxMax/1', 'autorouting', 'on');
add_line(ss4, 'NegEdxMax/1', 'SatEdx/3',    'autorouting', 'on');

% P_TestPitchOnly 调试开关：为 1 时屏蔽 e_x 和 e_dx
add_block('simulink/Sources/Constant', [ss4 '/C_PitchOnly'], ...
    'Value', 'P_TestPitchOnly', 'OutDataTypeStr', 'uint8', 'SampleTime', '0.005', 'Position', [130, 15, 220, 35]);
add_block('simulink/Sources/Constant', [ss4 '/C_ZeroS'], ...
    'Value', 'single(0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [240, 145, 290, 165]);

add_block('simulink/Signal Routing/Switch', [ss4 '/SwEx'], ...
    'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [310, 30, 345, 70]);
add_block('simulink/Signal Routing/Switch', [ss4 '/SwEdx'], ...
    'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [310, 85, 345, 125]);
add_line(ss4, 'C_ZeroS/1',     'SwEx/1',  'autorouting', 'on');
add_line(ss4, 'C_PitchOnly/1', 'SwEx/2',  'autorouting', 'on');
add_line(ss4, 'e_x/1',         'SwEx/3',  'autorouting', 'on');
add_line(ss4, 'C_ZeroS/1',     'SwEdx/1', 'autorouting', 'on');
add_line(ss4, 'C_PitchOnly/1', 'SwEdx/2', 'autorouting', 'on');
add_line(ss4, 'SatEdx/1',      'SwEdx/3', 'autorouting', 'on');

% 状态误差向量 [e_x; e_dx; theta; dtheta] -> Gain(P_K_Lqr) -> UnaryMinus -> u_bal
add_block('simulink/Signal Routing/Mux', [ss4 '/MuxState'], ...
    'Inputs', '4', 'Position', [365, 50, 375, 210]);
add_line(ss4, 'SwEx/1',   'MuxState/1', 'autorouting', 'on');
add_line(ss4, 'SwEdx/1',  'MuxState/2', 'autorouting', 'on');
add_line(ss4, 'theta/1',  'MuxState/3', 'autorouting', 'on');
add_line(ss4, 'dtheta/1', 'MuxState/4', 'autorouting', 'on');

add_block('simulink/Math Operations/Gain', [ss4 '/GainKLqr'], ...
    'Gain', 'P_K_Lqr', 'Multiplication', 'Matrix(K*u)', 'OutDataTypeStr', 'single', 'Position', [430, 110, 520, 150]);
add_block('simulink/Math Operations/Unary Minus', [ss4 '/NegBal'], ...
    'Position', [580, 115, 615, 145]);
add_line(ss4, 'MuxState/1', 'GainKLqr/1', 'autorouting', 'on');
add_line(ss4, 'GainKLqr/1', 'NegBal/1',   'autorouting', 'on');
add_line(ss4, 'NegBal/1',   'u_bal/1',    'autorouting', 'on');

% Yaw PD: u_yaw = clamp(-(P_KpYaw * e_yaw + P_KdYaw * (yaw_rate - yaw_rate_ref)), -P_YawDutyMax, +P_YawDutyMax)
add_block('simulink/Math Operations/Add', [ss4 '/SubYawRate'], ...
    'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [180, 305, 210, 345]);
add_line(ss4, 'yaw_rate_rads/1',     'SubYawRate/1', 'autorouting', 'on');
add_line(ss4, 'yaw_rate_ref_rads/1', 'SubYawRate/2', 'autorouting', 'on');

add_block('simulink/Math Operations/Gain', [ss4 '/GainKpYaw'], ...
    'Gain', 'P_KpYaw', 'OutDataTypeStr', 'single', 'Position', [260, 250, 340, 280]);
add_block('simulink/Math Operations/Gain', [ss4 '/GainKdYaw'], ...
    'Gain', 'P_KdYaw', 'OutDataTypeStr', 'single', 'Position', [260, 310, 340, 340]);
add_block('simulink/Math Operations/Add', [ss4 '/SumYawPD'], ...
    'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [390, 275, 420, 315]);
add_block('simulink/Math Operations/Unary Minus', [ss4 '/NegYaw'], ...
    'Position', [460, 280, 495, 310]);
add_line(ss4, 'e_yaw/1',      'GainKpYaw/1', 'autorouting', 'on');
add_line(ss4, 'SubYawRate/1', 'GainKdYaw/1', 'autorouting', 'on');
add_line(ss4, 'GainKpYaw/1',  'SumYawPD/1',  'autorouting', 'on');
add_line(ss4, 'GainKdYaw/1',  'SumYawPD/2',  'autorouting', 'on');
add_line(ss4, 'SumYawPD/1',   'NegYaw/1',    'autorouting', 'on');

add_block('simulink/Sources/Constant', [ss4 '/C_YawMax'], ...
    'Value', 'P_YawDutyMax', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [450, 235, 535, 255]);
add_block('simulink/Math Operations/Unary Minus', [ss4 '/NegYawMax'], ...
    'Position', [540, 330, 575, 355]);
add_block('simulink/Discontinuities/Saturation Dynamic', [ss4 '/SatYaw'], ...
    'OutDataTypeStr', 'single', 'Position', [610, 280, 650, 320]);
add_line(ss4, 'C_YawMax/1',  'SatYaw/1',    'autorouting', 'on');
add_line(ss4, 'NegYaw/1',    'SatYaw/2',    'autorouting', 'on');
add_line(ss4, 'C_YawMax/1',  'NegYawMax/1', 'autorouting', 'on');
add_line(ss4, 'NegYawMax/1', 'SatYaw/3',    'autorouting', 'on');
add_line(ss4, 'SatYaw/1',    'u_yaw/1',     'autorouting', 'on');

%% --- Subsystem 5: 05_Mixer_Deadzone_Output (差速合成 + 平滑死区补偿 + 安全关断 + 输出限幅) ---
ss5 = [swc '/05_Mixer_Deadzone_Output'];
add_block('simulink/Ports & Subsystems/Subsystem', ss5, 'Position', [1000, 120, 1170, 280]);
delete_default_contents(ss5);

add_block('simulink/Sources/In1',  [ss5 '/u_bal'],        'Position', [30, 60,  60, 74]);
add_block('simulink/Sources/In1',  [ss5 '/u_yaw'],        'Position', [30, 140, 60, 154]);
add_block('simulink/Sources/In1',  [ss5 '/motor_enable'], 'Position', [30, 260, 60, 274]);
add_block('simulink/Sinks/Out1',   [ss5 '/duty_l'],       'Position', [790, 75,  820, 89]);
add_block('simulink/Sinks/Out1',   [ss5 '/duty_r'],       'Position', [790, 215, 820, 229]);

% 左轮 u_L = u_bal - u_yaw；右轮 u_R = u_bal + u_yaw（+u_yaw 右快左慢 => 逆时针左转 +yaw）
add_block('simulink/Math Operations/Add', [ss5 '/MixL'], 'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [130, 60,  160, 100]);
add_block('simulink/Math Operations/Add', [ss5 '/MixR'], 'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [130, 200, 160, 240]);
add_line(ss5, 'u_bal/1', 'MixL/1', 'autorouting', 'on');
add_line(ss5, 'u_yaw/1', 'MixL/2', 'autorouting', 'on');
add_line(ss5, 'u_bal/1', 'MixR/1', 'autorouting', 'on');
add_line(ss5, 'u_yaw/1', 'MixR/2', 'autorouting', 'on');

build_wheel_output_stage(ss5, 'L', 'MixL/1', 'motor_enable/1', 40);
build_wheel_output_stage(ss5, 'R', 'MixR/1', 'motor_enable/1', 180);
add_line(ss5, 'L_Gate/1', 'duty_l/1', 'autorouting', 'on');
add_line(ss5, 'R_Gate/1', 'duty_r/1', 'autorouting', 'on');

%% --- 顶层连线 + Bus Creator 打包输出 ---
add_line(swc, 'InBusSel/1', '01_Input_Kinematics/1', 'autorouting', 'on'); % pitch_rad
add_line(swc, 'InBusSel/2', '01_Input_Kinematics/2', 'autorouting', 'on'); % pitch_rate_rads
add_line(swc, 'InBusSel/3', '01_Input_Kinematics/3', 'autorouting', 'on'); % yaw_rate_rads
add_line(swc, 'InBusSel/4', '01_Input_Kinematics/4', 'autorouting', 'on'); % enc_delta_l_rad
add_line(swc, 'InBusSel/5', '01_Input_Kinematics/5', 'autorouting', 'on'); % enc_delta_r_rad
add_line(swc, 'InBusSel/9', '01_Input_Kinematics/6', 'autorouting', 'on'); % theta_zero_offset_rad

add_line(swc, '01_Input_Kinematics/1', 'AbsTheta/1', 'autorouting', 'on');
add_line(swc, 'InBusSel/8',            '02_Safety_FSM/1', 'autorouting', 'on'); % enable_cmd
add_line(swc, 'AbsTheta/1',            '02_Safety_FSM/2', 'autorouting', 'on'); % abs_theta

add_line(swc, '01_Input_Kinematics/3', '03_Ref_AntiWindup/1', 'autorouting', 'on'); % x
add_line(swc, '01_Input_Kinematics/5', '03_Ref_AntiWindup/2', 'autorouting', 'on'); % yaw_rad
add_line(swc, 'InBusSel/6',            '03_Ref_AntiWindup/3', 'autorouting', 'on'); % v_ref_mps
add_line(swc, 'InBusSel/7',            '03_Ref_AntiWindup/4', 'autorouting', 'on'); % yaw_rate_ref_rads
add_line(swc, '02_Safety_FSM/2',       '03_Ref_AntiWindup/5', 'autorouting', 'on'); % motor_enable

add_line(swc, '03_Ref_AntiWindup/1',   '04_LQR_and_Yaw_Ctrl/1', 'autorouting', 'on'); % e_x
add_line(swc, '01_Input_Kinematics/4', '04_LQR_and_Yaw_Ctrl/2', 'autorouting', 'on'); % dx
add_line(swc, '03_Ref_AntiWindup/3',   '04_LQR_and_Yaw_Ctrl/3', 'autorouting', 'on'); % v_ref_filt
add_line(swc, '01_Input_Kinematics/1', '04_LQR_and_Yaw_Ctrl/4', 'autorouting', 'on'); % theta
add_line(swc, '01_Input_Kinematics/2', '04_LQR_and_Yaw_Ctrl/5', 'autorouting', 'on'); % dtheta
add_line(swc, '03_Ref_AntiWindup/2',   '04_LQR_and_Yaw_Ctrl/6', 'autorouting', 'on'); % e_yaw
add_line(swc, 'InBusSel/3',            '04_LQR_and_Yaw_Ctrl/7', 'autorouting', 'on'); % yaw_rate_rads
add_line(swc, '03_Ref_AntiWindup/4',   '04_LQR_and_Yaw_Ctrl/8', 'autorouting', 'on'); % yaw_rate_filt

add_line(swc, '04_LQR_and_Yaw_Ctrl/1', '05_Mixer_Deadzone_Output/1', 'autorouting', 'on'); % u_bal
add_line(swc, '04_LQR_and_Yaw_Ctrl/2', '05_Mixer_Deadzone_Output/2', 'autorouting', 'on'); % u_yaw
add_line(swc, '02_Safety_FSM/2',       '05_Mixer_Deadzone_Output/3', 'autorouting', 'on'); % motor_enable

add_block('simulink/Signal Routing/Bus Creator', [swc '/OutBusCre'], ...
    'Inputs', '12', ...
    'OutDataTypeStr', 'Bus: BalCtrl_Out_Bus', ...
    'NonVirtualBus', 'on', ...
    'Position', [1205, 80, 1215, 460]);

out_links = {
    '05_Mixer_Deadzone_Output/1', 1,  'duty_l'
    '05_Mixer_Deadzone_Output/2', 2,  'duty_r'
    '02_Safety_FSM/2',            3,  'motor_enable'
    '02_Safety_FSM/1',            4,  'bal_state'
    '01_Input_Kinematics/1',      5,  'dbg_theta_rad'
    '01_Input_Kinematics/2',      6,  'dbg_dtheta_rads'
    '01_Input_Kinematics/3',      7,  'dbg_x_m'
    '01_Input_Kinematics/4',      8,  'dbg_dx_mps'
    '03_Ref_AntiWindup/1',        9,  'dbg_ex_m'
    '01_Input_Kinematics/5',      10, 'dbg_yaw_rad'
    '04_LQR_and_Yaw_Ctrl/1',      11, 'dbg_u_bal_duty'
    '04_LQR_and_Yaw_Ctrl/2',      12, 'dbg_u_yaw_duty'
};
for k = 1:size(out_links, 1)
    lh = add_line(swc, out_links{k,1}, sprintf('OutBusCre/%d', out_links{k,2}), 'autorouting', 'on');
    set_param(lh, 'Name', out_links{k,3});
end
add_line(swc, 'OutBusCre/1', 'Out/1', 'autorouting', 'on');

save_system(swc, swc_path);
fprintf('[PASS] 已构建并保存纯 SWC 控制模型: %s\n', swc_path);

%% =========================================================================
%  Part B: 构建 MIL 非线性闭环验证模型 MIL_BalCar.slx（Model Reference -> ASW_BalCtrl）
%% =========================================================================
mil = 'MIL_BalCar';
mil_path = fullfile(model_dir, [mil '.slx']);

if bdIsLoaded(mil), close_system(mil, 0); end
if exist(mil_path, 'file'), delete(mil_path); end

new_system(mil);

set_param(mil, 'DataDictionary', dd_file);
set_param(mil, 'SolverType', 'Fixed-step');
set_param(mil, 'Solver',     'FixedStepDiscrete');
set_param(mil, 'FixedStep',  '0.005');  % 200Hz 单速率调度，Plant 内部 10 步 RK4 子步积分 (0.5ms)
set_param(mil, 'StopTime',   '12.0');
set_param(mil, 'StrictBusMsg', 'ErrorLevel1');

% 引用真正的 SWC 模型 ASW_BalCtrl
add_block('simulink/Ports & Subsystems/Model', [mil '/SWC_BalCtrl'], ...
    'ModelName', swc, ...
    'Position', [520, 150, 720, 290]);

% 非线性被控对象 + 传感器量化/死区仿真子系统（MATLAB Function 仅在 MIL 仿真壳内，绝不进 ASW！）
add_block('simulink/User-Defined Functions/MATLAB Function', [mil '/Nonlinear_Plant_200Hz'], ...
    'Position', [130, 130, 390, 310]);

sf_rt = sfroot;
em = sf_rt.find('-isa', 'Stateflow.EMChart', 'Path', [mil '/Nonlinear_Plant_200Hz']);
em.Script = [ ...
    'function [pitch_rad, pitch_rate_rads, yaw_rate_rads, enc_delta_l_rad, enc_delta_r_rad, true_x, true_dx, true_theta, true_yaw] = ', ...
    'plant_step(duty_l, duty_r, dist_torque_nm, theta0_rad, scale_mb, scale_l, scale_rtot, v_bus)' newline ...
    '%#codegen' newline ...
    '% 完整非线性轮式倒立摆 + 有刷反电动势 + 3% 静摩擦死区 + 408.17 CPR 编码器量化' newline ...
    'persistent x dx th dth yaw dyaw phi_q_l phi_q_r initialized' newline ...
    'Ts = 0.005; N_sub = 5; dt = Ts / N_sub;' newline ...
    'g = 9.81; R = 0.02815; m_w = 0.080; I_w = 0.55*m_w*R*R;' newline ...
    'm_b = 0.450 * scale_mb; l = 0.022 * scale_l; I_b = 0.00090 * scale_mb;' newline ...
    'N_gear = 2783.0/300.0; CPR = 44.0 * N_gear;' newline ...
    'Ke_out = (6.0 - 0.12*3.5) / (620.0*2*pi/60.0); Kt_out = 0.78 * Ke_out;' newline ...
    'R_tot = 4.0 * scale_rtot;' newline ...
    'd_track = 0.135; J_yaw = 0.0012; b_yaw = 0.008;' newline ...
    'dz_phys = 0.030; % 真实电机约 3% 静摩擦死区' newline ...
    'if isempty(initialized)' newline ...
    '    x = 0.0; dx = 0.0; th = theta0_rad; dth = 0.0; yaw = 0.0; dyaw = 0.0;' newline ...
    '    phi_q_l = 0.0; phi_q_r = 0.0;' newline ...
    '    initialized = true;' newline ...
    'end' newline ...
    'dL = double(duty_l); dR = double(duty_r);' newline ...
    '% 物理死区效应' newline ...
    'if abs(dL) <= dz_phys, dL_eff = 0.0; else, dL_eff = dL - sign(dL)*dz_phys; end' newline ...
    'if abs(dR) <= dz_phys, dR_eff = 0.0; else, dR_eff = dR - sign(dR)*dz_phys; end' newline ...
    'for k = 1:N_sub' newline ...
    '    w_rel_l = (dx - 0.5*d_track*dyaw)/R - dth;' newline ...
    '    w_rel_r = (dx + 0.5*d_track*dyaw)/R - dth;' newline ...
    '    T_l = Kt_out * (v_bus * dL_eff - Ke_out * w_rel_l) / R_tot;' newline ...
    '    T_r = Kt_out * (v_bus * dR_eff - Ke_out * w_rel_r) / R_tot;' newline ...
    '    T_tot = T_l + T_r;' newline ...
    '    % 完整非线性轮式倒立摆方程' newline ...
    '    M_eq = m_w + I_w/(R*R) + m_b;' newline ...
    '    J_eq = I_b + m_b*l*l;' newline ...
    '    c = cos(th); s = sin(th);' newline ...
    '    M11 = M_eq; M12 = m_b*l*c; M21 = m_b*l*c; M22 = J_eq;' newline ...
    '    rhs1 = T_tot/R + m_b*l*s*(dth*dth);' newline ...
    '    rhs2 = -T_tot + m_b*g*l*s + dist_torque_nm;' newline ...
    '    detM = M11*M22 - M12*M21;' newline ...
    '    ddx  = ( M22*rhs1 - M12*rhs2) / detM;' newline ...
    '    ddth = (-M21*rhs1 + M11*rhs2) / detM;' newline ...
    '    ddyaw = ((T_r - T_l)*(d_track/(2*R)) - b_yaw*dyaw) / J_yaw;' newline ...
    '    dx  = dx  + ddx  * dt;  x   = x   + dx  * dt;' newline ...
    '    dth = dth + ddth * dt;  th  = th  + dth * dt;' newline ...
    '    dyaw = dyaw + ddyaw * dt; yaw = yaw + dyaw * dt;' newline ...
    'end' newline ...
    '% 408.17 CPR 相对编码器量化输出（phi_enc = phi_abs - theta）' newline ...
    'phi_l_rel = (x - 0.5*d_track*yaw)/R - th;' newline ...
    'phi_r_rel = (x + 0.5*d_track*yaw)/R - th;' newline ...
    'q_step = 2*pi / CPR;' newline ...
    'phi_q_l_new = round(phi_l_rel / q_step) * q_step;' newline ...
    'phi_q_r_new = round(phi_r_rel / q_step) * q_step;' newline ...
    'enc_delta_l_rad = single(phi_q_l_new - phi_q_l);' newline ...
    'enc_delta_r_rad = single(phi_q_r_new - phi_q_r);' newline ...
    'phi_q_l = phi_q_l_new; phi_q_r = phi_q_r_new;' newline ...
    'pitch_rad       = single(th);' newline ...
    'pitch_rate_rads = single(dth);' newline ...
    'yaw_rate_rads   = single(dyaw);' newline ...
    'true_x          = single(x);' newline ...
    'true_dx         = single(dx);' newline ...
    'true_theta      = single(th);' newline ...
    'true_yaw        = single(yaw);' newline ...
    'end' newline ];

% 仿真激励源（使用 MIL 变量或默认值，方便 step3 切换测试场景）
add_block('simulink/Sources/Constant', [mil '/Src_DistTorque'], 'Value', '0.0',   'SampleTime', '0.005', 'Position', [30, 180, 80, 200]);
add_block('simulink/Sources/Constant', [mil '/Src_Theta0'],     'Value', '0.12',  'SampleTime', '0.005', 'Position', [30, 210, 80, 230]);
add_block('simulink/Sources/Constant', [mil '/Src_ScaleMb'],    'Value', '1.0',   'SampleTime', '0.005', 'Position', [30, 240, 80, 260]);
add_block('simulink/Sources/Constant', [mil '/Src_ScaleL'],     'Value', '1.0',   'SampleTime', '0.005', 'Position', [30, 270, 80, 290]);
add_block('simulink/Sources/Constant', [mil '/Src_ScaleRtot'],  'Value', '1.0',   'SampleTime', '0.005', 'Position', [30, 300, 80, 320]);
add_block('simulink/Sources/Constant', [mil '/Src_Vbus'],       'Value', '7.8',   'SampleTime', '0.005', 'Position', [30, 330, 80, 350]);

% 激励输入：v_ref, yaw_rate_ref, enable_cmd, theta_zero_offset
add_block('simulink/Sources/Step',     [mil '/Src_Vref'],       'Time', '3.0', 'Before', '0.0', 'After', '0.25', 'SampleTime', '0.005', 'Position', [280, 350, 320, 375]);
add_block('simulink/Sources/Step',     [mil '/Src_VrefStop'],   'Time', '7.0', 'Before', '0.0', 'After', '-0.25','SampleTime', '0.005', 'Position', [280, 390, 320, 415]);
add_block('simulink/Math Operations/Add', [mil '/SumVref'],     'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [350, 360, 380, 400]);
add_line(mil, 'Src_Vref/1',     'SumVref/1', 'autorouting', 'on');
add_line(mil, 'Src_VrefStop/1', 'SumVref/2', 'autorouting', 'on');

add_block('simulink/Sources/Constant', [mil '/Src_YawRateRef'], 'Value', 'single(0.0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [330, 420, 380, 440]);
add_block('simulink/Sources/Constant', [mil '/Src_EnableCmd'],  'Value', 'uint8(1)',    'OutDataTypeStr', 'uint8',  'SampleTime', '0.005', 'Position', [330, 455, 380, 475]);
add_block('simulink/Sources/Constant', [mil '/Src_ZeroOff'],    'Value', 'single(0.0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [330, 490, 380, 510]);

% 打包成 BalCtrl_In_Bus 送给 SWC_BalCtrl
add_block('simulink/Signal Routing/Bus Creator', [mil '/MIL_InBus'], ...
    'Inputs', '9', 'OutDataTypeStr', 'Bus: BalCtrl_In_Bus', 'NonVirtualBus', 'on', 'Position', [450, 120, 460, 340]);

mil_in_links = {
    'Nonlinear_Plant_200Hz/1', 1, 'pitch_rad'
    'Nonlinear_Plant_200Hz/2', 2, 'pitch_rate_rads'
    'Nonlinear_Plant_200Hz/3', 3, 'yaw_rate_rads'
    'Nonlinear_Plant_200Hz/4', 4, 'enc_delta_l_rad'
    'Nonlinear_Plant_200Hz/5', 5, 'enc_delta_r_rad'
    'SumVref/1',               6, 'v_ref_mps'
    'Src_YawRateRef/1',        7, 'yaw_rate_ref_rads'
    'Src_EnableCmd/1',         8, 'enable_cmd'
    'Src_ZeroOff/1',           9, 'theta_zero_offset_rad'
};
for k = 1:size(mil_in_links, 1)
    lh = add_line(mil, mil_in_links{k,1}, sprintf('MIL_InBus/%d', mil_in_links{k,2}), 'autorouting', 'on');
    set_param(lh, 'Name', mil_in_links{k,3});
end
add_line(mil, 'MIL_InBus/1', 'SWC_BalCtrl/1', 'autorouting', 'on');

% 拆包 SWC 输出，经 2 拍 Unit Delay (10ms) 反馈给被控对象（模拟真实 ZOH + MPU6050 DLPF 硬件总延迟！）
add_block('simulink/Signal Routing/Bus Selector', [mil '/MIL_OutSel'], ...
    'OutputSignals', 'duty_l,duty_r,bal_state,dbg_theta_rad,dbg_x_m,dbg_dx_mps,dbg_ex_m,dbg_u_bal_duty', ...
    'Position', [770, 120, 780, 340]);
add_line(mil, 'SWC_BalCtrl/1', 'MIL_OutSel/1', 'autorouting', 'on');

add_block('simulink/Discrete/Unit Delay', [mil '/UD_DutyL1'], 'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [420, 35, 455, 60]);
add_block('simulink/Discrete/Unit Delay', [mil '/UD_DutyL2'], 'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [340, 35, 375, 60]);
add_block('simulink/Discrete/Unit Delay', [mil '/UD_DutyR1'], 'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [420, 75, 455, 100]);
add_block('simulink/Discrete/Unit Delay', [mil '/UD_DutyR2'], 'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [340, 75, 375, 100]);
add_line(mil, 'MIL_OutSel/1', 'UD_DutyL1/1', 'autorouting', 'on');
add_line(mil, 'UD_DutyL1/1',  'UD_DutyL2/1', 'autorouting', 'on');
add_line(mil, 'MIL_OutSel/2', 'UD_DutyR1/1', 'autorouting', 'on');
add_line(mil, 'UD_DutyR1/1',  'UD_DutyR2/1', 'autorouting', 'on');

add_line(mil, 'UD_DutyL2/1',      'Nonlinear_Plant_200Hz/1', 'autorouting', 'on');
add_line(mil, 'UD_DutyR2/1',      'Nonlinear_Plant_200Hz/2', 'autorouting', 'on');
add_line(mil, 'Src_DistTorque/1', 'Nonlinear_Plant_200Hz/3', 'autorouting', 'on');
add_line(mil, 'Src_Theta0/1',     'Nonlinear_Plant_200Hz/4', 'autorouting', 'on');
add_line(mil, 'Src_ScaleMb/1',    'Nonlinear_Plant_200Hz/5', 'autorouting', 'on');
add_line(mil, 'Src_ScaleL/1',     'Nonlinear_Plant_200Hz/6', 'autorouting', 'on');
add_line(mil, 'Src_ScaleRtot/1',  'Nonlinear_Plant_200Hz/7', 'autorouting', 'on');
add_line(mil, 'Src_Vbus/1',       'Nonlinear_Plant_200Hz/8', 'autorouting', 'on');

% 记录仿真日志到 Workspace（供 step3 自动化验收）
log_signals = {
    'MIL_OutSel/1',            'log_duty_l'
    'MIL_OutSel/2',            'log_duty_r'
    'MIL_OutSel/3',            'log_bal_state'
    'MIL_OutSel/4',            'log_theta'
    'MIL_OutSel/5',            'log_x'
    'MIL_OutSel/6',            'log_dx'
    'MIL_OutSel/7',            'log_ex'
    'Nonlinear_Plant_200Hz/6', 'log_true_x'
    'Nonlinear_Plant_200Hz/8', 'log_true_theta'
};
for k = 1:size(log_signals, 1)
    blk_name = [mil '/ToWS_' log_signals{k,2}];
    add_block('simulink/Sinks/To Workspace', blk_name, ...
        'VariableName', log_signals{k,2}, ...
        'SaveFormat', 'Timeseries', ...
        'SampleTime', '0.005', ...
        'Position', [890, 40+42*(k-1), 990, 62+42*(k-1)]);
    add_line(mil, log_signals{k,1}, ['ToWS_' log_signals{k,2} '/1'], 'autorouting', 'on');
end

save_system(mil, mil_path);
close_system(mil, 0);
close_system(swc, 0);

fprintf('[PASS] 已构建并保存非线性 MIL 闭环仿真模型: %s\n', mil_path);

%% =========================================================================
%  局部建模辅助函数
%% =========================================================================
function delete_default_contents(ss_path)
    lines = find_system(ss_path, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
    for i = 1:numel(lines), delete_line(lines(i)); end
    blks = find_system(ss_path, 'SearchDepth', 1, 'Type', 'block');
    for i = 2:numel(blks), delete_block(blks{i}); end
end

function sf_add_data(ch, name, scope, dtype)
    d = Stateflow.Data(ch);
    d.Name     = name;
    d.Scope    = scope;
    d.DataType = dtype;
end

function build_ma5_sum(ss, prefix, src_port, x0, y0)
    % 5-tap FIR 求和: u[k] + u[k-1] + u[k-2] + u[k-3] + u[k-4]
    prev_port = src_port;
    for i = 1:4
        ud = sprintf('%s_Z%d', prefix, i);
        add_block('simulink/Discrete/Unit Delay', [ss '/' ud], ...
            'InitialCondition', 'single(0)', 'SampleTime', '0.005', ...
            'Position', [x0+60*(i-1), y0, x0+35+60*(i-1), y0+25]);
        add_line(ss, prev_port, [ud '/1'], 'autorouting', 'on');
        prev_port = [ud '/1'];
    end
    sum_blk = [prefix '_Sum'];
    add_block('simulink/Math Operations/Add', [ss '/' sum_blk], ...
        'Inputs', '+++++', 'OutDataTypeStr', 'single', ...
        'Position', [x0+260, y0-15, x0+295, y0+45]);
    add_line(ss, src_port,            [sum_blk '/1'], 'autorouting', 'on');
    add_line(ss, [prefix '_Z1/1'],    [sum_blk '/2'], 'autorouting', 'on');
    add_line(ss, [prefix '_Z2/1'],    [sum_blk '/3'], 'autorouting', 'on');
    add_line(ss, [prefix '_Z3/1'],    [sum_blk '/4'], 'autorouting', 'on');
    add_line(ss, [prefix '_Z4/1'],    [sum_blk '/5'], 'autorouting', 'on');
end

function build_rate_limiter(ss, pfx, u_port, en_port, acc_param, y0)
    % 离散斜坡限幅器：y[k] = y[k-1] + clamp(u - y[k-1], -acc*P_Ts, +acc*P_Ts)，失能时归零
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CAcc'], ...
        'Value', acc_param, 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [100, y0-15, 180, y0+5]);
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CTs'], ...
        'Value', 'P_Ts', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [100, y0+15, 160, y0+35]);
    add_block('simulink/Math Operations/Product', [ss '/' pfx '_StepMax'], ...
        'OutDataTypeStr', 'single', 'Position', [200, y0-5, 230, y0+25]);
    add_block('simulink/Math Operations/Unary Minus', [ss '/' pfx '_NegStep'], ...
        'Position', [250, y0+40, 280, y0+65]);

    add_block('simulink/Math Operations/Add', [ss '/' pfx '_Diff'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [200, y0+80, 230, y0+115]);
    add_block('simulink/Discontinuities/Saturation Dynamic', [ss '/' pfx '_SatStep'], ...
        'OutDataTypeStr', 'single', 'Position', [300, y0+70, 335, y0+110]);
    add_block('simulink/Math Operations/Add', [ss '/' pfx '_Next'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [360, y0+75, 390, y0+115]);

    add_block('simulink/Sources/Constant', [ss '/' pfx '_CZero'], ...
        'Value', 'single(0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [360, y0+125, 405, y0+145]);
    add_block('simulink/Signal Routing/Switch', [ss '/' pfx '_Out'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [425, y0+85, 460, y0+125]);
    add_block('simulink/Discrete/Unit Delay', [ss '/' pfx '_UD'], ...
        'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [300, y0+145, 335, y0+175]);

    add_line(ss, [pfx '_CAcc/1'],    [pfx '_StepMax/1'], 'autorouting', 'on');
    add_line(ss, [pfx '_CTs/1'],     [pfx '_StepMax/2'], 'autorouting', 'on');
    add_line(ss, [pfx '_StepMax/1'], [pfx '_NegStep/1'], 'autorouting', 'on');

    add_line(ss, u_port,             [pfx '_Diff/1'],    'autorouting', 'on');
    add_line(ss, [pfx '_UD/1'],      [pfx '_Diff/2'],    'autorouting', 'on');

    add_line(ss, [pfx '_StepMax/1'], [pfx '_SatStep/1'], 'autorouting', 'on');
    add_line(ss, [pfx '_Diff/1'],    [pfx '_SatStep/2'], 'autorouting', 'on');
    add_line(ss, [pfx '_NegStep/1'], [pfx '_SatStep/3'], 'autorouting', 'on');

    add_line(ss, [pfx '_UD/1'],      [pfx '_Next/1'],    'autorouting', 'on');
    add_line(ss, [pfx '_SatStep/1'], [pfx '_Next/2'],    'autorouting', 'on');

    add_line(ss, [pfx '_Next/1'],    [pfx '_Out/1'],     'autorouting', 'on');
    add_line(ss, en_port,            [pfx '_Out/2'],     'autorouting', 'on');
    add_line(ss, [pfx '_CZero/1'],   [pfx '_Out/3'],     'autorouting', 'on');
    add_line(ss, [pfx '_Out/1'],     [pfx '_UD/1'],      'autorouting', 'on');
end

function build_antiwindup_tracker(ss, pfx, pos_port, vel_ref_port, en_port, max_param, y0)
    % 位置参考平滑积分 + 误差限幅 + 同步反扣 x_ref = pos - e_pos + 失能时自动对齐
    dx0 = 420;
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CTs'], ...
        'Value', 'P_Ts', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [dx0+100, y0+55, dx0+160, 75+y0]);
    add_block('simulink/Math Operations/Product', [ss '/' pfx '_ProdV'], ...
        'OutDataTypeStr', 'single', 'Position', [dx0+190, y0+40, dx0+220, 75+y0]);
    add_block('simulink/Math Operations/Add', [ss '/' pfx '_RefPred'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [dx0+260, y0+35, dx0+290, 75+y0]);
    add_block('simulink/Math Operations/Add', [ss '/' pfx '_ErrRaw'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [dx0+335, y0+20, dx0+365, 60+y0]);

    add_block('simulink/Sources/Constant', [ss '/' pfx '_CMax'], ...
        'Value', max_param, 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [dx0+310, y0-20, dx0+390, y0]);
    add_block('simulink/Math Operations/Unary Minus', [ss '/' pfx '_NegMax'], ...
        'Position', [dx0+390, y0+70, dx0+420, y0+95]);
    add_block('simulink/Discontinuities/Saturation Dynamic', [ss '/' pfx '_SatErr'], ...
        'OutDataTypeStr', 'single', 'Position', [dx0+445, y0+25, dx0+485, 65+y0]);

    % 失能时 e_x 输出 0，x_ref 直接对齐 pos
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CZero'], ...
        'Value', 'single(0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [dx0+490, y0+85, dx0+540, y0+105]);
    add_block('simulink/Signal Routing/Switch', [ss '/' pfx '_ExOut'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [dx0+570, y0+30, dx0+605, y0+70]);

    % 反扣: x_ref_next = pos - e_x_out (当失能时 e_x_out=0 => x_ref_next = pos，天然对齐！)
    add_block('simulink/Math Operations/Add', [ss '/' pfx '_BackCalc'], ...
        'Inputs', '+-', 'OutDataTypeStr', 'single', 'Position', [dx0+620, y0+115, dx0+650, y0+155]);
    add_block('simulink/Discrete/Unit Delay', [ss '/' pfx '_UDRef'], ...
        'InitialCondition', 'single(0)', 'SampleTime', '0.005', 'Position', [dx0+450, y0+125, dx0+485, y0+155]);

    add_line(ss, vel_ref_port,       [pfx '_ProdV/1'],    'autorouting', 'on');
    add_line(ss, [pfx '_CTs/1'],     [pfx '_ProdV/2'],    'autorouting', 'on');
    add_line(ss, [pfx '_UDRef/1'],   [pfx '_RefPred/1'],  'autorouting', 'on');
    add_line(ss, [pfx '_ProdV/1'],   [pfx '_RefPred/2'],  'autorouting', 'on');
    add_line(ss, pos_port,           [pfx '_ErrRaw/1'],   'autorouting', 'on');
    add_line(ss, [pfx '_RefPred/1'], [pfx '_ErrRaw/2'],   'autorouting', 'on');

    add_line(ss, [pfx '_CMax/1'],    [pfx '_SatErr/1'],   'autorouting', 'on');
    add_line(ss, [pfx '_ErrRaw/1'],  [pfx '_SatErr/2'],   'autorouting', 'on');
    add_line(ss, [pfx '_CMax/1'],    [pfx '_NegMax/1'],   'autorouting', 'on');
    add_line(ss, [pfx '_NegMax/1'],  [pfx '_SatErr/3'],   'autorouting', 'on');

    add_line(ss, [pfx '_SatErr/1'],  [pfx '_ExOut/1'],    'autorouting', 'on');
    add_line(ss, en_port,            [pfx '_ExOut/2'],    'autorouting', 'on');
    add_line(ss, [pfx '_CZero/1'],   [pfx '_ExOut/3'],    'autorouting', 'on');

    add_line(ss, pos_port,           [pfx '_BackCalc/1'], 'autorouting', 'on');
    add_line(ss, [pfx '_ExOut/1'],   [pfx '_BackCalc/2'], 'autorouting', 'on');
    add_line(ss, [pfx '_BackCalc/1'],[pfx '_UDRef/1'],    'autorouting', 'on');
end

function build_wheel_output_stage(ss, pfx, u_raw_port, en_port, y0)
    % 平滑死区补偿: u_comp = u + P_DeadzoneDuty * clamp(u / P_DeadzoneBand, -1, 1)
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CBand'], ...
        'Value', 'P_DeadzoneBand', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [210, y0+45, 300, y0+65]);
    add_block('simulink/Math Operations/Divide', [ss '/' pfx '_DivBand'], ...
        'Inputs', '*/', 'OutDataTypeStr', 'single', 'Position', [330, y0+25, 360, 60+y0]);
    add_block('simulink/Discontinuities/Saturation', [ss '/' pfx '_SatOne'], ...
        'UpperLimit', 'single(1)', 'LowerLimit', 'single(-1)', 'OutDataTypeStr', 'single', 'Position', [390, y0+28, 425, y0+58]);
    add_block('simulink/Math Operations/Gain', [ss '/' pfx '_GainDZ'], ...
        'Gain', 'P_DeadzoneDuty', 'OutDataTypeStr', 'single', 'Position', [455, y0+28, 535, y0+58]);
    add_block('simulink/Math Operations/Add', [ss '/' pfx '_AddDZ'], ...
        'Inputs', '++', 'OutDataTypeStr', 'single', 'Position', [565, y0+10, 595, y0+50]);

    % 最终占空比限幅 [-P_DutyMax, +P_DutyMax]
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CDutyMax'], ...
        'Value', 'P_DutyMax', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [540, y0-25, 620, y0-5]);
    add_block('simulink/Math Operations/Unary Minus', [ss '/' pfx '_NegDutyMax'], ...
        'Position', [590, y0+65, 620, y0+90]);
    add_block('simulink/Discontinuities/Saturation Dynamic', [ss '/' pfx '_SatDuty'], ...
        'OutDataTypeStr', 'single', 'Position', [645, y0+15, 685, y0+55]);

    % 安全关断门 (motor_enable == 0 => 0.0f)
    add_block('simulink/Sources/Constant', [ss '/' pfx '_CZero'], ...
        'Value', 'single(0)', 'OutDataTypeStr', 'single', 'SampleTime', '0.005', 'Position', [650, y0+75, 700, y0+95]);
    add_block('simulink/Signal Routing/Switch', [ss '/' pfx '_Gate'], ...
        'Criteria', 'u2 ~= 0', 'OutDataTypeStr', 'single', 'Position', [725, y0+20, 760, y0+60]);

    add_line(ss, u_raw_port,            [pfx '_DivBand/1'],    'autorouting', 'on');
    add_line(ss, [pfx '_CBand/1'],      [pfx '_DivBand/2'],    'autorouting', 'on');
    add_line(ss, [pfx '_DivBand/1'],    [pfx '_SatOne/1'],     'autorouting', 'on');
    add_line(ss, [pfx '_SatOne/1'],     [pfx '_GainDZ/1'],     'autorouting', 'on');
    add_line(ss, u_raw_port,            [pfx '_AddDZ/1'],      'autorouting', 'on');
    add_line(ss, [pfx '_GainDZ/1'],     [pfx '_AddDZ/2'],      'autorouting', 'on');

    add_line(ss, [pfx '_CDutyMax/1'],   [pfx '_SatDuty/1'],    'autorouting', 'on');
    add_line(ss, [pfx '_AddDZ/1'],      [pfx '_SatDuty/2'],    'autorouting', 'on');
    add_line(ss, [pfx '_CDutyMax/1'],   [pfx '_NegDutyMax/1'], 'autorouting', 'on');
    add_line(ss, [pfx '_NegDutyMax/1'], [pfx '_SatDuty/3'],    'autorouting', 'on');

    add_line(ss, [pfx '_SatDuty/1'],    [pfx '_Gate/1'],       'autorouting', 'on');
    add_line(ss, en_port,               [pfx '_Gate/2'],       'autorouting', 'on');
    add_line(ss, [pfx '_CZero/1'],      [pfx '_Gate/3'],       'autorouting', 'on');
end
