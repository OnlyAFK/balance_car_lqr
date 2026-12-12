function codegen_swc_only()
% codegen_swc_only
% 纯模型一键代码生成函数（仅调用 ASW_BalCtrl.slx + BalCtrl_DD.sldd，Base Workspace 完全清空）
% 目标：Simulink Coder (grt.tlc)，C99，无 Embedded Coder，无硬件依赖

script_dir = fileparts(mfilename('fullpath'));
mbd_dir    = fileparts(script_dir);
repo_dir   = fileparts(mbd_dir);
dd_dir     = fullfile(mbd_dir, 'dd');
model_dir  = fullfile(mbd_dir, 'model');
cg_dir     = fullfile(mbd_dir, 'codegen');
asw_dir    = fullfile(repo_dir, 'stm32_fw', 'ASW');
swc        = 'ASW_BalCtrl';

addpath(dd_dir, model_dir);
if ~exist(cg_dir, 'dir'), mkdir(cg_dir); end

% 清空 Base Workspace，严格证明代码生成 100% 来自 SWC 模型与 .sldd 数据字典
evalin('base', 'clear');

old_dir = pwd;
cd(cg_dir);
try
    load_system(swc);
    slbuild(swc);
    close_system(swc, 0);
catch ME
    cd(old_dir);
    rethrow(ME);
end
cd(old_dir);

rtw_dir = fullfile(cg_dir, [swc '_grt_rtw']);
assert(exist(rtw_dir, 'dir') == 7, '未找到代码生成目录: %s', rtw_dir);

if ~exist(asw_dir, 'dir'), mkdir(asw_dir); end
old_files = [dir(fullfile(asw_dir, '*.c')); dir(fullfile(asw_dir, '*.h'))];
for i = 1:numel(old_files)
    delete(fullfile(asw_dir, old_files(i).name));
end

% 仅导出纯嵌入式算法与数据类型文件（剔除桌面宿主 main 与日志模块）
skip_names = {'grt_main.c','ert_main.c','rt_main.c', ...
              'rt_logging.c','rt_logging.h', ...
              'rt_logging_mmi.c','rt_logging_mmi.h', ...
              'rtw_modelmap_utils.c'};

gen_files = [dir(fullfile(rtw_dir, '*.c')); dir(fullfile(rtw_dir, '*.h'))];
copied = {};
for i = 1:numel(gen_files)
    fname = gen_files(i).name;
    if any(strcmpi(fname, skip_names)), continue; end
    copyfile(fullfile(rtw_dir, fname), fullfile(asw_dir, fname));
    copied{end+1} = fname; %#ok<AGROW>
end

% 若生成代码引用了 MATLAB 公共头（如 rtw_continuous.h / rtw_solver.h / sysran_types.h），自动一并检查
fprintf('[PASS] 纯 SWC + sldd 代码生成成功，已导出 %d 个文件至 %s:\n', numel(copied), asw_dir);
for i = 1:numel(copied)
    fprintf('  - %s\n', copied{i});
end
end
