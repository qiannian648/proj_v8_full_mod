% =================================================================
% 用户数扫描脚本（四算法）
% 输出：平均垂直切换时延
% 第二轮修订：与主场景保持一致，启用 corridor_overlap + 固定穿越距离
% =================================================================
clear; close all; clc;
global ALG_TYPE AUTO_NUM_UE AUTO_SPEED AUTO_UE_X AUTO_UE_Y AUTO_UE_DIR;
global AUTO_SCENARIO_MODE AUTO_FIXED_CROSSING_M AUTO_TIME_PADDING_S;

user_list = 20:20:120;
AUTO_SPEED = 30 / 3.6;             % 固定速度 30 km/h，位于论文设定范围 10-60 km/h 内
AUTO_SCENARIO_MODE = 'corridor_overlap';
AUTO_FIXED_CROSSING_M = 800;       % 与速度扫描保持同一穿越区域口径
AUTO_TIME_PADDING_S = 0;
AUTO_UE_X = []; AUTO_UE_Y = []; AUTO_UE_DIR = [];  % 用户数扫描按场景配置自动生成 UE

alg_ids = [0 1 2 3];
alg_tags = {'RSS', 'LRST', 'StaticMADM', 'Proposed'};
alg_display_names = {'Max-RSS', 'LRST', 'Static-MADM', '本文算法'};
N_alg = numel(alg_ids);
N_pts = numel(user_list);

avg_delay_users      = zeros(N_alg, N_pts);
avg_tput_users       = zeros(N_alg, N_pts);
uho_rate_users       = zeros(N_alg, N_pts);
fail_rate_users      = zeros(N_alg, N_pts);
interrupt_rate_users = zeros(N_alg, N_pts); % 保留底层统计，非论文主图

total_time_users_s = ceil((AUTO_FIXED_CROSSING_M / max(AUTO_SPEED, 0.1)) / 0.2) * 0.2;

outDir = 'MasterResults';
if ~exist(outDir, 'dir'); mkdir(outDir); end

for idx = 1:N_pts
    AUTO_NUM_UE = user_list(idx);
    fprintf('\n======================================================\n');
    fprintf('用户数扫描 %d/%d: 当前用户数 %d | 场景 %s | 固定穿越 %.0f m | 仿真时长 %.1f s\n', ...
        idx, N_pts, user_list(idx), AUTO_SCENARIO_MODE, AUTO_FIXED_CROSSING_M, total_time_users_s);
    fprintf('======================================================\n');

    for a = 1:N_alg
        ALG_TYPE = alg_ids(a);
        fprintf('  -> 正在运行算法: %s\n', alg_display_names{a});
        system_start;

        data = struct('MASTER_SINR', MASTER_SINR, 'MASTER_RSRP', MASTER_RSRP, ...
                      'MASTER_UHO', MASTER_UHO, 'MASTER_RLF', MASTER_RLF, ...
                      'MASTER_HO', MASTER_HO, 'MASTER_HOPP', MASTER_HOPP, 'MASTER_VHO', MASTER_VHO, 'MASTER_VHOPP', MASTER_VHOPP, ...
                      'MASTER_DELAY', MASTER_DELAY, 'MASTER_VHO_DELAY', MASTER_VHO_DELAY, ...
                      'MASTER_HO_ATTEMPT', MASTER_HO_ATTEMPT, 'MASTER_HO_FAIL', MASTER_HO_FAIL, 'MASTER_VHO_ATTEMPT', MASTER_VHO_ATTEMPT, 'MASTER_VHO_FAIL', MASTER_VHO_FAIL, ...
                      'MASTER_TRIG_DEG', MASTER_TRIG_DEG, 'MASTER_TRIG_REC', MASTER_TRIG_REC, ...
                      'MASTER_TRIG_PRE', MASTER_TRIG_PRE, 'MASTER_RESELECT_EMPTY', MASTER_RESELECT_EMPTY, ...
                      'MASTER_RESELECT_STAY', MASTER_RESELECT_STAY, 'MASTER_INTERRUPT_RATE', MASTER_INTERRUPT_RATE, ...
                      'MASTER_RAW_SINR', MASTER_RAW_SINR, 'MASTER_RAW_RSRP', MASTER_RAW_RSRP, ...
                      'MASTER_ToS', MASTER_ToS, 'MASTER_RBs', MASTER_RBs, ...
                      'MASTER_TOTAL_TIME_S', MASTER_TOTAL_TIME_S, 'MASTER_SAMPLE_TIME', MASTER_SAMPLE_TIME, ...
                      'SCENARIO_MODE_USED', AUTO_SCENARIO_MODE, 'FIXED_CROSSING_M', AUTO_FIXED_CROSSING_M);

        save(fullfile(outDir, sprintf('%s_U%d.mat', alg_tags{a}, user_list(idx))), '-struct', 'data');
        metrics = compute_metrics_from_master(data);
        avg_delay_users(a, idx)      = metrics.avg_HO_Delay_ms;
        interrupt_rate_users(a, idx) = metrics.interrupt_rate_pct;
        avg_tput_users(a, idx)       = metrics.avg_Throughput_Mbps;
        uho_rate_users(a, idx)       = metrics.uho_rate_pct;
        fail_rate_users(a, idx)      = metrics.ho_fail_rate_pct;
    end
end

save(fullfile(outDir, 'summary_users.mat'), ...
     'user_list', 'alg_tags', 'alg_display_names', ...
     'avg_delay_users', 'avg_tput_users', 'uho_rate_users', 'fail_rate_users', 'interrupt_rate_users', ...
     'total_time_users_s', 'AUTO_SCENARIO_MODE', 'AUTO_FIXED_CROSSING_M');

plot_user_figures_fn('MasterResults');
fprintf('\n✅ 用户数扫描完成，已导出论文图4（平均切换时延）到 MasterResults/figures_core/\n');
