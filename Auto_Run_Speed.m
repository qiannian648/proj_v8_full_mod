% =================================================================
% 速度扫描脚本（四算法）
% 输出：平均垂直切换次数、跨网络乒乓率、切换失败率、触发构成
% 第二轮修订：
% 1) 引入 SCENARIO_MODE 开关
% 2) 固定 UE 穿越距离，避免“速度变化”和“穿越距离变化”混杂
% =================================================================
clear; close all; clc;
global ALG_TYPE AUTO_NUM_UE AUTO_SPEED AUTO_UE_X AUTO_UE_Y AUTO_UE_DIR;
global AUTO_SCENARIO_MODE AUTO_FIXED_CROSSING_M AUTO_TIME_PADDING_S;

speed_kmh_list = 10:10:60;
speed_ms_list  = speed_kmh_list / 3.6;
AUTO_NUM_UE = 100;                 % 论文速度扫描固定终端数
AUTO_SCENARIO_MODE = 'corridor_overlap';
AUTO_FIXED_CROSSING_M = 800;       % 不同速度下穿越同一段重叠区域
AUTO_TIME_PADDING_S = 0;

alg_ids = [0 1 2 3];
alg_tags = {'RSS', 'LRST', 'StaticMADM', 'Proposed'};
alg_display_names = {'Max-RSS', 'LRST', 'Static-MADM', '本文算法'};
N_alg = numel(alg_ids);
N_pts = numel(speed_kmh_list);

vho_count_speed      = zeros(N_alg, N_pts);
vho_rate_speed       = zeros(N_alg, N_pts);
hopp_rate_speed      = zeros(N_alg, N_pts);
fail_rate_speed      = zeros(N_alg, N_pts);
avg_ToS_speed        = zeros(N_alg, N_pts);
trig_deg_speed       = zeros(N_alg, N_pts);
trig_rec_speed       = zeros(N_alg, N_pts);
trig_pre_speed       = zeros(N_alg, N_pts);
trig_stay_speed      = zeros(N_alg, N_pts);
trig_empty_speed     = zeros(N_alg, N_pts);
total_time_speed_s   = zeros(1, N_pts);

outDir = 'MasterResults';
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

for idx = 1:N_pts
    AUTO_SPEED = speed_ms_list(idx);

    % 同一速度点下，四种算法使用相同初始布局与轨迹
    rng(20260328 + idx);
    AUTO_UE_X = -800 + 60 * randn(1, AUTO_NUM_UE);
    AUTO_UE_Y = linspace(-800, 800, AUTO_NUM_UE) + 15 * randn(1, AUTO_NUM_UE);
    AUTO_UE_DIR = zeros(1, AUTO_NUM_UE);

    total_time_speed_s(idx) = ceil((AUTO_FIXED_CROSSING_M / max(AUTO_SPEED, 0.1)) / 0.2) * 0.2;

    fprintf('\n======================================================\n');
    fprintf('速度扫描 %d/%d: 当前速度 %.0f km/h | 场景 %s | 固定穿越 %.0f m | 预计时长 %.1f s\n', ...
        idx, N_pts, speed_kmh_list(idx), AUTO_SCENARIO_MODE, AUTO_FIXED_CROSSING_M, total_time_speed_s(idx));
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
                      'MASTER_REP_HISTORY', MASTER_REP_HISTORY, ...
                      'SCENARIO_MODE_USED', AUTO_SCENARIO_MODE, 'FIXED_CROSSING_M', AUTO_FIXED_CROSSING_M);

        save(fullfile(outDir, sprintf('%s_V%d.mat', alg_tags{a}, speed_kmh_list(idx))), '-struct', 'data');

        metrics = compute_metrics_from_master(data);
        vho_count_speed(a, idx)      = metrics.avg_vho_count_per_ue;
        vho_rate_speed(a, idx)       = metrics.vho_rate_per_ue_min;
        hopp_rate_speed(a, idx)      = metrics.hopp_rate_pct;
        fail_rate_speed(a, idx)      = metrics.ho_fail_rate_pct;
        avg_ToS_speed(a, idx)        = metrics.avg_ToS;
        trig_deg_speed(a, idx)       = metrics.avg_Trig_Deg;
        trig_rec_speed(a, idx)       = metrics.avg_Trig_Rec;
        trig_pre_speed(a, idx)       = metrics.avg_Trig_Pre;
        trig_stay_speed(a, idx)      = metrics.avg_Reselect_Stay;
        trig_empty_speed(a, idx)     = metrics.avg_Reselect_Empty;

        if alg_ids(a) == 2 && speed_kmh_list(idx) == 60
            save(fullfile(outDir, 'mechanism_example.mat'), 'MASTER_REP_HISTORY', 'MASTER_SAMPLE_TIME', 'MASTER_TOTAL_TIME_S');
        end
    end
end

save(fullfile(outDir, 'summary_speed.mat'), ...
     'speed_kmh_list', 'alg_tags', 'alg_display_names', ...
     'vho_count_speed', 'vho_rate_speed', 'hopp_rate_speed', 'fail_rate_speed', 'avg_ToS_speed', ...
     'trig_deg_speed', 'trig_rec_speed', 'trig_pre_speed', 'trig_stay_speed', 'trig_empty_speed', ...
     'total_time_speed_s', 'AUTO_SCENARIO_MODE', 'AUTO_FIXED_CROSSING_M');

plot_speed_figures_fn('MasterResults');
fprintf('\n✅ 速度扫描完成，已导出论文图1-图3（平均垂直切换次数、乒乓切换率、切换失败率）到 MasterResults/figures_core/\n');
