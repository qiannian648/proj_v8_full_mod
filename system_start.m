% =================================================================
% STIN 速度扫描入口（保留单 UE 循环框架，但修复统计与公平性问题）
% =================================================================
%clear;
%close all;
tic;

%% IMPORT THE FUNCTION CODE FILES
addpath(genpath('functions'));

%% SYSTEM PARAMETERS
run('system_parameter.m');

if exist('k_rsrp', 'var')
    k_rsrp_str = sprintf('K%d', k_rsrp);
else
    k_rsrp_str = '';
end

strategies = {
    'Strategy T A3', 0, 0, 4.5;
};

for option = 1:size(strategies, 1)
    master_histories_list{option} = [];
    MASTER_SINR = zeros(EPISODE, length(UE_x));
    MASTER_RSRP = zeros(EPISODE, length(UE_x));
    MASTER_UHO  = zeros(EPISODE, length(UE_x));
    MASTER_RLF  = zeros(EPISODE, length(UE_x));
    MASTER_HO   = zeros(EPISODE, length(UE_x));
    MASTER_RBs  = zeros(EPISODE, length(UE_x));
    MASTER_HOPP = zeros(EPISODE, length(UE_x));
    MASTER_VHO = zeros(EPISODE, length(UE_x));
    MASTER_VHOPP = zeros(EPISODE, length(UE_x));
    MASTER_DELAY = zeros(EPISODE, length(UE_x));
    MASTER_VHO_DELAY = zeros(EPISODE, length(UE_x));
    MASTER_HO_ATTEMPT = zeros(EPISODE, length(UE_x));
    MASTER_HO_FAIL = zeros(EPISODE, length(UE_x));
    MASTER_VHO_ATTEMPT = zeros(EPISODE, length(UE_x));
    MASTER_VHO_FAIL = zeros(EPISODE, length(UE_x));
    MASTER_TRIG_DEG = zeros(EPISODE, length(UE_x));
    MASTER_TRIG_REC = zeros(EPISODE, length(UE_x));
    MASTER_TRIG_PRE = zeros(EPISODE, length(UE_x));
    MASTER_RESELECT_EMPTY = zeros(EPISODE, length(UE_x));
    MASTER_RESELECT_STAY = zeros(EPISODE, length(UE_x));
    MASTER_INTERRUPT_RATE = zeros(EPISODE, length(UE_x));
    MASTER_ToS = [];
    MASTER_RAW_SINR = zeros(length(TIMEVECTOR), length(UE_x));
    MASTER_RAW_RSRP = zeros(length(TIMEVECTOR), length(UE_x));
    REP_HISTORY = [];

    strategy_name = strategies{option, 1};
    current_Offset_A3 = strategies{option, 2};
    current_TTT = strategies{option, 3};

    for ue_idx = 1:length(UE_x)
        uex = UE_x(ue_idx);
        uey = UE_y(ue_idx);
        uedir = UE_dir(ue_idx);

        if ue_idx == 1 || mod(ue_idx, 10) == 0 || ue_idx == length(UE_x)
            fprintf('Processing %s, UE %d/%d\n', strategy_name, ue_idx, length(UE_x));
        end

        [histories, episode_results, final_results, master_histories, debug_stats] = system_process(uex, uey, uedir, EPISODE, TIMEVECTOR, SITE_MOVE, SAMPLE_TIME, option, current_Offset_A3, current_TTT);
        if ue_idx == 1
            REP_HISTORY = histories(1,1);
        end
        master_histories_list{option} = [master_histories_list{option}; master_histories];
        fprintf('DEBUG: trig_deg=%d, trig_rec=%d, trig_pre=%d, empty=%d, stay=%d, ho_attempt=%d, ho_success=%d, ho_fail=%d, rlf=%d, interrupt=%d/%d\n', ...
            debug_stats.trig_deg, debug_stats.trig_rec, debug_stats.trig_pre, ...
            debug_stats.reselect_empty, debug_stats.reselect_stay, ...
            debug_stats.ho_attempt, debug_stats.ho_success, debug_stats.ho_fail, debug_stats.rlf, ...
            debug_stats.interrupt_samples, debug_stats.total_samples);

        for episode_idx = 1:EPISODE
            total_sinr = 0; total_rsrp = 0;
            for t_idx = 1:length(TIMEVECTOR)
                total_sinr = total_sinr + episode_results(1, episode_idx).SINR(t_idx);
                total_rsrp = total_rsrp + episode_results(1, episode_idx).RSRP(t_idx);
            end
            avg_sinr = total_sinr / length(TIMEVECTOR);
            avg_rsrp = total_rsrp / length(TIMEVECTOR);
            MASTER_SINR(episode_idx, ue_idx) = avg_sinr;
            MASTER_RSRP(episode_idx, ue_idx) = avg_rsrp;
            MASTER_UHO(episode_idx, ue_idx)  = episode_results(1, episode_idx).UHO;
            MASTER_RLF(episode_idx, ue_idx)  = episode_results(1, episode_idx).RLF;
            MASTER_HO(episode_idx, ue_idx)   = episode_results(1, episode_idx).HO;
            MASTER_RBs(episode_idx, ue_idx)  = episode_results(1, episode_idx).RBs;
            MASTER_HOPP(episode_idx, ue_idx) = episode_results(1, episode_idx).HOPP;
            [vho_cnt, vpp_cnt] = compute_vertical_metrics_from_history(histories(1, episode_idx), SAMPLE_TIME, 2.5);
            MASTER_VHO(episode_idx, ue_idx) = vho_cnt;
            MASTER_VHOPP(episode_idx, ue_idx) = vpp_cnt;

            % 直接从 history 中提取该 episode 的平均累计切换时延
            if ~isempty(histories(1, episode_idx).DELAY)
                MASTER_DELAY(episode_idx, ue_idx) = max(histories(1, episode_idx).DELAY);
            else
                MASTER_DELAY(episode_idx, ue_idx) = 0;
            end

            MASTER_HO_ATTEMPT(episode_idx, ue_idx) = debug_stats.ho_attempt / EPISODE;
            MASTER_HO_FAIL(episode_idx, ue_idx) = debug_stats.ho_fail / EPISODE;
            MASTER_VHO_ATTEMPT(episode_idx, ue_idx) = debug_stats.ho_vertical_attempt / EPISODE;
            MASTER_VHO_FAIL(episode_idx, ue_idx) = debug_stats.ho_vertical_fail / EPISODE;
            MASTER_TRIG_DEG(episode_idx, ue_idx) = debug_stats.trig_deg / EPISODE;
            MASTER_TRIG_REC(episode_idx, ue_idx) = debug_stats.trig_rec / EPISODE;
            MASTER_TRIG_PRE(episode_idx, ue_idx) = debug_stats.trig_pre / EPISODE;
            MASTER_RESELECT_EMPTY(episode_idx, ue_idx) = debug_stats.reselect_empty / EPISODE;
            MASTER_RESELECT_STAY(episode_idx, ue_idx) = debug_stats.reselect_stay / EPISODE;
            MASTER_VHO_DELAY(episode_idx, ue_idx) = debug_stats.ho_vertical_delay_ms / EPISODE;
            if ~isempty(histories(1, episode_idx).INTERRUPT_FLAG)
                MASTER_INTERRUPT_RATE(episode_idx, ue_idx) = 100 * mean(histories(1, episode_idx).INTERRUPT_FLAG, 'omitnan');
            else
                MASTER_INTERRUPT_RATE(episode_idx, ue_idx) = 0;
            end

            tos_values = episode_results(1, episode_idx).ToS;
            if isempty(tos_values)
                tos_values = 0;
            end
            if size(tos_values, 1) > 1
                tos_values = tos_values';
            end
            MASTER_ToS = [MASTER_ToS, tos_values]; %#ok<AGROW>
        end

        avg_final_tt_sinr = mean(final_results.final_tt_SINR, 2);
        avg_final_tt_rsrp = mean(final_results.final_tt_RSRP, 2);
        MASTER_RAW_SINR(:, ue_idx) = avg_final_tt_sinr;
        MASTER_RAW_RSRP(:, ue_idx) = avg_final_tt_rsrp;
    end

    folderName = 'MasterResults';
    if ~exist(folderName, 'dir')
        mkdir(folderName);
    end
    matFileName = fullfile(folderName, [Scenario_, '_MASTER_RESULTS_', strategy_name, '_', k_rsrp_str, '_', fading, '.mat']);
    MASTER_SAMPLE_TIME = SAMPLE_TIME;
    MASTER_TOTAL_TIME_S = TIMEVECTOR(end) - TIMEVECTOR(1);
    MASTER_REP_HISTORY = REP_HISTORY;
    save(matFileName, 'MASTER_SINR', 'MASTER_RSRP', 'MASTER_UHO', 'MASTER_RLF', 'MASTER_HO', 'MASTER_HOPP', 'MASTER_VHO', 'MASTER_VHOPP', 'MASTER_DELAY', 'MASTER_VHO_DELAY', 'MASTER_RAW_SINR', 'MASTER_RAW_RSRP', 'MASTER_ToS', 'MASTER_RBs', ...
        'MASTER_HO_ATTEMPT', 'MASTER_HO_FAIL', 'MASTER_VHO_ATTEMPT', 'MASTER_VHO_FAIL', 'MASTER_TRIG_DEG', 'MASTER_TRIG_REC', 'MASTER_TRIG_PRE', 'MASTER_RESELECT_EMPTY', 'MASTER_RESELECT_STAY', 'MASTER_INTERRUPT_RATE', ...
        'MASTER_SAMPLE_TIME', 'MASTER_TOTAL_TIME_S', 'MASTER_REP_HISTORY');
end
toc;
