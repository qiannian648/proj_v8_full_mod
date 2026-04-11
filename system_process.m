% =================================================================
% STIN 速度扫描主流程（论文闭环版）
% Proposed 算法补全为：触发 -> 候选筛选 -> MADM排序 -> 执行门限
% 说明：
% 1) 触发层使用统一链路质量 + 动态双阈值 + 动态TTT + LEO预触发
% 2) 选择层使用 AHP + 熵权 + TOPSIS
% 3) 执行层将“当前网络”纳入比较，避免触发后必然切换
% =================================================================
function [histories, episode_results, final_results, master_histories, debug_stats] = system_process(uex, uey, uedir, EPISODE, TIMEVECTOR, SITE_MOVE, SAMPLE_TIME, option, Offset, TTT)
    run('system_parameter.m');
    global ALG_TYPE AUTO_NUM_UE DEBUG_CTR;

    DEBUG_CTR = struct( ...
        'trig_deg', 0, ...
        'trig_rec', 0, ...
        'trig_pre', 0, ...
        'reselect_empty', 0, ...
        'reselect_stay', 0, ...
        'ho_attempt', 0, ...
        'ho_success', 0, ...
        'ho_fail', 0, ...
        'ho_vertical_attempt', 0, ...
        'ho_vertical_success', 0, ...
        'ho_vertical_fail', 0, ...
        'ho_vertical_delay_ms', 0, ...
        'rlf', 0, ...
        'interrupt_samples', 0, ...
        'total_samples', 0);

    T310 = 1;
    sat = class_SAT();
    ue_array = [class_UE(uex, uey, 0)];

    histories = repmat(class_History(), numel(ue_array), EPISODE);
    episode_results = repmat(class_EpisodeResult(), numel(ue_array), EPISODE);
    sat_histories = repmat(struct('BORE_X', [], 'BORE_Y', []), 1, EPISODE); %#ok<NASGU>

    use_rss = isempty(ALG_TYPE) || ALG_TYPE == 0;
    use_lrst = ~isempty(ALG_TYPE) && ALG_TYPE == 1;
    use_static_madm = ~isempty(ALG_TYPE) && ALG_TYPE == 2;
    use_proposed = ~isempty(ALG_TYPE) && ALG_TYPE == 3;
    ENABLE_HORIZONTAL_HO = false;  % 主实验仅比较垂直切换，避免同网切换混入口径

    % ---------- 与用户数相关的系统负载因子：用于时延/带宽近似 ----------
    if isempty(AUTO_NUM_UE)
        num_ue_effective = numel(UE_x);
    else
        num_ue_effective = AUTO_NUM_UE;
    end
    load_factor = max(0, (num_ue_effective - 20) / 100);

    idx = 1;
    while idx <= EPISODE
        jdx = 1;
        sat = sat.reset_SAT();
        ue_array = RESET_UE(ue_array);

        sat_histories(idx).BORE_X = [sat.BORE_X];
        sat_histories(idx).BORE_Y = [sat.BORE_Y];
        ue_array = UPDATE_UE(sat, ue_array, true, gNB_X, gNB_Y, gNB_TxPW_dBm, gNB_FREQ, k_rsrp);

        while jdx <= length(TIMEVECTOR)
            sat.BORE_Y = sat.BORE_Y + SITE_MOVE;
            current_time = jdx * SAMPLE_TIME;
            sat_histories(idx).BORE_X = [sat_histories(idx).BORE_X; sat.BORE_X];
            sat_histories(idx).BORE_Y = [sat_histories(idx).BORE_Y; sat.BORE_Y];
            ue_array = UPDATE_UE(sat, ue_array, false, gNB_X, gNB_Y, gNB_TxPW_dBm, gNB_FREQ, k_rsrp);

            % UE 线性移动
            for i = 1:numel(ue_array)
                ue_array(i) = ue_array(i).move_linear(UE_SPEED, uedir, SAMPLE_TIME);
            end

            % ---------- 滑动窗口按“当前服务链路统一质量”更新 ----------
            for i = 1:numel(ue_array)
                current_serving_quality = get_unified_quality(ue_array(i), ue_array(i).SERV_NET_TYPE, ue_array(i).SERV_SITE_IDX);
                ue_array(i) = ue_array(i).update_sliding_window(current_serving_quality);
            end

            % ---------- 负载感知切换时延模型（ms） ----------
            LATENCY_gNB_to_gNB = 30  * (1 + 0.45 * load_factor);
            LATENCY_VHO_5G_to_LEO = 120 * (1 + 0.60 * load_factor);
            LATENCY_VHO_LEO_to_5G = 90  * (1 + 0.55 * load_factor);
            LATENCY_LEO_InterBeam = 50 * (1 + 0.50 * load_factor);

            for i = 1:numel(ue_array)
                [~, best_5g_idx_local] = max(ue_array(i).gNB_RSRP);
                [~, best_leo_idx] = max(ue_array(i).RSRP_dBm);
                best_5g_idx = best_5g_idx_local + 1000;

                % ---------- 根据算法类型选择触发参数 ----------
                [serv_quality_avg, ~] = get_serving_quality_state(ue_array(i));
                best_5g_quality = get_unified_quality(ue_array(i), 1, best_5g_idx);
                if ue_array(i).SERV_NET_TYPE == 2
                    current_leo_remaining = estimate_candidate_connection_time(ue_array(i), 2, ue_array(i).SERV_SITE_IDX, UE_SPEED);
                else
                    current_leo_remaining = inf;
                end
                [Q_low_use, Q_high_use, TTT_use, T_pretrigger, allow_pretrigger, min_vho_dwell, recover_margin] = get_algorithm_trigger_params(ue_array(i), use_proposed, LATENCY_VHO_LEO_to_5G);
                can_vertical_retrigger = (ue_array(i).current_serving_time >= min_vho_dwell) || (ue_array(i).HO == 0);

                ue_array(i).DBG_SERV_QUALITY = serv_quality_avg;
                ue_array(i).DBG_QLOW = Q_low_use;
                ue_array(i).DBG_QHIGH = Q_high_use;
                ue_array(i).DBG_TTT_USED = TTT_use;
                ue_array(i).DBG_VOLATILITY = ue_array(i).V_i_t;
                ue_array(i).DBG_LEO_REMAIN = current_leo_remaining;
                ue_array(i).DBG_TRIGGER_CODE = 0;
                ue_array(i).DBG_INTERRUPT_FLAG = 0;

                trigger_type = 'none';
                trigger_ready = false;

                if ue_array(i).SERV_NET_TYPE == 1
                    % ---------- 当前驻留 5G ----------
                    if serv_quality_avg <= Q_low_use && can_vertical_retrigger
                        ue_array(i).TTT_leave_timer = ue_array(i).TTT_leave_timer + SAMPLE_TIME;
                        if ue_array(i).TTT_leave_timer >= TTT_use
                            trigger_type = 'degrade';
                            trigger_ready = true;
                            ue_array(i).DBG_TRIGGER_CODE = 1;
                            DEBUG_CTR.trig_deg = DEBUG_CTR.trig_deg + 1;
                            ue_array(i).TTT_leave_timer = 0;
                        end
                    else
                        ue_array(i).TTT_leave_timer = 0;
                    end
                    ue_array(i).TTT_return_timer = 0;

                else
                    % ---------- 当前驻留 LEO ----------
                    if best_5g_quality >= (Q_high_use + recover_margin) && can_vertical_retrigger
                        ue_array(i).TTT_return_timer = ue_array(i).TTT_return_timer + SAMPLE_TIME;
                        if ue_array(i).TTT_return_timer >= TTT_use
                            trigger_type = 'recover';
                            trigger_ready = true;
                            ue_array(i).DBG_TRIGGER_CODE = 2;
                            DEBUG_CTR.trig_rec = DEBUG_CTR.trig_rec + 1;
                            ue_array(i).TTT_return_timer = 0;
                        end
                    else
                        ue_array(i).TTT_return_timer = 0;
                    end

                    % 仅本文算法启用基于剩余服务时间的预触发
                    if allow_pretrigger && can_vertical_retrigger && ~trigger_ready && current_leo_remaining <= T_pretrigger && best_5g_quality >= 0.34
                        trigger_type = 'pretrigger';
                        trigger_ready = true;
                        ue_array(i).DBG_TRIGGER_CODE = 3;
                        DEBUG_CTR.trig_pre = DEBUG_CTR.trig_pre + 1;
                        ue_array(i).TTT_return_timer = 0;
                    end

                    % 主实验关闭同网 strongest-signal/beam hopping，避免与垂直切换口径混杂
                    if ENABLE_HORIZONTAL_HO
                        current_serving_sat_rsrp = ue_array(i).RSRP_dBm(ue_array(i).SERV_SITE_IDX);
                        if ~trigger_ready
                            if use_rss
                                if ue_array(i).SERV_SITE_IDX ~= best_leo_idx && ue_array(i).RSRP_dBm(best_leo_idx) > current_serving_sat_rsrp + 3
                                    ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), best_leo_idx, LATENCY_LEO_InterBeam);
                                end
                            elseif use_lrst
                                if ue_array(i).SERV_SITE_IDX ~= best_leo_idx && ue_array(i).RSRP_dBm(best_leo_idx) > current_serving_sat_rsrp + 3
                                    [target_idx, latency] = perform_ToS_selection_same_net(ue_array(i), 2, UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_LEO_InterBeam);
                                    ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), target_idx, latency);
                                end
                            end
                        end
                    end

                    ue_array(i).TTT_leave_timer = 0;
                    old_rlf_cnt = ue_array(i).RLF;
                    ue_array(i) = ue_array(i).check_RLF(sat, current_time, T310);
                    if ue_array(i).RLF > old_rlf_cnt
                        DEBUG_CTR.rlf = DEBUG_CTR.rlf + (ue_array(i).RLF - old_rlf_cnt);
                    end
                end

                % ---------- 切换决策 ----------
                if trigger_ready
                    if use_rss
                        [target_net, target_idx, latency] = perform_RSS_selection(ue_array(i), best_5g_idx, best_leo_idx, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G);
                    elseif use_lrst
                        [target_net, target_idx, latency] = perform_ToS_selection(ue_array(i), UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam);
                    elseif use_static_madm
                        [target_net, target_idx, latency] = perform_MADM_selection(ue_array(i), UE_SPEED, trigger_type, ...
                            LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam, num_ue_effective, false);
                    else
                        [target_net, target_idx, latency] = perform_MADM_selection(ue_array(i), UE_SPEED, trigger_type, ...
                            LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam, num_ue_effective, true);
                    end
                    ue_array(i) = apply_handover_if_needed(ue_array(i), target_net, target_idx, latency);
                else
                    % 主实验关闭 5G 同网 strongest-signal 切换，保持三算法比较口径一致
                    if ENABLE_HORIZONTAL_HO && ue_array(i).SERV_NET_TYPE == 1
                        current_serving_rsrp = ue_array(i).gNB_RSRP(ue_array(i).SERV_SITE_IDX - 1000);
                        if use_rss
                            if ue_array(i).SERV_SITE_IDX ~= best_5g_idx && ue_array(i).gNB_RSRP(best_5g_idx_local) > current_serving_rsrp + 3
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), best_5g_idx, LATENCY_gNB_to_gNB);
                            end
                        elseif use_lrst
                            if ue_array(i).SERV_SITE_IDX ~= best_5g_idx && ue_array(i).gNB_RSRP(best_5g_idx_local) > current_serving_rsrp + 3
                                [target_idx, latency] = perform_ToS_selection_same_net(ue_array(i), 1, UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_LEO_InterBeam);
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), target_idx, latency);
                            end
                        end
                    end
                end

                ue_array(i) = ue_array(i).update_throughput();
            end

            for i = 1:numel(ue_array)
                if ue_array(i).last_site_idx ~= ue_array(i).SERV_SITE_IDX
                    ue_array(i).current_serving_start_time = current_time;
                    ue_array(i).last_site_idx = ue_array(i).SERV_SITE_IDX;
                end
                ue_array(i).current_serving_time = current_time - ue_array(i).current_serving_start_time;
                ue_array(i).DBG_INTERRUPT_FLAG = evaluate_interrupt_flag(ue_array(i));
                DEBUG_CTR.interrupt_samples = DEBUG_CTR.interrupt_samples + ue_array(i).DBG_INTERRUPT_FLAG;
                DEBUG_CTR.total_samples = DEBUG_CTR.total_samples + 1;
                histories(i, idx) = histories(i, idx).update(ue_array(i));
            end

            jdx = jdx + 1;
        end

        for i = 1:numel(ue_array)
            episode_results(i, idx) = episode_results(i, idx).calculate_average(histories(i, idx), SAMPLE_TIME);
        end
        idx = idx + 1;
    end

    master_histories = class_History();
    master_histories.RSRP_dBm = mean(cat(3, histories(:,:).RSRP_dBm), 3, 'omitnan');
    master_histories.LOSS = mean(cat(3, histories(:,:).LOSS), 3, 'omitnan');
    final_results = repmat(class_FinalResult(), numel(ue_array), 1);
    for i = 1:numel(ue_array)
        final_results(i) = final_results(i).calculate_final_average(episode_results(i, :));
    end
    debug_stats = DEBUG_CTR;
end

function ue_array = RESET_UE(ue_array)
    for i = 1:numel(ue_array)
        ue_array(i).LOC_X = ue_array(i).initial_LOC_X;
        ue_array(i).LOC_Y = ue_array(i).initial_LOC_Y;
        ue_array(i).HO = 0;
        ue_array(i).RBs = 0;
        ue_array(i).HOPP = 0;
        ue_array(i).RLF = 0;
        ue_array(i).Total_HO_Latency = 0;
        ue_array(i).DELAY = 0;
        ue_array(i).TTT_leave_timer = 0;
        ue_array(i).TTT_return_timer = 0;
        ue_array(i).RSRP_WINDOW_5G = [];
        ue_array(i).V_i_t = 0;
        ue_array(i).current_serving_start_time = 0;
        ue_array(i).current_serving_time = 0;
        ue_array(i).last_site_idx = 0;
        ue_array(i).rlf_instance = [];
        ue_array(i).rlf_indicator = 0;
        ue_array(i).rlf_timer = 0;
        ue_array(i).handover = class_Handover(ue_array(i).SERV_SITE_IDX);
        ue_array(i).SERV_NET_TYPE = 1;
        ue_array(i).SERV_SITE_IDX = 1001;
    end
end

function ue_array = UPDATE_UE(sat, ue_array, is_initial, gNB_X, gNB_Y, gNB_TxPW_dBm, gNB_FREQ, k_rsrp)
    num_ues = numel(ue_array);
    for i = 1:num_ues
        ue_array(i) = ue_array(i).update_5g_signal(gNB_X, gNB_Y, gNB_TxPW_dBm, gNB_FREQ);
        if is_initial
            [~, best_5g_idx] = max(ue_array(i).gNB_RSRP);
            ue_array(i) = ue_array(i).update_serv_site_idx(sat.BORE_X, sat.BORE_Y);
            ue_array(i).SERV_NET_TYPE = 1;
            ue_array(i).SERV_SITE_IDX = best_5g_idx + 1000;
        end
        [distances, angles, elevs] = GET_DIS_ANG(sat.BORE_X, sat.BORE_Y, sat.ALTITUDE, ue_array(i).LOC_X, ue_array(i).LOC_Y, ue_array(i).ALTITUDE);
        ue_array(i) = ue_array(i).update_env(distances, angles, elevs);
        ue_array(i) = ue_array(i).update_loss();
        ue_array(i) = ue_array(i).update_aggain(sat.TX_GAIN);
        ue_array(i) = ue_array(i).update_ml(sat.BORE_X, sat.BORE_Y);
        ue_array(i) = ue_array(i).update_rsrp(sat.TXPW_dBm);
        ue_array(i) = ue_array(i).update_intf_total_all_cells();
        ue_array(i) = ue_array(i).update_xp(sat.BORE_X);
        ue_array(i) = ue_array(i).set_filter_coeff(k_rsrp);
        ue_array(i) = ue_array(i).update_rsrp(sat.TXPW_dBm);
        ue_array(i) = ue_array(i).update_rsrp_filtered();
    end
end

function ue = apply_handover_if_needed(ue, target_net, target_idx, latency)
    global DEBUG_CTR;
    if target_net == ue.SERV_NET_TYPE && target_idx == ue.SERV_SITE_IDX
        return;
    end
    is_vertical = (target_net ~= ue.SERV_NET_TYPE);
    DEBUG_CTR.ho_attempt = DEBUG_CTR.ho_attempt + 1;
    if is_vertical
        DEBUG_CTR.ho_vertical_attempt = DEBUG_CTR.ho_vertical_attempt + 1;
    end
    if ~is_valid_target(ue, target_net, target_idx)
        DEBUG_CTR.ho_fail = DEBUG_CTR.ho_fail + 1;
        if is_vertical
            DEBUG_CTR.ho_vertical_fail = DEBUG_CTR.ho_vertical_fail + 1;
        end
        ue.PACKET_LOSS = ue.PACKET_LOSS + 1;
        return;
    end
    ue.SERV_NET_TYPE = target_net;
    ue.SERV_SITE_IDX = target_idx;
    ue.HO = ue.HO + 1;
    ue.RBs = ue.RBs + 9;
    ue.Total_HO_Latency = ue.Total_HO_Latency + latency;
    ue.DELAY = ue.Total_HO_Latency;
    DEBUG_CTR.ho_success = DEBUG_CTR.ho_success + 1;
    if is_vertical
        DEBUG_CTR.ho_vertical_success = DEBUG_CTR.ho_vertical_success + 1;
        DEBUG_CTR.ho_vertical_delay_ms = DEBUG_CTR.ho_vertical_delay_ms + latency;
    end
end

function ue = apply_same_network_handover_if_needed(ue, target_idx, latency)
    global DEBUG_CTR;
    if target_idx == ue.SERV_SITE_IDX
        return;
    end
    DEBUG_CTR.ho_attempt = DEBUG_CTR.ho_attempt + 1;
    if ~is_valid_target(ue, ue.SERV_NET_TYPE, target_idx)
        DEBUG_CTR.ho_fail = DEBUG_CTR.ho_fail + 1;
        ue.PACKET_LOSS = ue.PACKET_LOSS + 1;
        return;
    end
    ue.SERV_SITE_IDX = target_idx;
    ue.HO = ue.HO + 1;
    ue.RBs = ue.RBs + 9;
    ue.Total_HO_Latency = ue.Total_HO_Latency + latency;
    ue.DELAY = ue.Total_HO_Latency;
    DEBUG_CTR.ho_success = DEBUG_CTR.ho_success + 1;
end

function ok = is_valid_target(ue, target_net, target_idx)
    if target_net == 1
        idx = target_idx - 1000;
        ok = idx >= 1 && idx <= numel(ue.gNB_RSRP) && ue.gNB_RSRP(idx) >= -112;
    else
        ok = target_idx >= 1 && target_idx <= numel(ue.ENV_ELEV) && ue.ENV_ELEV(target_idx) >= 3 && ue.RSRP_dBm(target_idx) >= -120;
    end
end

function [target_net_type, target_site_idx, ho_latency] = perform_RSS_selection(ue, best_5g_idx, best_leo_idx, L_5g_leo, L_leo_5g)
    if ue.SERV_NET_TYPE == 1
        target_net_type = 2;
        target_site_idx = best_leo_idx;
        ho_latency = L_5g_leo;
    else
        target_net_type = 1;
        target_site_idx = best_5g_idx;
        ho_latency = L_leo_5g;
    end
end

function [target_net_type, target_site_idx, ho_latency] = perform_ToS_selection(ue, UE_SPEED, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo)
    if ue.SERV_NET_TYPE == 1
        target_net_type = 2;
        [target_site_idx, ~] = select_best_leo_by_tos(ue);
        ho_latency = L_5g_leo;
    else
        target_net_type = 1;
        [target_site_idx, ~] = select_best_5g_by_tos(ue, UE_SPEED);
        ho_latency = L_leo_5g;
    end
end

function [target_site_idx, ho_latency] = perform_ToS_selection_same_net(ue, current_net_type, UE_SPEED, L_5g_5g, L_leo_leo)
    if current_net_type == 1
        [target_site_idx, ~] = select_best_5g_by_tos(ue, UE_SPEED);
        ho_latency = L_5g_5g;
    else
        [target_site_idx, ~] = select_best_leo_by_tos(ue);
        ho_latency = L_leo_leo;
    end
end

function [best_idx, best_tos] = select_best_5g_by_tos(ue, UE_SPEED)
    [~, idx_5g] = sort(ue.gNB_RSRP, 'descend');
    cand = idx_5g(1:min(3, numel(idx_5g)));
    cov_radius_5g = 1500;
    speed_ref = max(UE_SPEED, 1);
    tos_vals = zeros(size(cand));
    for k = 1:numel(cand)
        rem_dist = max(50, cov_radius_5g - ue.gNB_DIS(cand(k)));
        tos_vals(k) = rem_dist / speed_ref;
        if cand(k) + 1000 == ue.SERV_SITE_IDX
            tos_vals(k) = tos_vals(k) + 1.0;
        end
    end
    [best_tos, pos] = max(tos_vals);
    best_idx = cand(pos) + 1000;
end

function [best_idx, best_tos] = select_best_leo_by_tos(ue)
    [~, idx_leo] = sort(ue.RSRP_dBm, 'descend');
    cand = idx_leo(1:min(3, numel(idx_leo)));
    tos_vals = zeros(size(cand));
    for k = 1:numel(cand)
        tos_vals(k) = estimate_candidate_connection_time(ue, 2, cand(k), 0);
        if cand(k) == ue.SERV_SITE_IDX
            tos_vals(k) = tos_vals(k) + 1.0;
        end
    end
    [best_tos, pos] = max(tos_vals);
    best_idx = cand(pos);
end

function [target_net_type, target_site_idx, ho_latency] = perform_MADM_selection(ue, UE_SPEED, trigger_type, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo, num_ue_effective, use_dynamic_mode)
    % ---------- 候选集合：top-3 5G + top-3 LEO + 当前服务网络 ----------
    [~, idx_5g] = sort(ue.gNB_RSRP, 'descend');
    [~, idx_leo] = sort(ue.RSRP_dBm, 'descend');

    cand_5g = reshape(idx_5g(1:min(3, numel(idx_5g))), 1, []);
    cand_leo = reshape(idx_leo(1:min(3, numel(idx_leo))), 1, []);

    if ue.SERV_NET_TYPE == 1
        serv5 = ue.SERV_SITE_IDX - 1000;
        if serv5 >= 1 && serv5 <= numel(ue.gNB_RSRP)
            cand_5g = unique([serv5, cand_5g], 'stable');
        end
    else
        servL = ue.SERV_SITE_IDX;
        if servL >= 1 && servL <= numel(ue.RSRP_dBm)
            cand_leo = unique([servL, cand_leo], 'stable');
        end
    end

    candidates = struct('net_type', {}, 'site_idx', {}, 'quality', {}, 'delay', {}, 'bandwidth', {}, 'con_time', {}, 'is_current', {});

    % ---------- 5G 候选 ----------
    for c = 1:numel(cand_5g)
        idx = cand_5g(c);
        site_idx = idx + 1000;
        q = get_unified_quality(ue, 1, site_idx);
        d_ms = estimate_handover_latency(ue.SERV_NET_TYPE, 1, ue.SERV_SITE_IDX, site_idx, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo);
        b_mbps = estimate_available_bandwidth(ue, 1, site_idx, num_ue_effective);
        t_con = estimate_candidate_connection_time(ue, 1, site_idx, UE_SPEED);
        candidates(end+1) = build_candidate(1, site_idx, q, d_ms, b_mbps, t_con, ue); %#ok<AGROW>
    end

    % ---------- LEO 候选 ----------
    for c = 1:numel(cand_leo)
        idx = cand_leo(c);
        q = get_unified_quality(ue, 2, idx);
        d_ms = estimate_handover_latency(ue.SERV_NET_TYPE, 2, ue.SERV_SITE_IDX, idx, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo);
        b_mbps = estimate_available_bandwidth(ue, 2, idx, num_ue_effective);
        t_con = estimate_candidate_connection_time(ue, 2, idx, UE_SPEED);
        candidates(end+1) = build_candidate(2, idx, q, d_ms, b_mbps, t_con, ue); %#ok<AGROW>
    end

    % ---------- 去重 ----------
    candidates = unique_candidates(candidates);

    % ---------- 候选可行性筛选 ----------
    Tsw_sec = 0.15;
    feasible = false(1, numel(candidates));
    for n = 1:numel(candidates)
        feasible(n) = is_candidate_feasible(ue, candidates(n), Tsw_sec);
    end

    feasible_candidates = candidates(feasible);
    if isempty(feasible_candidates)
        global DEBUG_CTR;
        DEBUG_CTR.reselect_empty = DEBUG_CTR.reselect_empty + 1;
        target_net_type = ue.SERV_NET_TYPE;
        target_site_idx = ue.SERV_SITE_IDX;
        ho_latency = 0;
        return;
    end

    % ---------- 构造决策矩阵 X = [Q, D, B, Tcon] ----------
    X = zeros(numel(feasible_candidates), 4);
    for n = 1:numel(feasible_candidates)
        X(n, :) = [feasible_candidates(n).quality, feasible_candidates(n).delay, feasible_candidates(n).bandwidth, feasible_candidates(n).con_time];
    end

    % ---------- 权重构造：Static-MADM 使用固定权重；本文算法使用动态组合权重 ----------
    R = minmax_normalize_matrix(X, [1 0 1 1]);
    if nargin >= 9 && ~use_dynamic_mode
        W = [0.25, 0.25, 0.25, 0.25];
    else
        W_sub = ahp_subjective_weights(trigger_type);
        W_obj = entropy_weights(R);
        alpha_weight = get_dynamic_alpha(trigger_type);
        W = alpha_weight * W_sub + (1 - alpha_weight) * W_obj;
        W = W / sum(W);
    end

    % ---------- TOPSIS 排序 ----------
    V = R .* W;
    V_pos = [max(V(:,1)), min(V(:,2)), max(V(:,3)), max(V(:,4))];
    V_neg = [min(V(:,1)), max(V(:,2)), min(V(:,3)), min(V(:,4))];
    D_pos = sqrt(sum((V - V_pos).^2, 2));
    D_neg = sqrt(sum((V - V_neg).^2, 2));
    C_scores = D_neg ./ (D_pos + D_neg + 1e-9);

    % ---------- 当前网络参与最终收益比较 ----------
    current_pos = find([feasible_candidates.is_current], 1, 'first');
    if isempty(current_pos)
        current_score = -Inf;
    else
        current_score = C_scores(current_pos);
    end

    [best_score, best_pos] = max(C_scores);
    best_cand = feasible_candidates(best_pos);

    if nargin >= 9 && ~use_dynamic_mode
        if best_cand.net_type ~= ue.SERV_NET_TYPE
            switch_penalty = 0.010;
            Delta_exec = 0.018;
        else
            switch_penalty = 0.0;
            Delta_exec = 0.008;
        end
    else
        if best_cand.net_type ~= ue.SERV_NET_TYPE
            if ue.SERV_NET_TYPE == 2 && best_cand.net_type == 1
                switch_penalty = 0.030; % LEO -> 5G 回切更保守，抑制回跳
                Delta_exec = 0.040;
            else
                switch_penalty = 0.012; % 5G -> LEO 允许更及时的保障性切换
                Delta_exec = 0.022;
            end
        else
            switch_penalty = 0.0;
            Delta_exec = 0.010;
        end
    end
    best_effective_score = best_score - switch_penalty;
    T_guard = 0.25;
    current_is_feasible = isfinite(current_score);
    gain_enough = (best_effective_score - current_score) >= Delta_exec;
    time_enough = best_cand.con_time >= (Tsw_sec + T_guard);

    if (~current_is_feasible) || (~best_cand.is_current && gain_enough && time_enough)
        target_net_type = best_cand.net_type;
        target_site_idx = best_cand.site_idx;
        ho_latency = best_cand.delay;
    else
        global DEBUG_CTR;
        DEBUG_CTR.reselect_stay = DEBUG_CTR.reselect_stay + 1;
        target_net_type = ue.SERV_NET_TYPE;
        target_site_idx = ue.SERV_SITE_IDX;
        ho_latency = 0;
    end
end

function q = get_unified_quality(ue, net_type, site_idx)
    if net_type == 1
        idx = site_idx - 1000;
        if idx < 1 || idx > numel(ue.gNB_RSRP)
            q = 0;
            return;
        end
        rsrp_dbm = ue.gNB_RSRP(idx);
        serv_mW = 10^(rsrp_dbm/10);
        intf_mW = max(sum(10.^(ue.gNB_RSRP/10)) - serv_mW, 0);
        sinr_db = 10 * log10(serv_mW / (intf_mW + ue.NOISE_mwatt));
        p_norm = clip01((rsrp_dbm + 120) / 50);   % [-120, -70] -> [0,1]
        s_norm = clip01((sinr_db + 10) / 35);     % [-10, 25]  -> [0,1]
    else
        idx = site_idx;
        if idx < 1 || idx > numel(ue.RSRP_dBm)
            q = 0;
            return;
        end
        rsrp_dbm = ue.RSRP_dBm(idx);
        sinr_db = ue.SINR(idx);
        p_norm = clip01((rsrp_dbm + 125) / 35);   % [-125, -90] -> [0,1]
        s_norm = clip01((sinr_db + 8) / 23);      % [-8, 15]    -> [0,1]
    end
    q = 0.55 * p_norm + 0.45 * s_norm;
end

function [serv_quality_avg, serv_quality_inst] = get_serving_quality_state(ue)
    serv_quality_inst = get_unified_quality(ue, ue.SERV_NET_TYPE, ue.SERV_SITE_IDX);
    if isempty(ue.RSRP_WINDOW_5G)
        serv_quality_avg = serv_quality_inst;
    else
        serv_quality_avg = mean(ue.RSRP_WINDOW_5G, 'omitnan');
    end
end

function [Q_low_dynamic, Q_high_dynamic, TTT_dynamic] = get_dynamic_trigger_params(ue)
    [serv_quality_avg, ~] = get_serving_quality_state(ue); %#ok<NASGU>
    sigma_ref = 0.04;
    sigma_max = 0.15;
    DeltaQ_max = 0.06;
    DeltaQ = DeltaQ_max * clip01((ue.V_i_t - sigma_ref) / max(sigma_max - sigma_ref, 1e-9));

    if ue.SERV_NET_TYPE == 1
        Q_low_base = 0.52;
    else
        Q_low_base = 0.45;
    end
    % 高阈值主要用于“LEO -> 5G 恢复触发”，因此统一采用 5G 回切门限
    Q_high_base = 0.52;

    Q_low_dynamic = clip01(Q_low_base - DeltaQ);
    Q_high_dynamic = clip01(Q_high_base + DeltaQ);

    TTT_base = 0.30;
    k_ttt = 2.0;
    TTT_dynamic = min(max(TTT_base + k_ttt * ue.V_i_t, 0.20), 0.90);
end

function [Q_low_use, Q_high_use, TTT_use, T_pretrigger, allow_pretrigger, min_vho_dwell, recover_margin] = get_algorithm_trigger_params(ue, use_proposed, latency_leo_to_5g_ms)
    if use_proposed
        [Q_low_use, Q_high_use, TTT_use] = get_dynamic_trigger_params(ue);
        if ue.SERV_NET_TYPE == 1
            Q_low_use = max(0.42, Q_low_use - 0.03); % 离开5G更谨慎，避免无必要垂直切换
            Q_high_use = Q_high_use + 0.02;
        else
            Q_high_use = Q_high_use + 0.04;        % 返回5G门限抬高，缓解回切偏置
        end
        TTT_use = min(max(TTT_use + 0.10, 0.35), 1.20);
        T_pretrigger = max(0.8, latency_leo_to_5g_ms/1000 + 0.10);
        allow_pretrigger = true;
        min_vho_dwell = 3.0;
        recover_margin = 0.03;
    else
        % 基线算法采用固定门限 + 固定TTT，不使用预触发
        if ue.SERV_NET_TYPE == 1
            Q_low_use = 0.46;
        else
            Q_low_use = 0.40;
        end
        Q_high_use = 0.50;
        TTT_use = 0.30;
        T_pretrigger = inf;
        allow_pretrigger = false;
        min_vho_dwell = 0.0;
        recover_margin = 0.0;
    end
end

function cand = build_candidate(net_type, site_idx, quality, delay, bandwidth, con_time, ue)
    cand.net_type = net_type;
    cand.site_idx = site_idx;
    cand.quality = quality;
    cand.delay = delay;
    cand.bandwidth = bandwidth;
    cand.con_time = con_time;
    cand.is_current = (net_type == ue.SERV_NET_TYPE) && (site_idx == ue.SERV_SITE_IDX);
end

function candidates = unique_candidates(candidates)
    if isempty(candidates)
        return;
    end
    keep = true(1, numel(candidates));
    for i = 1:numel(candidates)
        if ~keep(i)
            continue;
        end
        for j = i+1:numel(candidates)
            if candidates(i).net_type == candidates(j).net_type && candidates(i).site_idx == candidates(j).site_idx
                keep(j) = false;
            end
        end
    end
    candidates = candidates(keep);
end

function feasible = is_candidate_feasible(ue, cand, Tsw_sec)
    if cand.net_type == 1
        idx = cand.site_idx - 1000;
        feasible = cand.quality >= 0.16 && ...
                   idx >= 1 && idx <= numel(ue.gNB_RSRP) && ...
                   ue.gNB_RSRP(idx) >= -112 && ...
                   cand.delay <= 250 && ...
                   cand.bandwidth >= 4 && ...
                   cand.con_time >= Tsw_sec;
    else
        idx = cand.site_idx;
        feasible = cand.quality >= 0.16 && ...
                   idx >= 1 && idx <= numel(ue.RSRP_dBm) && ...
                   ue.ENV_ELEV(idx) >= 3 && ...
                   ue.RSRP_dBm(idx) >= -120 && ...
                   cand.delay <= 250 && ...
                   cand.bandwidth >= 2 && ...
                   cand.con_time >= Tsw_sec;
    end
end

function d_ms = estimate_handover_latency(current_net, target_net, current_idx, target_idx, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo)
    if current_net == target_net
        if current_idx == target_idx
            d_ms = 0;
        elseif target_net == 1
            d_ms = L_5g_5g;
        else
            d_ms = L_leo_leo;
        end
    else
        if current_net == 1 && target_net == 2
            d_ms = L_5g_leo;
        else
            d_ms = L_leo_5g;
        end
    end
end

function b_mbps = estimate_available_bandwidth(ue, net_type, site_idx, num_ue_effective)
    load_penalty = 0.12 * max(num_ue_effective - 20, 0);
    if net_type == 1
        idx = site_idx - 1000;
        if idx < 1 || idx > numel(ue.gNB_DIS)
            b_mbps = 8;
            return;
        end
        dist_penalty = 0.03 * min(ue.gNB_DIS(idx), 1500);
        b_mbps = max(8, 120 - load_penalty - dist_penalty);
    else
        idx = site_idx;
        if idx < 1 || idx > numel(ue.ENV_ELEV)
            b_mbps = 5;
            return;
        end
        elev_bonus = 0.8 * max(0, ue.ENV_ELEV(idx) - 5);
        b_mbps = max(5, 45 - 0.06 * max(num_ue_effective - 20, 0) + elev_bonus);
    end
end

function t_con = estimate_candidate_connection_time(ue, net_type, site_idx, UE_SPEED)
    if net_type == 1
        idx = site_idx - 1000;
        if idx < 1 || idx > numel(ue.gNB_DIS)
            t_con = 0;
            return;
        end
        cov_radius_5g = 1200;
        speed_ref = max(UE_SPEED, 0.5);
        rem_dist = max(20, cov_radius_5g - min(cov_radius_5g, ue.gNB_DIS(idx)));
        t_con = rem_dist / speed_ref;
    else
        idx = site_idx;
        if idx < 1 || idx > numel(ue.ENV_ELEV)
            t_con = 0;
            return;
        end
        min_elev = 3;
        elev_margin = max(0, ue.ENV_ELEV(idx) - min_elev);
        t_con = max(0.3, 1.2 * elev_margin);
    end
end

function W = ahp_subjective_weights(trigger_type)
    switch lower(trigger_type)
        case 'recover'
            A = [1   1   3   1;
                 1   1   3   1;
                 1/3 1/3 1   1/2;
                 1   1   2   1];
        case 'pretrigger'
            A = [1   1/2 2   1/2;
                 2   1   3   1;
                 1/2 1/3 1   1/3;
                 2   1   3   1];
        otherwise % degrade
            A = [1   3   4   2;
                 1/3 1   2   1;
                 1/4 1/2 1   1/2;
                 1/2 1   2   1];
    end
    [V, D] = eig(A);
    [~, idx] = max(real(diag(D)));
    w = real(V(:, idx));
    w = abs(w) / sum(abs(w));
    W = w(:)';
end

function alpha = get_dynamic_alpha(trigger_type)
    switch lower(trigger_type)
        case 'recover'
            alpha = 0.65;
        case 'pretrigger'
            alpha = 0.25;
        otherwise
            alpha = 0.35;
    end
end

function R = minmax_normalize_matrix(X, is_benefit)
    R = zeros(size(X));
    for j = 1:size(X, 2)
        cmin = min(X(:, j));
        cmax = max(X(:, j));
        if abs(cmax - cmin) < 1e-9
            R(:, j) = 1;
        else
            if is_benefit(j)
                R(:, j) = (X(:, j) - cmin) / (cmax - cmin);
            else
                R(:, j) = (cmax - X(:, j)) / (cmax - cmin);
            end
        end
    end
    R = R + 1e-9;
end

function W_obj = entropy_weights(R)
    P = R ./ (sum(R, 1) + 1e-12);
    m = size(R, 1);
    E = -(1 / log(max(m, 2))) * sum(P .* log(P + 1e-12), 1);
    D = 1 - E;
    if sum(D) < 1e-12
        W_obj = ones(1, size(R, 2)) / size(R, 2);
    else
        W_obj = D / sum(D);
    end
end


function flag = evaluate_interrupt_flag(ue)
    % 通信中断定义：当前服务链路已无法维持最小接入质量，且在候选网络中不存在可在短时内恢复业务的替代链路。
    serv_q = get_unified_quality(ue, ue.SERV_NET_TYPE, ue.SERV_SITE_IDX);
    if ue.SERV_NET_TYPE == 1
        idx = ue.SERV_SITE_IDX - 1000;
        current_valid = idx >= 1 && idx <= numel(ue.gNB_RSRP) && ue.gNB_RSRP(idx) >= -113 && serv_q >= 0.14;
    else
        idx = ue.SERV_SITE_IDX;
        current_valid = idx >= 1 && idx <= numel(ue.RSRP_dBm) && ue.ENV_ELEV(idx) >= 4 && ue.RSRP_dBm(idx) >= -119 && serv_q >= 0.14;
    end

    alt_q = [];
    for ii = 1:numel(ue.gNB_RSRP)
        if ~(ue.SERV_NET_TYPE == 1 && (1000 + ii) == ue.SERV_SITE_IDX)
            alt_q(end+1) = get_unified_quality(ue, 1, 1000 + ii); %#ok<AGROW>
        end
    end
    for ii = 1:numel(ue.RSRP_dBm)
        if ii <= numel(ue.ENV_ELEV) && ue.ENV_ELEV(ii) >= 4 && ~(ue.SERV_NET_TYPE == 2 && ii == ue.SERV_SITE_IDX)
            alt_q(end+1) = get_unified_quality(ue, 2, ii); %#ok<AGROW>
        end
    end

    if isempty(alt_q)
        best_alt_q = 0;
    else
        best_alt_q = max(alt_q);
    end
    backup_available = best_alt_q >= 0.24;
    flag = double((~current_valid) && (~backup_available));
end


function [serv_q, qlow, qhigh] = get_trigger_snapshot(ue, use_proposed)
    [serv_q, ~] = get_serving_quality_state(ue);
    if use_proposed
        [qlow, qhigh, ~, ~, ~, ~, ~] = get_algorithm_trigger_params(ue, true, 90);
    else
        [qlow, qhigh, ~, ~, ~, ~, ~] = get_algorithm_trigger_params(ue, false, 90);
    end
end

function y = clip01(x)
    y = min(max(x, 0), 1);
end
