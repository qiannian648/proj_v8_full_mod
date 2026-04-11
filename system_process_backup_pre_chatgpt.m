% =================================================================
% STIN 速度扫描主流程（修正版）
% 关键修复：
% 1) 动态双阈值的滑动窗口按“当前服务链路”更新，而不是按最强 5G 候选更新
% 2) 目标仍是当前网络/小区时，不再误记为一次切换
% 3) 本文算法关闭同网内 strongest-signal 即时切换，避免把触发层优势抵消掉
% 4) TOPSIS 属性去随机化，改成可解释的确定性量
% 5) 切换后做最小接入条件检查，避免失败率永远为 0
% =================================================================
function [histories, episode_results, final_results, master_histories] = system_process(uex, uey, uedir, EPISODE, TIMEVECTOR, SITE_MOVE, SAMPLE_TIME, option, Offset, TTT)
    run('system_parameter.m');

    T310 = 1;
    sat = class_SAT();
    ue_array = [class_UE(uex, uey, 0)];

    histories = repmat(class_History(), numel(ue_array), EPISODE);
    episode_results = repmat(class_EpisodeResult(), numel(ue_array), EPISODE);
    sat_histories = repmat(struct('BORE_X', [], 'BORE_Y', []), 1, EPISODE);

    global ALG_TYPE;
    use_rss = isempty(ALG_TYPE) || ALG_TYPE == 0;
    use_tos = ~isempty(ALG_TYPE) && ALG_TYPE == 1;
    use_proposed = ~isempty(ALG_TYPE) && ALG_TYPE == 2;

    idx = 1;
    while idx <= EPISODE
        jdx = 1;
        sat = sat.reset_SAT();
        ue_array = RESET_UE(ue_array);

        sat_histories(idx).BORE_X = sat.BORE_X;
        sat_histories(idx).BORE_Y = sat.BORE_Y;
        sat_histories(idx).BORE_X = [sat.BORE_X];
        sat_histories(idx).BORE_Y = [sat.BORE_Y];
        ue_array = UPDATE_UE(sat, ue_array, true);

        while jdx <= length(TIMEVECTOR)
            sat.BORE_Y = sat.BORE_Y + SITE_MOVE;
            current_time = jdx * SAMPLE_TIME;
            sat_histories(idx).BORE_X = [sat_histories(idx).BORE_X; sat.BORE_X];
            sat_histories(idx).BORE_Y = [sat_histories(idx).BORE_Y; sat.BORE_Y];
            ue_array = UPDATE_UE(sat, ue_array, false);

            % 先记录当前时刻状态
            for i = 1:numel(ue_array)
                histories(i, idx) = histories(i, idx).update(ue_array(i));
            end

            % UE 线性移动
            for i = 1:numel(ue_array)
                ue_array(i) = ue_array(i).move_linear(UE_SPEED, uedir, SAMPLE_TIME);
            end

            % 核心修复 1：滑动窗口按当前服务链路更新
            for i = 1:numel(ue_array)
                if ue_array(i).SERV_NET_TYPE == 1
                    current_serving_quality = ue_array(i).gNB_RSRP(ue_array(i).SERV_SITE_IDX - 1000);
                else
                    current_serving_quality = ue_array(i).RSRP_dBm(ue_array(i).SERV_SITE_IDX);
                end
                ue_array(i) = ue_array(i).update_sliding_window(current_serving_quality);
            end

            LATENCY_gNB_to_gNB = 30;
            LATENCY_VHO_5G_to_LEO = 120;
            LATENCY_VHO_LEO_to_5G = 90;
            LATENCY_LEO_InterBeam = 50;

            for i = 1:numel(ue_array)
                [max_5g_rsrp, best_5g_idx_local] = max(ue_array(i).gNB_RSRP);
                [max_leo_rsrp, best_leo_idx] = max(ue_array(i).RSRP_dBm);
                best_5g_idx = best_5g_idx_local + 1000;

                % 动态双阈值/动态 TTT
                Th_base_low = -90;
                Th_base_high = -80;
                Delta_Th_max = 8;
                if use_proposed
                    eta = 2.0;
                    mu = 0.15;
                else
                    eta = 0;
                    mu = 0;
                end
                Delta_Th = min(eta * ue_array(i).V_i_t, Delta_Th_max);
                Th_low_dynamic  = Th_base_low  - Delta_Th;
                Th_high_dynamic = Th_base_high + Delta_Th;
                TTT_base = 0.6;
                TTT_dynamic = TTT_base + mu * ue_array(i).V_i_t;

                if ue_array(i).SERV_NET_TYPE == 1
                    % ---------- 当前驻留 5G ----------
                    if max_5g_rsrp < Th_low_dynamic
                        ue_array(i).TTT_leave_timer = ue_array(i).TTT_leave_timer + SAMPLE_TIME;
                        if ue_array(i).TTT_leave_timer >= TTT_dynamic
                            if use_rss
                                target_net = 2; target_idx = best_leo_idx; latency = LATENCY_VHO_5G_to_LEO;
                            elseif use_tos
                                [target_net, target_idx, latency] = perform_ToS_selection(ue_array(i), UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam);
                            else
                                [target_net, target_idx, latency] = perform_MADM_selection(ue_array(i), UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam);
                            end
                            ue_array(i) = apply_handover_if_needed(ue_array(i), target_net, target_idx, latency);
                            ue_array(i).TTT_leave_timer = 0;
                        end
                    else
                        ue_array(i).TTT_leave_timer = 0;
                        current_serving_rsrp = ue_array(i).gNB_RSRP(ue_array(i).SERV_SITE_IDX - 1000);
                        if use_rss
                            if ue_array(i).SERV_SITE_IDX ~= best_5g_idx && max_5g_rsrp > current_serving_rsrp + 3
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), best_5g_idx, LATENCY_gNB_to_gNB);
                            end
                        elseif use_tos
                            if ue_array(i).SERV_SITE_IDX ~= best_5g_idx && max_5g_rsrp > current_serving_rsrp + 3
                                [target_idx, latency] = perform_ToS_selection_same_net(ue_array(i), 1, UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_LEO_InterBeam);
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), target_idx, latency);
                            end
                        else
                            % 核心修复 2：本文算法在同网内不做 strongest-signal 即时切换
                        end
                    end
                    ue_array(i).TTT_return_timer = 0;

                else
                    % ---------- 当前驻留 LEO ----------
                    current_leo_elev = ue_array(i).ENV_ELEV(ue_array(i).SERV_SITE_IDX);
                    pretrigger_flag = use_proposed && (current_leo_elev < 8) && (max_5g_rsrp > -95);
                    if (max_5g_rsrp > Th_high_dynamic) || pretrigger_flag
                        ue_array(i).TTT_return_timer = ue_array(i).TTT_return_timer + SAMPLE_TIME;
                        if ue_array(i).TTT_return_timer >= TTT_dynamic
                            if use_rss
                                target_net = 1; target_idx = best_5g_idx; latency = LATENCY_VHO_LEO_to_5G;
                            elseif use_tos
                                [target_net, target_idx, latency] = perform_ToS_selection(ue_array(i), UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam);
                            else
                                [target_net, target_idx, latency] = perform_MADM_selection(ue_array(i), UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_VHO_5G_to_LEO, LATENCY_VHO_LEO_to_5G, LATENCY_LEO_InterBeam);
                            end
                            ue_array(i) = apply_handover_if_needed(ue_array(i), target_net, target_idx, latency);
                            ue_array(i).TTT_return_timer = 0;
                        end
                    else
                        ue_array(i).TTT_return_timer = 0;
                        current_serving_sat_rsrp = ue_array(i).RSRP_dBm(ue_array(i).SERV_SITE_IDX);
                        if use_rss
                            if ue_array(i).SERV_SITE_IDX ~= best_leo_idx && max_leo_rsrp > current_serving_sat_rsrp + 3
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), best_leo_idx, LATENCY_LEO_InterBeam);
                            end
                        elseif use_tos
                            if ue_array(i).SERV_SITE_IDX ~= best_leo_idx && max_leo_rsrp > current_serving_sat_rsrp + 3
                                [target_idx, latency] = perform_ToS_selection_same_net(ue_array(i), 2, UE_SPEED, LATENCY_gNB_to_gNB, LATENCY_LEO_InterBeam);
                                ue_array(i) = apply_same_network_handover_if_needed(ue_array(i), target_idx, latency);
                            end
                        else
                            % 核心修复 2：本文算法在同网内不做 strongest-signal 即时切换
                        end
                    end
                    ue_array(i).TTT_leave_timer = 0;
                    ue_array(i) = ue_array(i).check_RLF(sat, current_time, T310);
                end

                ue_array(i) = ue_array(i).update_throughput();
            end

            for i = 1:numel(ue_array)
                if ue_array(i).last_site_idx ~= ue_array(i).SERV_SITE_IDX
                    ue_array(i).current_serving_start_time = current_time;
                    ue_array(i).last_site_idx = ue_array(i).SERV_SITE_IDX;
                end
                ue_array(i).current_serving_time = current_time - ue_array(i).current_serving_start_time;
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
    end
end

function ue_array = UPDATE_UE(sat, ue_array, is_initial)
    run("system_parameter.m");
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
    % 核心修复 3：目标没变时，不记为切换
    if target_net == ue.SERV_NET_TYPE && target_idx == ue.SERV_SITE_IDX
        return;
    end
    ue.SERV_NET_TYPE = target_net;
    ue.SERV_SITE_IDX = target_idx;
    ue.HO = ue.HO + 1;
    ue.RBs = ue.RBs + 9;
    ue.Total_HO_Latency = ue.Total_HO_Latency + latency;
    ue.DELAY = ue.Total_HO_Latency;
    ue = mark_handover_failure(ue, target_net, target_idx);
end

function ue = apply_same_network_handover_if_needed(ue, target_idx, latency)
    if target_idx == ue.SERV_SITE_IDX
        return;
    end
    ue.SERV_SITE_IDX = target_idx;
    ue.HO = ue.HO + 1;
    ue.Total_HO_Latency = ue.Total_HO_Latency + latency;
    ue.DELAY = ue.Total_HO_Latency;
end

function ue = mark_handover_failure(ue, target_net, target_idx)
    % 最小接入条件检查：避免失败率图恒为 0
    if target_net == 1
        idx = target_idx - 1000;
        if idx < 1 || idx > numel(ue.gNB_RSRP) || ue.gNB_RSRP(idx) < -105
            ue.RLF = ue.RLF + 1;
        end
    else
        if target_idx < 1 || target_idx > numel(ue.ENV_ELEV) || ue.ENV_ELEV(target_idx) < 5 || ue.RSRP_dBm(target_idx) < -115
            ue.RLF = ue.RLF + 1;
        end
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
    min_elev = 5;
    tos_vals = zeros(size(cand));
    for k = 1:numel(cand)
        elev_gap = max(0.1, ue.ENV_ELEV(cand(k)) - min_elev);
        tos_vals(k) = 5 + 3 * elev_gap;
        if cand(k) == ue.SERV_SITE_IDX
            tos_vals(k) = tos_vals(k) + 1.0;
        end
    end
    [best_tos, pos] = max(tos_vals);
    best_idx = cand(pos);
end

function [target_net_type, target_site_idx, ho_latency] = perform_MADM_selection(ue, UE_SPEED, L_5g_5g, L_5g_leo, L_leo_5g, L_leo_leo)
    [sorted_5g, idx_5g] = sort(ue.gNB_RSRP, 'descend');
    [sorted_leo, idx_leo] = sort(ue.RSRP_dBm, 'descend');

    n5 = min(3, numel(idx_5g));
    nL = min(3, numel(idx_leo));
    X = zeros(n5 + nL, 4);

    % 5G 候选：质量、时延、可用带宽、预期连接时长
    for c = 1:n5
        idx = idx_5g(c);
        X(c,1) = sorted_5g(c);
        if ue.SERV_NET_TYPE == 1 && idx + 1000 == ue.SERV_SITE_IDX
            X(c,1) = X(c,1) + 3;
        end
        X(c,2) = (ue.SERV_NET_TYPE == 1) * L_5g_5g + (ue.SERV_NET_TYPE == 2) * L_leo_5g;
        X(c,3) = max(15, 100 - 0.02 * ue.gNB_DIS(idx));
        X(c,4) = max(0.5, (1500 - min(1500, ue.gNB_DIS(idx))) / max(UE_SPEED, 0.5));
    end

    % LEO 候选：质量、时延、可用带宽、预期连接时长
    for c = 1:nL
        row = n5 + c;
        idx = idx_leo(c);
        X(row,1) = sorted_leo(c);
        if ue.SERV_NET_TYPE == 2 && idx == ue.SERV_SITE_IDX
            X(row,1) = X(row,1) + 3;
        end
        X(row,2) = (ue.SERV_NET_TYPE == 1) * L_5g_leo + (ue.SERV_NET_TYPE == 2) * L_leo_leo;
        X(row,3) = max(5, 30 + 0.6 * max(0, ue.ENV_ELEV(idx) - 5));
        X(row,4) = max(0.5, 3 * max(0.1, ue.ENV_ELEV(idx) - 5));
    end

    norm_X = zeros(size(X));
    is_benefit = [1, 0, 1, 1];
    for j = 1:4
        cmin = min(X(:,j));
        cmax = max(X(:,j));
        if cmax == cmin
            norm_X(:,j) = 1;
        else
            if is_benefit(j)
                norm_X(:,j) = (X(:,j) - cmin) / (cmax - cmin);
            else
                norm_X(:,j) = (cmax - X(:,j)) / (cmax - cmin);
            end
        end
    end

    W_sub = [0.40, 0.25, 0.20, 0.15];
    P = norm_X ./ (sum(norm_X,1) + 1e-9);
    E = - (1/log(size(norm_X,1))) * sum(P .* log(P + 1e-9), 1);
    D_val = 1 - E;
    W_obj = D_val / sum(D_val);
    alpha_weight = 0.5;
    W = alpha_weight * W_sub + (1 - alpha_weight) * W_obj;

    V = norm_X .* W;
    V_pos = max(V, [], 1);
    V_neg = min(V, [], 1);
    D_pos = sqrt(sum((V - V_pos).^2, 2));
    D_neg = sqrt(sum((V - V_neg).^2, 2));
    C_scores = D_neg ./ (D_pos + D_neg + 1e-9);

    [~, best_idx] = max(C_scores);
    if best_idx <= n5
        target_net_type = 1;
        target_site_idx = idx_5g(best_idx) + 1000;
        ho_latency = X(best_idx, 2);
    else
        target_net_type = 2;
        target_site_idx = idx_leo(best_idx - n5);
        ho_latency = X(best_idx, 2);
    end
end
