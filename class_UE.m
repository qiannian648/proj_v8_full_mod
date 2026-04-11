% =================================================================
% Winner LAB, Ajou University
% Prototype    : class_UE.m
% Type         : MATLAB Class
% =================================================================
classdef class_UE
    properties
        LOC_X; LOC_Y; initial_LOC_X; initial_LOC_Y; ALTITUDE;
        NOISE_dBm; NOISE_mwatt; SERV_SITE_IDX;
        INTF_TOTAL_mwatt; INTF_TOTAL_dB;
        
        % ====== 5G STIN 新增属性 ======
        SERV_NET_TYPE; % 1 = 5G, 2 = LEO
        gNB_DIS = zeros(1, 7); gNB_LOSS = zeros(1, 7); gNB_RSRP = zeros(1, 7);
        Total_HO_Latency = 0; Current_Rate_Mbps = 0; 
% ====== 创新点：自适应阈值与动态 TTT 属性 (对应论文 3.1 节) ======
        RSRP_WINDOW_5G = []; % 滑动窗口缓存 5G 信号
        WINDOW_SIZE = 5;     % 窗口大小 (对应论文的 L_w)
        V_i_t = 0;           % 当前链路波动强度
        
        TTT_leave_timer = 0;  % 满足离开 5G 条件的持续时间 (秒)
        TTT_return_timer = 0; % 满足切回 5G 条件的持续时间 (秒)
        % ==========================================================
        
        handover; HO; HOPP; RBs; rlf_instance; rlf_indicator; rlf_timer; RLF;
        last_ho_time; last_site_idx; DELAY; PACKET_LOSS;
        current_serving_time = 0; current_serving_start_time = 0;
        DBG_SERV_QUALITY = 0; DBG_QLOW = 0; DBG_QHIGH = 0; DBG_TRIGGER_CODE = 0;
        DBG_TTT_USED = 0; DBG_VOLATILITY = 0; DBG_LEO_REMAIN = inf; DBG_INTERRUPT_FLAG = 0;
        hopp_instance; pre_ho_site_idx; pre_ho_time; post_ho_site_idx; post_ho_time;
        
        ENV_DIS = zeros(1, 127); ENV_ANG = zeros(1, 127); ENV_ELEV = zeros(1, 127);
        ML = zeros(1, 127); Xp = zeros(1, 127);
        LOSS = zeros(1, 127); AGGAIN = zeros(1, 127); SIG_pw_dBm = zeros(1, 127);
        SIG_pw_mwatt = zeros(1, 127); SINR = zeros(1, 127); SNR = zeros(1, 127);
        SIR = zeros(1, 127); RSRP_dBm = zeros(1, 127); RSRP_mW = zeros(1, 127);
        RSRP_FILTERED = zeros(1, 127); filter_coeff_a;
        RX_GAIN = 0; NF = 7; TEMP = 290;
    end
    methods
        function obj = class_UE(loc_x, loc_y, altitude)
            obj.LOC_X = loc_x; obj.LOC_Y = loc_y;
            obj.initial_LOC_X = loc_x; obj.initial_LOC_Y = loc_y;
            obj.ALTITUDE = altitude;
            BW = 20e6; RB_BW = 180e3; 
            obj.NOISE_dBm = -174 + 10*log10(RB_BW) + obj.NF;
            obj.NOISE_mwatt = 10^(obj.NOISE_dBm / 10);
            obj.INTF_TOTAL_mwatt = 0; obj.INTF_TOTAL_dB = 0;
            obj.handover = class_Handover(0);
            obj.HO = 0; obj.RBs = 0; obj.HOPP = 0; obj.RLF = 0;
            obj.rlf_instance = []; obj.rlf_indicator = 0; obj.rlf_timer = 0;
            obj.last_ho_time = -Inf; obj.last_site_idx = 0; obj.DELAY = 0; obj.PACKET_LOSS = 0;
            obj.SERV_NET_TYPE = 1; % 初始默认驻留在 5G 网络
            obj.DBG_SERV_QUALITY = 0; obj.DBG_QLOW = 0; obj.DBG_QHIGH = 0; obj.DBG_TRIGGER_CODE = 0;
            obj.DBG_TTT_USED = 0; obj.DBG_VOLATILITY = 0; obj.DBG_LEO_REMAIN = inf; obj.DBG_INTERRUPT_FLAG = 0;
            obj.hopp_instance = []; obj.pre_ho_site_idx = 0; obj.pre_ho_time = 0;
            obj.post_ho_site_idx = 0; obj.post_ho_time = 0;
        end
        
        function ue_array = RESET_UE(ue_array)
            for i = 1:numel(ue_array)
                ue_array(i).LOC_X = ue_array(i).initial_LOC_X; ue_array(i).LOC_Y = ue_array(i).initial_LOC_Y;
                ue_array(i).HO = 0; ue_array(i).RBs = 0; ue_array(i).HOPP = 0; ue_array(i).RLF = 0;
                ue_array(i).rlf_instance = []; ue_array(i).rlf_indicator = 0; ue_array(i).rlf_timer = 0;
                ue_array(i).hopp_instance = []; ue_array(i).DELAY = 0; ue_array(i).PACKET_LOSS = 0;
                ue_array(i).DBG_SERV_QUALITY = 0; ue_array(i).DBG_QLOW = 0; ue_array(i).DBG_QHIGH = 0; ue_array(i).DBG_TRIGGER_CODE = 0;
                ue_array(i).DBG_TTT_USED = 0; ue_array(i).DBG_VOLATILITY = 0; ue_array(i).DBG_LEO_REMAIN = inf; ue_array(i).DBG_INTERRUPT_FLAG = 0;
            end
        end
        function obj = update_serv_site_idx(obj, BORE_X, BORE_Y)
            distances = sqrt((BORE_X - obj.LOC_X).^2 + (BORE_Y - obj.LOC_Y).^2);
            [~, min_idx] = min(distances); obj.SERV_SITE_IDX = min_idx;
        end
        function obj = update_env(obj, dis_array, ang_array, elev_array)
            obj.ENV_DIS = dis_array; obj.ENV_ANG = ang_array; obj.ENV_ELEV = elev_array;
        end
        function obj = update_loss(obj)
            FREQ = 2e9; loss_array = GET_LOSS(FREQ, obj.ENV_DIS, obj.ENV_ELEV);
            obj.LOSS = loss_array;
        end
        function obj = update_aggain(obj, maxgain)
            FREQ = 2e9; aggain_array = GET_AGGAIN(obj.ENV_ANG, maxgain, FREQ, 2);
            obj.AGGAIN = aggain_array;
        end
        function obj = update_ml(obj, BORE_X, BORE_Y)
            obj.ML = GET_DIS_ML(BORE_X, BORE_Y, obj.LOC_X, obj.LOC_Y);
        end
        function obj = update_xp(obj, BORE_X)
            group1 = [98, 67, 42, 23, 10, 3, 1, 6, 16, 32, 54, 82, 116];
            group2 = [97, 66, 41, 22, 9, 2, 7, 17, 33, 55, 83, 117];
            group3 = [96, 65, 40, 21, 8, 19, 18, 34, 56, 84, 118];
            xp_group1 = abs(BORE_X(group1(1)) - obj.LOC_X);
            xp_group2 = abs(BORE_X(group2(1)) - obj.LOC_X);
            xp_group3 = abs(BORE_X(group3(1)) - obj.LOC_X);
            for i = 1:numel(BORE_X)
                if ismember(i, group1) obj.Xp(i) = xp_group1;  
                elseif ismember(i, group2) obj.Xp(i) = xp_group2;  
                elseif ismember(i, group3) obj.Xp(i) = xp_group3;  
                else obj.Xp(i) = abs(BORE_X(i) - obj.LOC_X); end
            end
        end
        function obj = update_rsrp(obj, sat_txpw_dbm)
            sat_txpw_per_RB_dbm = sat_txpw_dbm - 10*log10(100);
            ENV_RSRP_dBm = sat_txpw_per_RB_dbm + obj.AGGAIN - obj.LOSS - 10*log10(6);
            obj.RSRP_dBm = ENV_RSRP_dBm; obj.RSRP_mW = 10.^(ENV_RSRP_dBm / 10);
        end
        function obj = set_filter_coeff(obj, k_rsrp)
            obj.filter_coeff_a = 1 / (2^(k_rsrp / 4));
        end
        function obj = update_rsrp_filtered(obj)
            if all(obj.RSRP_FILTERED == 0) obj.RSRP_FILTERED = obj.RSRP_dBm;
            else obj.RSRP_FILTERED = (1 - obj.filter_coeff_a) * obj.RSRP_FILTERED + obj.filter_coeff_a * obj.RSRP_dBm; end
        end
        function obj = update_intf_total_all_cells(obj)
            num_cells = length(obj.RSRP_mW); 
            obj.INTF_TOTAL_mwatt = zeros(1, num_cells); obj.SINR = zeros(1, num_cells); 
            for i = 1:num_cells
                interference_mW = sum(obj.RSRP_mW) - obj.RSRP_mW(i);
                obj.INTF_TOTAL_mwatt(i) = interference_mW;
                obj.SINR(i) = 10 * log10(obj.RSRP_mW(i) / (interference_mW + obj.NOISE_mwatt));
            end
        end
        function obj = update_sinr_history(obj)
            obj.SINR_HIST = [obj.SINR; obj.SINR_HIST(1:end-1, :)]; 
            obj.SINR_AVG = mean(obj.SINR_HIST, 1); 
        end
        function obj = move_randomly(obj, distance)
            angle = rand() * 2 * pi; 
            obj.LOC_X = obj.LOC_X + distance * cos(angle); obj.LOC_Y = obj.LOC_Y + distance * sin(angle);
        end
        function obj = check_RLF(obj, sat, current_time, T310)
            if obj.SERV_NET_TYPE == 1 obj.rlf_instance = []; return; end
            Q_in = -8; Q_out = -6; 
            if isempty(obj.rlf_instance) && obj.SINR(obj.SERV_SITE_IDX) < Q_in
                obj.rlf_instance = class_RLF(current_time);
            elseif ~isempty(obj.rlf_instance)
                if obj.SINR(obj.SERV_SITE_IDX) >= Q_out obj.rlf_instance = [];
                else
                    obj.rlf_instance = obj.rlf_instance.update_T310(current_time);
                    if obj.rlf_instance.T310_check >= T310
                        obj.RLF = obj.RLF + 1; obj.rlf_instance = [];
                        obj = obj.update_serv_site_idx(sat.BORE_X, sat.BORE_Y);
                    end
                end
            end
        end
        function obj = calculate_ToS(obj, sample_time)
            site_durations = diff([0; find(diff(obj.SERV_SITE_IDX) ~= 0); length(obj.SERV_SITE_IDX)]);
            site_indices = obj.SERV_SITE_IDX(site_durations(1:end-1) + 1);
            for i = 1:length(site_durations) - 1
                site_idx = site_indices(i); duration = site_durations(i) * sample_time;
                if isKey(obj.ToS, site_idx) obj.ToS(site_idx) = obj.ToS(site_idx) + duration;
                else obj.ToS(site_idx) = duration; end
            end
        end
        % ====== 5G STIN 新增方法 ======
        function obj = move_linear(obj, speed, dir_angle, dt)
            obj.LOC_X = obj.LOC_X + speed * cos(dir_angle) * dt; obj.LOC_Y = obj.LOC_Y + speed * sin(dir_angle) * dt;
        end
        function obj = update_5g_signal(obj, gNB_X, gNB_Y, gNB_TxPW_dBm, freq)
            obj.gNB_DIS = sqrt((gNB_X - obj.LOC_X).^2 + (gNB_Y - obj.LOC_Y).^2);
            obj.gNB_LOSS = GET_LOSS_5G(freq, obj.gNB_DIS);
            obj.gNB_RSRP = gNB_TxPW_dBm + 15 - obj.gNB_LOSS; 
        end
        function obj = update_throughput(obj)
            BW = 20e6; 
            if obj.SERV_NET_TYPE == 1 
                sinr_db = 20; eff = min(log2(1 + 10^(sinr_db/10)), 7.4); 
                obj.Current_Rate_Mbps = (BW * eff) / 1e6;
            else 
                sinr_db = obj.SINR(obj.SERV_SITE_IDX); eff = min(log2(1 + 10^(sinr_db/10)), 4.5); 
                obj.Current_Rate_Mbps = (BW * eff) / 1e6;
            end
        end
        % ====== 创新点：更新滑动窗口与波动强度 V_i(t) ======
        function obj = update_sliding_window(obj, current_rsrp)
            % 1. 将当前最新的 5G 信号强度压入滑动窗口
            obj.RSRP_WINDOW_5G = [obj.RSRP_WINDOW_5G, current_rsrp];
            
            % 2. 维持窗口大小为 W (踢出最老的数据)
            if length(obj.RSRP_WINDOW_5G) > obj.WINDOW_SIZE
                obj.RSRP_WINDOW_5G(1) = []; 
            end
            
            % 3. 计算链路波动强度 V_i(t) (论文公式 5.3)
            % 这里使用标准差 std() 来量化波动剧烈程度
            if length(obj.RSRP_WINDOW_5G) > 1
                obj.V_i_t = std(obj.RSRP_WINDOW_5G);
            else
                obj.V_i_t = 0; % 数据不够时波动设为 0
            end
        end
        % ==============================================================
    end
end