% =================================================================
% STIN 仿真参数（支持双场景 + 固定穿越距离）
% 说明：
% 1) corridor_overlap：重叠区走廊穿越主场景，用于论文主实验
% 2) sparse_5g_rural：5G 稀疏/卫星兜底补充场景，用于补充实验
% 3) 速度扫描时可通过固定穿越距离，让不同速度下 UE 穿越同一段区域
% =================================================================

global AUTO_NUM_UE AUTO_SPEED AUTO_UE_X AUTO_UE_Y AUTO_UE_DIR;
global AUTO_SCENARIO_MODE AUTO_FIXED_CROSSING_M AUTO_TIME_PADDING_S;

%% Set1-600km Scenario (保留原卫星场景几何骨架)
cellRadius = 23120;
cellISD = 40045.0147;

%% General Parameter
FREQ = 2e9;
BW = 20e6;
c = 299792458;
BOLTZ = 1.38064852e-23;
Tx_g = 30;
AP = 2;
eirp = 34;
altit = 600000;

%% Filtering Parameters
k_rsrp = 0;

%% ================ 场景模式与 UE 基本配置 ================
if isempty(AUTO_SCENARIO_MODE)
    SCENARIO_MODE = 'corridor_overlap';
else
    SCENARIO_MODE = char(AUTO_SCENARIO_MODE);
end

if isempty(AUTO_NUM_UE)
    NUM_UE = 30;
else
    NUM_UE = AUTO_NUM_UE;
end

if isempty(AUTO_SPEED)
    UE_SPEED = 20/3.6;      % 默认 20 km/h
else
    UE_SPEED = AUTO_SPEED;  % 外部脚本传入，单位 m/s
end

if isempty(AUTO_FIXED_CROSSING_M)
    FIXED_CROSSING_M = [];
else
    FIXED_CROSSING_M = AUTO_FIXED_CROSSING_M;
end

if isempty(AUTO_TIME_PADDING_S)
    TIME_PADDING_S = 0;
else
    TIME_PADDING_S = AUTO_TIME_PADDING_S;
end

scenario_cfg = getScenarioConfig(SCENARIO_MODE, NUM_UE);
Scenario_ = scenario_cfg.scenario_tag;
fading = scenario_cfg.fading;

%% Simulation Time Configuration
START_TIME = 0;
SAT_SPEED = 7560;
SAMPLE_TIME = 0.2;

if ~isempty(FIXED_CROSSING_M)
    effective_speed = max(UE_SPEED, 0.1);
    TOTAL_TIME = ceil((FIXED_CROSSING_M / effective_speed + TIME_PADDING_S) / SAMPLE_TIME) * SAMPLE_TIME;
else
    TOTAL_TIME = scenario_cfg.default_total_time_s;
end

STOP_TIME = TOTAL_TIME;
SITE_MOVE = SAT_SPEED * SAMPLE_TIME;
TIMEVECTOR = 0:SAMPLE_TIME:STOP_TIME;

%% Simulation Episode Set
EPISODE = 4;             % 提高 Monte Carlo 轮数，减少统计抖动并提升主图稳定性

%% ================= 星地融合网络场景参数 =================
gNB_ISD_center = scenario_cfg.gNB_ISD_center;
gNB_ISD_rural  = scenario_cfg.gNB_ISD_rural;
gNB_TxPW_dBm   = scenario_cfg.gNB_TxPW_dBm;
gNB_FREQ       = scenario_cfg.gNB_FREQ;

[center_X, center_Y] = generateHexagonalGrid(gNB_ISD_center, scenario_cfg.center_tiers);
[rural_X, rural_Y]   = generateHexagonalGrid(gNB_ISD_rural, scenario_cfg.rural_tiers);

dist_to_center = sqrt(rural_X.^2 + rural_Y.^2);
keep_idx = dist_to_center > scenario_cfg.rural_inner_exclusion_m;
rural_X = rural_X(keep_idx);
rural_Y = rural_Y(keep_idx);

gNB_X = [center_X; rural_X] + scenario_cfg.gNB_offset_x;
gNB_Y = [center_Y; rural_Y] + scenario_cfg.gNB_offset_y;

%% UE 配置
% 优先使用外部脚本在每个速度点预先固定好的 UE 场景
if ~isempty(AUTO_UE_X)
    UE_x = AUTO_UE_X;
    UE_y = AUTO_UE_Y;
    UE_dir = AUTO_UE_DIR;
else
    [UE_x, UE_y, UE_dir] = generateScenarioUEs(scenario_cfg, NUM_UE);
end

%% 辅助工具函数
function cfg = getScenarioConfig(mode, numUE)
    cfg = struct();
    cfg.num_ue = numUE;
    cfg.gNB_TxPW_dBm = 46;
    cfg.gNB_FREQ = 3.5e9;
    cfg.gNB_offset_x = 0;
    cfg.gNB_offset_y = 0;
    cfg.center_tiers = 1;
    cfg.rural_tiers = 2;
    cfg.default_total_time_s = 50;

    switch lower(strtrim(mode))
        case {'corridor', 'corridor_overlap', 'stin_corridor'}
            cfg.scenario_tag = 'STIN_corridor_overlap';
            cfg.fading = 'Rural';
            cfg.gNB_ISD_center = 700;
            cfg.gNB_ISD_rural = 2000;
            cfg.rural_inner_exclusion_m = 1500;
            cfg.ue_x_mean = -800;
            cfg.ue_x_jitter_std = 60;
            cfg.ue_y_min = -800;
            cfg.ue_y_max = 800;
            cfg.ue_y_jitter_std = 15;
            cfg.ue_dir_rad = 0;
            cfg.note = '走廊穿越主场景';

        case {'sparse', 'sparse_5g_rural', 'rural_sparse'}
            cfg.scenario_tag = 'STIN_sparse_5g_rural';
            cfg.fading = 'Rural';
            cfg.gNB_ISD_center = 1200;
            cfg.gNB_ISD_rural = 3200;
            cfg.center_tiers = 1;
            cfg.rural_tiers = 1;
            cfg.rural_inner_exclusion_m = 1000;
            cfg.ue_x_mean = -1200;
            cfg.ue_x_jitter_std = 80;
            cfg.ue_y_min = -1200;
            cfg.ue_y_max = 1200;
            cfg.ue_y_jitter_std = 30;
            cfg.ue_dir_rad = 0;
            cfg.note = '5G 稀疏/卫星兜底补充场景';

        otherwise
            error('Unknown SCENARIO_MODE: %s', mode);
    end
end

function [x, y] = generateHexagonalGrid(isd, tiers)
    radius = isd / sqrt(3);
    x = 0; y = 0;
    for tier = 1:tiers
        for side = 0:5
            angle = side * 60 * pi / 180;
            nx = tier * radius * sqrt(3) * cos(angle);
            ny = tier * radius * sqrt(3) * sin(angle);
            x = [x; nx];
            y = [y; ny];
        end
    end
end

function [UE_x, UE_y, UE_dir] = generateScenarioUEs(cfg, numUE)
    UE_x = cfg.ue_x_mean + cfg.ue_x_jitter_std * randn(1, numUE);
    UE_y = linspace(cfg.ue_y_min, cfg.ue_y_max, numUE) + cfg.ue_y_jitter_std * randn(1, numUE);
    UE_dir = cfg.ue_dir_rad * ones(1, numUE);
end
