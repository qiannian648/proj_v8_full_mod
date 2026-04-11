% =================================================================
% 补充实验：5G 稀疏/卫星兜底场景下的速度扫描
% 用途：验证算法在非强重叠、非中心密集布站条件下的稳健性
% =================================================================
clear; close all; clc;
global ALG_TYPE AUTO_NUM_UE AUTO_SPEED AUTO_UE_X AUTO_UE_Y AUTO_UE_DIR;
global AUTO_SCENARIO_MODE AUTO_FIXED_CROSSING_M AUTO_TIME_PADDING_S;

speed_kmh_list = 10:10:60;
speed_ms_list  = speed_kmh_list / 3.6;
AUTO_NUM_UE = 60;
AUTO_SCENARIO_MODE = 'sparse_5g_rural';
AUTO_FIXED_CROSSING_M = 1200;
AUTO_TIME_PADDING_S = 0;

alg_ids = [0 1 2 3];
alg_display_names = {'Max-RSS', 'LRST', 'Static-MADM', '本文算法'};

for idx = 1:numel(speed_kmh_list)
    AUTO_SPEED = speed_ms_list(idx);
    rng(20260409 + idx);
    AUTO_UE_X = -1200 + 80 * randn(1, AUTO_NUM_UE);
    AUTO_UE_Y = linspace(-1200, 1200, AUTO_NUM_UE) + 30 * randn(1, AUTO_NUM_UE);
    AUTO_UE_DIR = zeros(1, AUTO_NUM_UE);
    fprintf('\n[SparseSupplement] speed = %.0f km/h | users = %d | crossing = %.0f m\n', speed_kmh_list(idx), AUTO_NUM_UE, AUTO_FIXED_CROSSING_M);
    for a = 1:numel(alg_ids)
        ALG_TYPE = alg_ids(a);
        fprintf('  -> %s\n', alg_display_names{a});
        system_start;
    end
end

fprintf('\n✅ Sparse supplement completed. Metrics are saved in MasterResults with scenario tag STIN_sparse_5g_rural.\n');
