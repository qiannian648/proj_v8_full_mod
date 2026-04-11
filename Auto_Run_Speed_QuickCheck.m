% 快速冒烟测试：先验证代码链路是否正常，再跑完整版
clear; close all; clc;
global ALG_TYPE AUTO_NUM_UE AUTO_SPEED AUTO_UE_X AUTO_UE_Y AUTO_UE_DIR;
global AUTO_SCENARIO_MODE AUTO_FIXED_CROSSING_M AUTO_TIME_PADDING_S;

speed_kmh_list = [10 30 60];
speed_ms_list  = speed_kmh_list / 3.6;
AUTO_NUM_UE = 20;
AUTO_SCENARIO_MODE = 'corridor_overlap';
AUTO_FIXED_CROSSING_M = 800;
AUTO_TIME_PADDING_S = 0;

alg_ids = [0 1 2 3];
alg_display_names = {'Max-RSS', 'LRST', 'Static-MADM', '本文算法'};

for idx = 1:numel(speed_kmh_list)
    AUTO_SPEED = speed_ms_list(idx);
    rng(20260328 + idx);
    AUTO_UE_X = -800 + 60 * randn(1, AUTO_NUM_UE);
    AUTO_UE_Y = linspace(-800, 800, AUTO_NUM_UE) + 15 * randn(1, AUTO_NUM_UE);
    AUTO_UE_DIR = zeros(1, AUTO_NUM_UE);
    fprintf('\n[QuickCheck] speed = %.0f km/h | scenario = %s | crossing = %.0f m\n', speed_kmh_list(idx), AUTO_SCENARIO_MODE, AUTO_FIXED_CROSSING_M);
    for a = 1:numel(alg_ids)
        ALG_TYPE = alg_ids(a);
        fprintf('  -> %s\n', alg_display_names{a});
        system_start;
    end
end

fprintf('\nQuickCheck completed.\n');
