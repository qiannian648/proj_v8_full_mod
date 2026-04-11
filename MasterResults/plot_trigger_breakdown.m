% =================================================================
% 触发构成与重选结果图
% =================================================================
clearvars -except ans; close all; clc;
folder = 'MasterResults';
f = fullfile(folder, 'summary_speed.mat');
if ~exist(f, 'file')
    fprintf('⚠ 未找到 summary_speed.mat，跳过触发构成图导出。\n');
    return;
end
S = load(f);
figDir = fullfile(folder, 'figures_core');
if ~exist(figDir, 'dir'); mkdir(figDir); end

cnFonts = {'Microsoft YaHei UI', 'Microsoft YaHei UI Light', 'SimSun-ExtB', 'Microsoft JhengHei'};
fontName = '';
for k = 1:numel(cnFonts)
    if any(strcmpi(listfonts, cnFonts{k}))
        fontName = cnFonts{k}; break;
    end
end
if isempty(fontName); fontName = get(groot,'defaultAxesFontName'); end
set(groot,'defaultAxesFontName',fontName); set(groot,'defaultTextFontName',fontName);

% 仅针对本文算法展示触发细分
idx = find(strcmp(S.alg_tags, 'Proposed'), 1);
if isempty(idx)
    fprintf('⚠ 未找到 Proposed 数据，跳过触发构成图导出。\n');
    return;
end

fig = figure('Color','w','Position',[100 100 860 560]);
subplot(2,1,1);
plot(S.speed_kmh_list, S.trig_deg_speed(idx,:), '-o', 'LineWidth', 1.6, 'MarkerSize', 6); hold on;
plot(S.speed_kmh_list, S.trig_rec_speed(idx,:), '-s', 'LineWidth', 1.6, 'MarkerSize', 6);
plot(S.speed_kmh_list, S.trig_pre_speed(idx,:), '-^', 'LineWidth', 1.6, 'MarkerSize', 6);
xlabel('终端速度（km/h）'); ylabel('平均触发次数');
title('本文算法三类触发次数随速度变化');
legend({'退化触发','恢复触发','预切换触发'}, 'Location', 'best');
set(gca, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', 'GridAlpha', 0.18, 'TickDir', 'in');

subplot(2,1,2);
bar_data = [S.trig_stay_speed(idx,:); S.trig_empty_speed(idx,:)];
bar(S.speed_kmh_list, bar_data', 'stacked');
xlabel('终端速度（km/h）'); ylabel('平均次数');
title('本文算法触发后未执行切换的主要原因');
legend({'保持当前网络','候选集为空'}, 'Location', 'best');
set(gca, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', 'GridAlpha', 0.18, 'TickDir', 'in');

outFile = fullfile(figDir, '图7_触发构成与重选结果.png');
try
    exportgraphics(fig, outFile, 'Resolution', 300);
catch
    print(fig, outFile, '-dpng', '-r300');
end
fprintf('✅ 触发构成图已导出到 %s\n', outFile);
