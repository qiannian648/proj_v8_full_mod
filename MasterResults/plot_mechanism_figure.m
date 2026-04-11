% =================================================================
% 机制解释图：单UE统一链路质量 / 双阈值 / 动态TTT / 接入网络变化
% =================================================================
clearvars -except ans; close all; clc;
folder = 'MasterResults';
figDir = fullfile(folder, 'figures_core');
if ~exist(figDir, 'dir'); mkdir(figDir); end
f = fullfile(folder, 'mechanism_example.mat');
if ~exist(f, 'file')
    fprintf('⚠ 未找到 mechanism_example.mat，跳过机制图导出。\n');
    return;
end
S = load(f);
H = S.MASTER_REP_HISTORY;
Ts = S.MASTER_SAMPLE_TIME;
if isempty(H)
    fprintf('⚠ 代表性 history 为空，跳过机制图导出。\n');
    return;
end
N = numel(H.SERV_NET_TYPE_REC);
t = (0:N-1) * Ts;
colors = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19];
cnFonts = {'Microsoft YaHei UI', 'Microsoft YaHei UI Light', 'SimSun-ExtB', 'Microsoft JhengHei'};
fontName = '';
for k = 1:numel(cnFonts)
    if any(strcmpi(listfonts, cnFonts{k}))
        fontName = cnFonts{k}; break;
    end
end
if isempty(fontName); fontName = get(groot,'defaultAxesFontName'); end
set(groot,'defaultAxesFontName',fontName); set(groot,'defaultTextFontName',fontName);

trig1 = find(H.TRIGGER_CODE == 1);
trig2 = find(H.TRIGGER_CODE == 2);
trig3 = find(H.TRIGGER_CODE == 3);

fig = figure('Color','w','Position',[100 100 900 650]);

ax1 = subplot(3,1,1); hold(ax1, 'on');
plot(ax1, t, H.SERV_QUALITY, '-', 'LineWidth', 1.8, 'Color', colors(1,:));
plot(ax1, t, H.QLOW, '--', 'LineWidth', 1.3, 'Color', colors(2,:));
plot(ax1, t, H.QHIGH, '-.', 'LineWidth', 1.3, 'Color', colors(3,:));
if ~isempty(trig1), scatter(ax1, t(trig1), H.SERV_QUALITY(trig1), 28, [0.80 0.10 0.10], 'filled'); end
if ~isempty(trig2), scatter(ax1, t(trig2), H.SERV_QUALITY(trig2), 32, [0.10 0.60 0.10], 's', 'filled'); end
if ~isempty(trig3), scatter(ax1, t(trig3), H.SERV_QUALITY(trig3), 34, [0.50 0.20 0.70], '^', 'filled'); end
ylabel(ax1, '链路质量/阈值', 'FontSize', 12);
ylim(ax1, [0 1]);
title(ax1, '单终端动态双阈值触发机制示意图', 'FontSize', 13, 'FontWeight', 'normal');
legend(ax1, {'服务链路质量','动态低阈值','动态高阈值','退化触发','恢复触发','预切换触发'}, 'Location', 'best', 'FontSize', 9);
set(ax1, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', 'GridAlpha', 0.18, 'TickDir', 'in');

ax2 = subplot(3,1,2); hold(ax2, 'on');
plot(ax2, t, H.TTT_USED, '-', 'LineWidth', 1.6, 'Color', [0.30 0.30 0.30]);
if isprop(H, 'VOLATILITY') && ~isempty(H.VOLATILITY)
    yyaxis(ax2, 'right');
    plot(ax2, t, H.VOLATILITY, '--', 'LineWidth', 1.3, 'Color', [0.75 0.45 0.10]);
    ylabel(ax2, '波动强度', 'FontSize', 11);
    yyaxis(ax2, 'left');
end
ylabel(ax2, '动态TTT（s）', 'FontSize', 12);
set(ax2, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', 'GridAlpha', 0.18, 'TickDir', 'in');

ax3 = subplot(3,1,3); hold(ax3, 'on');
stairs(ax3, t, H.SERV_NET_TYPE_REC, 'k-', 'LineWidth', 1.4);
if isprop(H, 'INTERRUPT_FLAG') && ~isempty(H.INTERRUPT_FLAG)
    outage_idx = find(H.INTERRUPT_FLAG > 0);
    if ~isempty(outage_idx)
        scatter(ax3, t(outage_idx), 2.15*ones(size(outage_idx)), 24, [0.85 0.10 0.10], 'filled');
    end
end
yticks(ax3, [1 2]); yticklabels(ax3, {'5G','LEO'});
ylabel(ax3, '当前接入网络', 'FontSize', 12);
xlabel(ax3, '仿真时间（s）', 'FontSize', 12);
set(ax3, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', 'GridAlpha', 0.18, 'TickDir', 'in');

outFile = fullfile(figDir, '图6_时间机制图_单UE.png');
try
    exportgraphics(fig, outFile, 'Resolution', 300);
catch
    print(fig, outFile, '-dpng', '-r300');
end
fprintf('✅ 机制图已导出到 %s\n', outFile);
