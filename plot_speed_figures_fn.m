function plot_speed_figures_fn(baseFolder)
if nargin < 1 || isempty(baseFolder)
    baseFolder = 'MasterResults';
end
S = load(fullfile(baseFolder, 'summary_speed.mat'));
figDir = fullfile(baseFolder, 'figures_core');
if ~exist(figDir, 'dir'); mkdir(figDir); end

colors = [0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56; 0.00 0.45 0.74];
markers = {'s','^','d','o'};
legends_cn = {'Max-RSS','LRST','Static-MADM','本文算法'};

make_cn_plot(S.speed_kmh_list, S.vho_count_speed, legends_cn, colors, markers, ...
    '终端速度（km/h）', '平均垂直切换次数（次/UE）', '不同终端速度下的平均垂直切换次数', fullfile(figDir, '图1_平均垂直切换次数_速度.png'));

make_cn_plot(S.speed_kmh_list, S.hopp_rate_speed, legends_cn, colors, markers, ...
    '终端速度（km/h）', '乒乓切换率（%）', '不同终端速度下的乒乓切换率', fullfile(figDir, '图2_乒乓切换率_速度.png'));

make_cn_plot(S.speed_kmh_list, S.fail_rate_speed, legends_cn, colors, markers, ...
    '终端速度（km/h）', '切换失败率（%）', '不同终端速度下的切换失败率', fullfile(figDir, '图3_切换失败率_速度.png'));

fprintf('\n✅ 论文图1-图3（平均垂直切换次数、乒乓切换率、切换失败率）已导出到 %s\n', figDir);
end

function make_cn_plot(x, Y, legends_txt, colors, markers, xlab, ylab, titleTxt, outFile)
cnFonts = {'Microsoft YaHei UI', 'Microsoft YaHei', 'SimHei', 'Microsoft JhengHei', 'SimSun-ExtB'};
fontName = '';
allFonts = listfonts;
for k = 1:numel(cnFonts)
    if any(strcmpi(allFonts, cnFonts{k}))
        fontName = cnFonts{k};
        break;
    end
end
if isempty(fontName)
    fontName = get(groot, 'defaultAxesFontName');
end
set(groot, 'defaultAxesFontName', fontName);
set(groot, 'defaultTextFontName', fontName);

f = figure('Color', 'w', 'Position', [100 100 760 500]); hold on;
for i = 1:size(Y,1)
    plot(x, Y(i,:), ['-' markers{i}], 'LineWidth', 1.8, 'MarkerSize', 7, ...
        'Color', colors(i,:), 'MarkerFaceColor', 'w');
end
xlabel(xlab, 'FontSize', 12);
ylabel(ylab, 'FontSize', 12);
title(titleTxt, 'FontSize', 13, 'FontWeight', 'normal');
legend(legends_txt, 'Location', 'northwest', 'FontSize', 11);
set(gca, 'Box', 'on', 'LineWidth', 1, 'FontSize', 11, 'YGrid', 'on', ...
    'GridAlpha', 0.18, 'TickDir', 'in');
try
    exportgraphics(f, outFile, 'Resolution', 300);
catch
    print(f, outFile, '-dpng', '-r300');
end
end
