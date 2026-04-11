function plot_paper_figures_fn(baseFolder)
if nargin < 1 || isempty(baseFolder)
    baseFolder = 'MasterResults';
end
if exist(fullfile(baseFolder, 'summary_speed.mat'), 'file')
    plot_speed_figures_fn(baseFolder);
end
if exist(fullfile(baseFolder, 'summary_users.mat'), 'file')
    plot_user_figures_fn(baseFolder);
end

figAll = fullfile(baseFolder, 'figures_paper4');
if ~exist(figAll, 'dir'); mkdir(figAll); end

figCore = fullfile(baseFolder, 'figures_core');
wanted = {'图1_平均垂直切换次数_速度.png', '图2_乒乓切换率_速度.png', '图3_切换失败率_速度.png', '图4_平均切换时延_终端数.png'};
for k = 1:numel(wanted)
    src = fullfile(figCore, wanted{k});
    if exist(src, 'file')
        copyfile(src, fullfile(figAll, wanted{k}));
    end
end
fprintf('\n✅ 论文前四张主图已汇总到 %s\n', figAll);
end
