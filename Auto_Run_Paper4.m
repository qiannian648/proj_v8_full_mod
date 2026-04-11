% =================================================================
% 一键生成论文前四张主图：图1-图4
% 图1-图3：速度扫描（平均垂直切换次数、乒乓切换率、切换失败率）
% 图4：用户数扫描（平均切换时延）
% =================================================================
clear; close all; clc;
run('Auto_Run_Speed.m');
run('Auto_Run_UserNum.m');
plot_paper_figures_fn('MasterResults');
fprintf('\n✅ 论文前四张主图已生成。请查看 MasterResults/figures_paper4\n');
