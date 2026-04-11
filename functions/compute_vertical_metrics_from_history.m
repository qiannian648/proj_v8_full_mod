function [vho_count, vpp_count] = compute_vertical_metrics_from_history(history, sample_time, pp_window_s)
% 基于网络类型序列统计跨网络垂直切换与跨网络乒乓
% 乒乓定义：在较短时间窗口内发生 A→B→A 型回切事件。
% 在双网络(5G/LEO)场景下，连续两次垂直切换且时间间隔较短即可视为一次回切。
if nargin < 3
    pp_window_s = 2.5;
end

vho_count = 0;
vpp_count = 0;

if ~isprop(history, 'SERV_NET_TYPE_REC') || isempty(history.SERV_NET_TYPE_REC)
    return;
end

net_seq = history.SERV_NET_TYPE_REC(:).';
if numel(net_seq) < 2
    return;
end

change_idx = find(diff(net_seq) ~= 0) + 1;
vho_count = numel(change_idx);
if numel(change_idx) < 2
    return;
end

change_times = (change_idx - 1) * sample_time;
for k = 2:numel(change_idx)
    if (change_times(k) - change_times(k-1)) <= pp_window_s
        vpp_count = vpp_count + 1;
    end
end
end
