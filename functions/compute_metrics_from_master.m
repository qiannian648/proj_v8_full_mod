function metrics = compute_metrics_from_master(data)
% 统一从 MASTER_* 结果中提取论文主图所需 KPI
% 主图优先采用“垂直切换”口径：5G <-> LEO

metrics = struct();

metrics.avg_HO = prefer_mean_field(data, {'MASTER_VHO','MASTER_HO'});
metrics.avg_HOPP = prefer_mean_field(data, {'MASTER_VHOPP','MASTER_HOPP'});
metrics.avg_UHO = safe_mean_field(data, 'MASTER_UHO');
metrics.avg_RLF = safe_mean_field(data, 'MASTER_RLF');
metrics.avg_ToS = safe_mean_field(data, 'MASTER_ToS');
metrics.avg_HO_Attempt = prefer_mean_field(data, {'MASTER_VHO_ATTEMPT','MASTER_HO_ATTEMPT'});

metrics.avg_VHO_per_UE = metrics.avg_HO;
metrics.avg_vho_count_per_ue = metrics.avg_HO;
if isfield(data, 'MASTER_TOTAL_TIME_S') && ~isempty(data.MASTER_TOTAL_TIME_S)
    total_time_s = double(data.MASTER_TOTAL_TIME_S);
else
    total_time_s = NaN;
end
if isfinite(total_time_s) && total_time_s > 0
    metrics.vho_rate_per_ue_min = metrics.avg_VHO_per_UE / (total_time_s / 60);
else
    metrics.vho_rate_per_ue_min = NaN;
end
metrics.avg_HO_Fail = prefer_mean_field(data, {'MASTER_VHO_FAIL','MASTER_HO_FAIL'});
metrics.avg_Trig_Deg = safe_mean_field(data, 'MASTER_TRIG_DEG');
metrics.avg_Trig_Rec = safe_mean_field(data, 'MASTER_TRIG_REC');
metrics.avg_Trig_Pre = safe_mean_field(data, 'MASTER_TRIG_PRE');
metrics.avg_Reselect_Empty = safe_mean_field(data, 'MASTER_RESELECT_EMPTY');
metrics.avg_Reselect_Stay = safe_mean_field(data, 'MASTER_RESELECT_STAY');
raw_interrupt = safe_mean_field(data, 'MASTER_INTERRUPT_RATE');
if isfinite(raw_interrupt)
    metrics.interrupt_rate_pct = raw_interrupt;
else
    metrics.interrupt_rate_pct = NaN;
end

% 切换时延：优先按垂直切换累计时延 / 垂直切换成功次数
if isfield(data, 'MASTER_VHO_DELAY') && ~isempty(data.MASTER_VHO_DELAY)
    delay_total = double(data.MASTER_VHO_DELAY);
    ho_total = max(double(prefer_field(data, {'MASTER_VHO','MASTER_HO'})), 1);
    metrics.avg_HO_Delay_ms = mean(delay_total ./ ho_total, 'all', 'omitnan');
elseif isfield(data, 'MASTER_DELAY') && ~isempty(data.MASTER_DELAY)
    delay_total = double(data.MASTER_DELAY);
    ho_total = max(double(prefer_field(data, {'MASTER_VHO','MASTER_HO'})), 1);
    metrics.avg_HO_Delay_ms = mean(delay_total ./ ho_total, 'all', 'omitnan');
else
    metrics.avg_HO_Delay_ms = NaN;
end

% 吞吐量：用系统现有 SINR 近似频谱效率，映射为平均吞吐量
if isfield(data, 'MASTER_SINR') && ~isempty(data.MASTER_SINR)
    sinr_db = double(data.MASTER_SINR);
    eff = min(log2(1 + 10.^(sinr_db./10)), 6);
    metrics.avg_Throughput_Mbps = mean(20e6 * eff / 1e6, 'all', 'omitnan');
else
    metrics.avg_Throughput_Mbps = NaN;
end

metrics.hopp_rate_pct = 100 * metrics.avg_HOPP / max(metrics.avg_HO, 1e-9);
metrics.uho_rate_pct  = 100 * metrics.avg_UHO  / max(metrics.avg_HO, 1e-9);
metrics.ho_fail_rate_pct = 100 * metrics.avg_HO_Fail / max(metrics.avg_HO_Attempt, 1e-9);
end

function val = prefer_mean_field(data, fields)
for k = 1:numel(fields)
    if isfield(data, fields{k}) && ~isempty(data.(fields{k}))
        val = mean(double(data.(fields{k})), 'all', 'omitnan');
        return;
    end
end
val = NaN;
end

function arr = prefer_field(data, fields)
for k = 1:numel(fields)
    if isfield(data, fields{k}) && ~isempty(data.(fields{k}))
        arr = data.(fields{k});
        return;
    end
end
arr = [];
end

function val = safe_mean_field(data, field_name)
if isfield(data, field_name) && ~isempty(data.(field_name))
    val = mean(double(data.(field_name)), 'all', 'omitnan');
else
    val = NaN;
end
end
