% =================================================================
% 5G Ground Path Loss Model (3GPP TR 38.901 UMa NLOS)
% Prototype    : GET_LOSS_5G.m
% Type         : MATLAB function Code
% =================================================================

function loss_result = GET_LOSS_5G(freq, dist_array)
    % 输入:
    % freq: 通信频率 (Hz)
    % dist_array: 用户到各个 5G 基站的距离数组 (米)
    
    freq_GHz = freq / 1e9; % 转换为 GHz
    loss_result = zeros(size(dist_array));  % 初始化输出数组
    
    for i = 1:numel(dist_array)
        % 限制最小距离为 10 米，防止对数计算出错
        d = max(dist_array(i), 10); 
        
        % 1. 基本路径损耗 (采用 3GPP UMa NLOS 视距外衰落简化公式)
        % 公式: PL = 13.54 + 39.08 * log10(d) + 20 * log10(fc_GHz)
        pl_nlos = 13.54 + 39.08 * log10(d) + 20 * log10(freq_GHz);
        
        % 2. 阴影衰落 (Shadow Fading) - 引入信号的剧烈抖动
        % UMa NLOS 场景下，阴影衰落通常服从均值为 0，标准差为 7.8 dB 的对数正态分布
        sigma_sf = 6; 
        shadowing = sigma_sf * randn(); 
        
        % 总损耗 = 路径损耗 + 阴影衰落
        loss_result(i) = pl_nlos + shadowing;
    end
end