function TAU_filt = torque_denoise_wav(TAU, varargin)
% TORQUE_DENOISE_WAV 使用小波去噪对力矩信号进行滤波
%
% 输入:
%   TAU       - 原始力矩数据，N×M 矩阵（N: 时间点数，M: 关节数）
%   varargin  - 可选参数（键值对）：
%               'Level'        : 小波分解层数（默认 5）
%               'Wavelet'      : 小波基（默认 'db4'）
%               'DenoisingMethod': 去噪方法（默认 'Bayes'）
%               'ThresholdRule': 阈值规则（默认 'Median'）
%
% 输出:
%   TAU_filt  - 滤波后的力矩矩阵，尺寸与 TAU 相同
%
% 示例:
%   TAU_clean = torque_denoise_wav(TAU);
%   TAU_clean = torque_denoise_wav(TAU, 'Level', 4, 'Wavelet', 'sym6');

% --- 默认参数 ---
p.Level = 4;
p.Wavelet = 'sym6';
p.DenoisingMethod = 'Bayes';
p.ThresholdRule = 'Median';

% --- 解析可选输入参数 ---
if ~isempty(varargin)
    p = parse_input_args(p, varargin{:});
end

% --- 输入检查 ---
assert(isnumeric(TAU) && isreal(TAU), 'TAU 必须是实数数值矩阵');
assert(all(size(TAU) > 0), 'TAU 不能为空');

% --- 初始化输出 ---
TAU_filt = zeros(size(TAU));

% --- 对每个关节（每一列）进行小波去噪 ---
num_joints = size(TAU, 2);
for i = 1:num_joints
    x = TAU(:, i);
    
    % 跳过全零或常数列（避免 wdenoise 报错）
    if std(x(:)) < eps
        TAU_filt(:, i) = x;
        continue;
    end
    
    % 执行小波去噪
    TAU_filt(:, i) = wdenoise(x, p.Level, ...
        'Wavelet', p.Wavelet, ...
        'DenoisingMethod', p.DenoisingMethod, ...
        'ThresholdRule', p.ThresholdRule);
end

end

% -------------------------------------------------------------------------
function p_out = parse_input_args(p_default, varargin)
% 辅助函数：解析键值对参数
p_out = p_default;
validNames = fieldnames(p_default);

nArgs = length(varargin);
if mod(nArgs, 2) ~= 0
    error('参数必须成对出现：''Name'', Value');
end

for k = 1:2:nArgs
    name = varargin{k};
    value = varargin{k+1};
    
    if ~ischar(name) && ~isstring(name)
        error('参数名必须是字符串');
    end
    name = char(name); % 兼容 string 类型
    
    if ~ismember(name, validNames)
        error("未知参数 '%s'。有效参数: %s", name, strjoin(validNames, ', '));
    end
    
    p_out.(name) = value;
end
end