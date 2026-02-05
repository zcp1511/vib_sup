% clear;
load('rbt_frq');
load('rbt_baseQR.mat')

numb_link=6;
a = rbt_frq.a; % sin coeffs
b = rbt_frq.b; % cos coeffs
c = rbt_frq.c; % p0 coeffs
Total_Time=15;
t=0:0.001:Total_Time;
w = (2 * pi) / Total_Time;
q=[];
qd=[];
qdd=[];
for i=1:numb_link
    [q(:,i),qd(:,i),qdd(:,i)] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
end
%轨迹前后加入一段静止轨迹
ts=0:0.001:0.499;
te=ts+Total_Time+0.501;
qss=[];qse=[];qdss=[];qdse=[];qddss=[];qddse=[];
for i=1:size(ts,2)
    qss(i,:)=q(1,:);
    qse(i,:)=q(end,:);
    qdss(i,:)=qd(1,:);
    qdse(i,:)=qd(end,:);
    qddss(i,:)=qdd(1,:);
    qddse(i,:)=qdd(end,:);
end
t_all=[ts,t+0.5,te];
q_all=[qss;q;qse];
qd_all=[qdss;qd;qdse];
qdd_all=[qddss;qdd;qddse];
traj_dataq = [t_all', q_all];
traj_dataqd = [t_all', qd_all];
traj_dataqdd = [t_all', qdd_all];

%%
%% 建立机器人DH参数，初始姿态为竖直
L(1)=Link('d',0.00,'a',0.00,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');
robot=SerialLink(L,'name','zme');
robot.gravity = [0; 0; 9.80665];
%%
E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
num_samples = size(q_all,1);
num_base_params = size(E1, 2);
alldata = out.TAUtest.Data;
TAU_filt1=alldata(1:6,:)';
% 预分配内存加速
HG = zeros(num_samples * numb_link, num_base_params);
RTAU = zeros(num_samples * numb_link, 1);
gamma = 50;
fprintf('正在构建回归矩阵...\n');
for i=1:num_samples
    % Y_observation 返回的是 [numb_link x num_standard_params]
    Y_temp = Y_observation(robot, q_all(i,:), qd_all(i,:), qdd_all(i,:),[],gamma); 
    Y_temp1 = Y_observation(robot, q_all(i,:), qd_all(i,:), qdd_all(i,:),[],100);
    % 映射到最小参数集
    row_start = (i-1)*numb_link + 1;
    row_end = i*numb_link;
    
    HG(row_start:row_end, :) = Y_temp * E1;
    HG1(row_start:row_end, :) = Y_temp1 * E1;
    RTAU(row_start:row_end, :) = TAU_filt1(i, :)'; 
end

%% 方法1：标准最小二乘法 (作为优化的初值)
fprintf('正在执行最小二乘法(LS)...\n');
PA_LS = (HG1' * HG1) \ (HG1' * RTAU); % 推荐用左除 \ 代替 pinv，速度更快且精度更高
%% 方法2：带 Stribeck 模型的非线性优化辨识
fprintf('正在执行 Stribeck 摩擦模型优化辨识...\n');

% ---------------------------------------------------------
% 1. 变量定义与初值设置
% ---------------------------------------------------------
N = numb_link; % 关节数

% (1) 线性基础参数初值 (来自最小二乘法)
x0_base = PA_LS; 
num_base = length(x0_base);

% (2) 非线性 Stribeck 参数初值 (这是新增的)
% 我们需要为每个关节辨识 2 个额外参数: 
%   x_strib(1:N) -> Delta_F (Fs - Fc)
%   x_strib(N+1:2N) -> vs (Stribeck 速度)
x0_deltaF = 0.5 * ones(N, 1);    % 假设静摩擦比库伦摩擦大 0.5 Nm
x0_vs     = 0.05 * ones(N, 1);   % 假设 Stribeck 速度为 0.05 rad/s
x0_strib  = [x0_deltaF; x0_vs];

% 合并所有优化变量
x0_all = [x0_base; x0_strib];

% ---------------------------------------------------------
% 2. 设置参数上下限 (约束)
% ---------------------------------------------------------
% 基础参数约束 (无约束或根据物理意义加约束)
lb_base = -inf(num_base, 1);
ub_base =  inf(num_base, 1);

% Stribeck 参数必须有物理约束，否则容易发散
% Delta_F >= 0 (静摩擦通常大于等于库伦摩擦)
lb_deltaF = 0*ones(N, 1);  
ub_deltaF = 15 * ones(N, 1); % 设一个合理上限

% vs > 0 (Stribeck 速度必须为正，且通常很小)
lb_vs = 1e-4 * ones(N, 1); 
ub_vs = 1 * ones(N, 1);    % 超过 1rad/s 通常不是 Stribeck 现象了

% 合并约束
lb = [lb_base; lb_deltaF; lb_vs];
ub = [ub_base; ub_deltaF; ub_vs];

% 在主程序中计算权重向量
% 计算每个关节实测力矩的标准差 (std)，用于归一化
tau_std = std(TAU_filt1); % [1 x 6]
% 防止除以0，加个小量
weights_per_joint = 1 ./ (tau_std + 1e-4); 
weights_vec = repmat(weights_per_joint, num_samples, 1); 
weights_vec = weights_vec(:); % 转为列向量
weights_vec = ones(num_samples,1)';

if isempty(gcp('nocreate'))
    try 
        parpool; % 开启并行池以加速 MultiStart
    catch
        warning('无法开启并行池，将使用单核运行');
    end
end
% ---------------------------------------------------------
% 3. 配置优化选项
% ---------------------------------------------------------
options = optimoptions('lsqnonlin', ...
    'Algorithm', 'trust-region-reflective', ...
    'Display', 'iter', ...
    'MaxIterations', 200, ...      % 非线性更难收敛，增加迭代次数
    'StepTolerance', 1e-8, ...
    'FunctionTolerance', 1e-8, ...
    'UseParallel', true);          % 建议开启并行加速

% ---------------------------------------------------------
% 4. 执行优化
% ---------------------------------------------------------
% 这里的核心是定义新的残差函数 cost_stribeck

[x_opt, resnorm, residual, exitflag] = lsqnonlin(...
    @(x) cost_stribeck_func(x, HG, RTAU, qd_all, num_base, N, gamma), ...
    x0_all, lb, ub, options);

% ---------------------------------------------------------
% 5. 结果分离
% ---------------------------------------------------------
PA_Opt_Base = x_opt(1:num_base);         % 辨识出的基础参数(含Fc, Fv)
PA_DeltaF   = x_opt(num_base+1 : num_base+N); % (Fs - Fc)
PA_vs       = x_opt(num_base+N+1 : end);      % vs

fprintf('辨识完成。\n');
%% 结果验证与绘图 (适配 Stribeck 模型)

% ---------------------------------------------------------
% 1. 重新计算预测力矩 (关键步骤)
% ---------------------------------------------------------
% A. 计算 LS (最小二乘) 预测值 - 仅包含线性部分
% 注意：LS 只能预测它"认识"的线性参数，无法预测 Stribeck 现象
tau_pred_LS = HG * PA_LS; 

% B. 计算 Optimization (Stribeck优化) 预测值
% 必须包含: 线性基础部分 + Stribeck 非线性部分
% 提取优化后的参数
num_base_params = size(E1, 2); % 基础参数个数
N = numb_link;                 % 关节数

param_base   = x_opt(1:num_base_params);          % 基础参数
param_deltaF = x_opt(num_base_params+1 : num_base_params+N); % Delta F
param_vs     = x_opt(num_base_params+N+1 : end);  % vs

% (B1) 线性部分贡献
tau_opt_linear = HG * param_base;

% (B2) Stribeck 非线性部分贡献
% 准备数据结构 (展平 qd 以匹配 HG 的行顺序)
qd_vec = qd_all'; 
qd_vec = qd_vec(:); % [N*samples x 1]

% 扩展参数以匹配数据长度
Delta_F_big = repmat(param_deltaF, num_samples, 1);
vs_big      = repmat(param_vs, num_samples, 1);

% 计算指数项 (与优化函数中的逻辑保持一致)
term_exp = exp( -(abs(qd_vec) ./ (vs_big + 1e-9)).^2 );
tau_opt_stribeck = Delta_F_big .* term_exp .* tanh(gamma * qd_vec);

% (B3) 总预测力矩
tau_pred_Opt = tau_opt_linear + tau_opt_stribeck;

% ---------------------------------------------------------
% 2. 数据重塑与误差计算
% ---------------------------------------------------------
% 重塑为 [样本数 x 关节数] 以便绘图
% 注意：HG 的排列是 [sample1_j1; sample1_j2...], 所以 reshape 后需要转置
TAU_pred_LS_reshaped  = reshape(tau_pred_LS,  [numb_link, num_samples])';
TAU_pred_Opt_reshaped = reshape(tau_pred_Opt, [numb_link, num_samples])';

% 计算 RMS 误差
rms_LS  = sqrt(mean((TAU_filt1 - TAU_pred_LS_reshaped).^2));
rms_Opt = sqrt(mean((TAU_filt1 - TAU_pred_Opt_reshaped).^2));

fprintf('\n=== 辨识结果对比 (RMSE) ===\n');
fprintf('关节 \t 最小二乘(LS) \t Stribeck优化(Opt) \t 提升幅度\n');
for i = 1:numb_link
    improve = (rms_LS(i) - rms_Opt(i)) / rms_LS(i) * 100;
    fprintf(' J%d \t %.4f \t\t %.4f \t\t %.2f%%\n', ...
        i, rms_LS(i), rms_Opt(i), improve);
end

% ---------------------------------------------------------
% 3. 绘图对比 (力矩跟踪)
% ---------------------------------------------------------
figure(1); clf;
set(gcf, 'Name', 'Stribeck模型辨识效果对比', 'Color', 'w');

for i=1:6
    % 计算子图位置
    idx_plot = 2*i-1;
    idx_res  = 2*i;
    
    % --- 左列: 力矩跟踪 ---
    subplot(6, 2, idx_plot);
    plot(TAU_filt1(:,i), 'k', 'LineWidth', 1.0); hold on;
    plot(TAU_pred_LS_reshaped(:,i), 'b--', 'LineWidth', 0.8);
    plot(TAU_pred_Opt_reshaped(:,i), 'r-.', 'LineWidth', 1.2);
    
    if i == 1
        legend('实测', 'LS(线性)', 'Opt(Stribeck)', 'Location', 'best');
        title('力矩跟踪效果');
    end
    ylabel(['J', num2str(i), ' (Nm)']);
    grid on; axis tight;
    
    % --- 右列: 残差对比 ---
    subplot(6, 2, idx_res);
    res_LS = TAU_filt1(:,i) - TAU_pred_LS_reshaped(:,i);
    res_Opt = TAU_filt1(:,i) - TAU_pred_Opt_reshaped(:,i);
    
    plot(res_LS, 'b', 'Color', [0.6 0.6 1]); hold on; % 浅蓝
    plot(res_Opt, 'r', 'LineWidth', 1.0);            % 深红
    
    if i == 1
        legend('LS残差', 'Stribeck残差');
        title('残差分布');
    end
    grid on; axis tight;
end

% ---------------------------------------------------------
% 4. (进阶) 绘制摩擦力-速度曲线 (Stribeck 曲线验证)
% ---------------------------------------------------------
% 这是验证 Stribeck 是否成功的关键图
figure(2); clf;
set(gcf, 'Name', '摩擦力矩 vs 速度', 'Color', 'w');

for i = 1:6
    subplot(2, 3, i);
    
    % X轴: 速度, Y轴: 残差力矩 (去除惯性和重力后的力矩 ≈ 摩擦力)
    % 这里我们用一种近似方法：画出模型预测的摩擦力曲线
    
    % 提取该关节的摩擦参数
    % 注意：你需要知道 params_base 中哪两个是该关节的 Fv 和 Fc
    % 这取决于你的最小参数集排序。
    % 这里仅绘制 "Stribeck非线性部分" 叠加在 "总摩擦" 上的示意
    
    v_test = linspace(-1.0, 1.0, 100); % 测试速度范围
    
    % 绘制辨识出的非线性 Stribeck 效应曲线
    Delta_F_i = param_deltaF(i);
    vs_i      = param_vs(i);
    
    tau_strib_curve = Delta_F_i .* exp(-(abs(v_test)./(vs_i)).^2) .* sign(v_test);
    
    plot(v_test, tau_strib_curve, 'r-', 'LineWidth', 2);
    title(['J', num2str(i), ' Stribeck增量']);
    xlabel('速度 (rad/s)'); ylabel('非线性摩擦力矩 (Nm)');
    grid on;
    
    % 在图上标注辨识出的参数
    text(min(xlim), max(ylim)*0.9, ...
        sprintf('\\Delta F=%.3f\n v_s=%.3f', Delta_F_i, vs_i), ...
        'FontSize', 8, 'Color', 'r');
end
%% 

rbt_PA_ID.PALS = PA_LS;
rbt_PA_ID.PAOPT = PA_Opt_Base;
rbt_PA_ID.PADF = param_deltaF;
rbt_PA_ID.PAvs = PA_vs;
filename = 'rbt_PA_ID.mat';
save(filename,'rbt_PA_ID');
% =========================================================
% 辅助函数：计算含 Stribeck 摩擦的残差
% =========================================================
function res = cost_stribeck_func(x, HG, RTAU, qd, num_base, N, gamma)
    % 1. 拆解变量
    x_base   = x(1:num_base);
    delta_F  = x(num_base+1 : num_base+N); % 长度 N
    v_s      = x(num_base+N+1 : end);      % 长度 N
    
    % 2. 计算基础动力学部分 (线性部分: 刚体 + Fv + Fc)
    % 公式: tau_lin = Y * pi
    tau_linear = HG * x_base; 
    
    % 3. 计算额外的 Stribeck 非线性部分
    % 公式: tau_strib = (Fs - Fc) * exp(-|qd/vs|^2) * sign(qd)
    % 注意：HG 是一长列向量堆叠 (sample1_j1..jN, sample2_j1..jN...)
    % 所以我们需要 reshape qd 或按元素对应计算
    
    num_samples = size(qd, 1);
    tau_stribeck = zeros(size(RTAU));
    
    % 为了向量化计算，我们需要处理 qd 的结构
    % qd 是 [samples x N]，但 RTAU 是 [(samples*N) x 1]
    % 让我们展开 qd 以匹配 RTAU 的排列顺序
    qd_vec = qd'; % 转置为 [N x samples]
    qd_vec = qd_vec(:); % 展平为 [N*samples x 1] (j1_s1, j2_s1, ..., j1_s2...)
    
    % 同样，我们需要扩展 Stribeck 参数以匹配这个长向量
    % Delta_F 和 v_s 都是 N 个参数，需要重复 num_samples 次
    Delta_F_big = repmat(delta_F, num_samples, 1);
    vs_big      = repmat(v_s, num_samples, 1);
    
    % Stribeck 力矩计算 (使用高斯形式 delta=2，更平滑)
    % 加上一个极小值 eps 防止除以 0
    term_exp = exp( -(abs(qd_vec) ./ (vs_big + 1e-9)).^2 );
    tau_stribeck = Delta_F_big .* term_exp .* tanh(gamma * qd_vec);
    
    % 模型预测力矩 = 线性部分 + Stribeck部分
    tau_pred = tau_linear + tau_stribeck;
    % 4. 计算总残差

    res = tau_pred - RTAU;
    % % 4. 计算原始残差
    % raw_res = tau_pred - RTAU;
    % res = raw_res .* weights;

    % --- 加权策略 ---
    % 找出低速点 (例如速度小于 0.1 rad/s)
    % low_speed_idx = abs(qd) < 0.01; 
    % 
    % % 创建权重向量: 低速点权重设为 10，高速点设为 1
    % weights = ones(size(raw_res));
    % weights(low_speed_idx) = 1.0; % 强迫优化器重视低速区
    % 
    % % 加权残差
    % res = raw_res .* weights;
        % === 新增修改：极低速死区过滤 ===
    % 目的：忽略速度小于 0.01 rad/s 的数据，防止零速噪声干扰
    dead_zone_threshold = 0.02; 
    
    % 找到速度绝对值小于阈值的索引
    ignore_idx = abs(qd_vec) < dead_zone_threshold;
    
    % 强制将这些点的残差设为 0
    % 优化器 lsqnonlin 会认为这些点完美匹配，从而不产生梯度
    res(ignore_idx) = 0;

end