% clear;
load('rbt_frq');
load('rbt_baseQR.mat')
t=0:0.01:15;
numb_link=6;
q=rbt_frq.q;
qd=rbt_frq.qd;
qdd=rbt_frq.qdd;

traj_dataq = [t', q];
traj_dataqd = [t', qd];
traj_dataqdd = [t', qdd];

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
num_samples = size(q,1);
num_base_params = size(E1, 2);
alldata = out.TAUtest.Data;
TAU_filt1=alldata(1:6,:)';
% 预分配内存加速
HG = zeros(num_samples * numb_link, num_base_params);
RTAU = zeros(num_samples * numb_link, 1);

fprintf('正在构建回归矩阵...\n');
for i=1:num_samples
    % Y_observation 返回的是 [numb_link x num_standard_params]
    Y_temp = Y_observation(robot, q(i,:), qd(i,:), qdd(i,:)); 
    
    % 映射到最小参数集
    row_start = (i-1)*numb_link + 1;
    row_end = i*numb_link;
    
    HG(row_start:row_end, :) = Y_temp * E1;
    RTAU(row_start:row_end, :) = TAU_filt1(i, :)'; 
end

%% 方法1：标准最小二乘法 (作为优化的初值)
fprintf('正在执行最小二乘法(LS)...\n');
PA_LS = (HG' * HG) \ (HG' * RTAU); % 推荐用左除 \ 代替 pinv，速度更快且精度更高
%% 方法2：带 Stribeck 模型的非线性优化辨识
fprintf('正在执行 Stribeck 摩擦模型优化辨识...\n');

% 第一步：计算线性模型的残差 (Remove Linear Dynamics)
% -------------------------------------------------------------------------
% PA_LS 是你之前算好的标准最小参数集结果 (含 Inertia, Gravity, Fv, Fc)
tau_linear_pred = HG * PA_LS; 

% 计算残差：理论上 Res_Linear ≈ Stribeck_Term + Noise
tau_resid_linear = RTAU - tau_linear_pred;
% 变量定义与初值设置
% ---------------------------------------------------------
N = numb_link; % 关节数 (6)

% 准备速度向量 (必须与 RTAU 的排列顺序一致)
% RTAU 排列是 [Sample1_J1; Sample1_J2...; Sample2_J1...]
% qd 原始是 [num_samples x N]
qd_vec = qd';        % 转置为 [N x num_samples]
qd_vec = qd_vec(:);  % 展平为 [N*num_samples x 1]

% -------------------------------------------------------------------------
% 第三步：仅针对残差优化 Stribeck 参数
% -------------------------------------------------------------------------
% 变量: [Delta_F(1..6); vs(1..6)] 共 12 个变量
% 初值
x0_deltaF = 5 * ones(N, 1);   % 猜测静摩擦增量
x0_vs     = 0.1 * ones(N, 1);  % 猜测 Stribeck 速度
x0_strib  = [x0_deltaF; x0_vs];

% 上下限
lb_strib = [zeros(N,1); 1e-4*ones(N,1)]; % DeltaF >= 0, vs > 0
ub_strib = [20*ones(N,1); 5*ones(N,1)];

% 权重计算 (关键！)
% 即使是残差，J1 的残差波动可能还是比 J6 大，所以还是要加权
% 将残差按关节拆分，计算每个关节残差的标准差
resid_reshaped = reshape(tau_resid_linear, [N, num_samples])'; % [Samples x N]
resid_std = std(resid_reshaped);
weights_per_joint = 1 ./ (resid_std + 1e-5);
% 扩展权重向量
weights_vec = repmat(weights_per_joint(:), 1, num_samples)'; % [N x Samples]
weights_vec = weights_vec(:); % [N*num_samples x 1]

% 优化选项
options = optimoptions('lsqnonlin', ...
    'Algorithm', 'trust-region-reflective', ...
    'Display', 'iter', ...
    'MaxIterations', 100, ...
    'StepTolerance', 1e-8, ...
    'FunctionTolerance', 1e-8);

% 执行优化：拟合目标是 (Stribeck_Model - Linear_Residual)
fprintf('开始拟合残差曲线...\n');
[x_strib_opt, resnorm, ~, exitflag] = lsqnonlin(...
    @(x) cost_stribeck_only(x, qd_vec, tau_resid_linear, N, weights_vec), ...
    x0_strib, lb_strib, ub_strib, options);

% -------------------------------------------------------------------------
% 第四步：结果整合与解析
% -------------------------------------------------------------------------
PA_DeltaF_Step2 = x_strib_opt(1:N);
PA_vs_Step2     = x_strib_opt(N+1:end);

fprintf('\n=== 两步法辨识结果 ===\n');
fprintf('关节 \t Delta F (Nm) \t vs (rad/s)\n');
for i=1:N
    fprintf(' J%d \t %.4f \t\t %.4f\n', i, PA_DeltaF_Step2(i), PA_vs_Step2(i));
end

% -------------------------------------------------------------------------
% 第五步：验证与绘图 (Friction-Velocity Curve)
% -------------------------------------------------------------------------
% 计算最终总预测力矩
Delta_F_big = repmat(PA_DeltaF_Step2, 1, num_samples)'; 
Delta_F_big = Delta_F_big(:);

vs_big = repmat(PA_vs_Step2, 1, num_samples)';
vs_big = vs_big(:);

tau_strib_pred = Delta_F_big .* exp(-(abs(qd_vec)./vs_big).^2) .* sign(qd_vec);
tau_final_pred = tau_linear_pred + tau_strib_pred;

% 绘图：残差拟合效果 (Stribeck 曲线可视化)
figure(101); clf;
set(gcf, 'Name', 'Stribeck残差拟合分析', 'Color', 'w');

for i = 1:6
    subplot(2, 3, i);
    
    % 1. 绘制“线性残差散点图” (这是去除重力惯性后的“纯摩擦残差”)
    % X轴：速度，Y轴：残差力矩
    curr_v = qd(:, i);
    curr_resid = resid_reshaped(:, i);
    
    % 散点图 (灰色背景)
    scatter(curr_v, curr_resid, 10, [0.7 0.7 0.7], 'filled', 'MarkerFaceAlpha', 0.5); 
    hold on;
    
    % 2. 绘制辨识出的 Stribeck 曲线
    v_test = linspace(min(curr_v), max(curr_v), 200);
    strib_curve = PA_DeltaF_Step2(i) .* exp(-(abs(v_test)./PA_vs_Step2(i)).^2) .* sign(v_test);
    
    plot(v_test, strib_curve, 'r-', 'LineWidth', 2.5);
    
    % 3. 装饰
    title(['Joint ', num2str(i)]);
    xlabel('Velocity (rad/s)');
    ylabel('Residual Torque (Nm)');
    grid on;
    xlim([-1.0, 1.0]); % 聚焦低速区查看
    
    % 标注参数
    text(min(xlim)*0.8, max(ylim)*0.8, ...
        sprintf('\\DeltaF=%.2f\nvs=%.3f', PA_DeltaF_Step2(i), PA_vs_Step2(i)), ...
        'Color', 'r', 'FontWeight', 'bold');
end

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

param_base   = PA_LS;          % 基础参数
param_deltaF = PA_DeltaF_Step2; % Delta F
param_vs     = PA_vs_Step2;  % vs

% (B1) 线性部分贡献
tau_opt_linear = tau_pred_LS;

% (B2) Stribeck 非线性部分贡献
% 准备数据结构 (展平 qd 以匹配 HG 的行顺序)

% 扩展参数以匹配数据长度
Delta_F_big = repmat(param_deltaF, num_samples, 1);
vs_big      = repmat(param_vs, num_samples, 1);

% 计算指数项 (与优化函数中的逻辑保持一致)
term_exp = exp( -(abs(qd_vec) ./ (vs_big + 1e-9)).^2 );
tau_opt_stribeck = Delta_F_big .* term_exp .* sign(qd_vec);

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

%% === 辅助函数：残差拟合代价函数 ===
function res = cost_stribeck_only(x, qd_vec, tau_resid_linear, N, weights)
    % 解包变量
    delta_F = x(1:N);
    v_s     = x(N+1:end);
    
    num_total_points = length(qd_vec);
    num_samples = num_total_points / N;
    
    % 扩展变量以匹配数据
    % 假设 qd_vec 排列方式为 [J1_t1; J2_t1...; J1_t2...] (Interleaved)
    Delta_F_big = repmat(delta_F, num_samples, 1); 
    vs_big      = repmat(v_s, num_samples, 1);
    
    % 计算模型预测值
    tau_strib_model = Delta_F_big .* exp(-(abs(qd_vec)./(vs_big+1e-9)).^2) .* sign(qd_vec);
    
    % 计算原始残差 (模型 - 实际线性残差)
    raw_res = tau_strib_model - tau_resid_linear;
    
    % 加权
    res = raw_res .* weights;
    
    % === 新增修改：极低速死区过滤 ===
    % 目的：忽略速度小于 0.01 rad/s 的数据，防止零速噪声干扰
    dead_zone_threshold = 0.02; 
    
    % 找到速度绝对值小于阈值的索引
    ignore_idx = abs(qd_vec) < dead_zone_threshold;
    
    % 强制将这些点的残差设为 0
    % 优化器 lsqnonlin 会认为这些点完美匹配，从而不产生梯度
    res(ignore_idx) = 0;
end