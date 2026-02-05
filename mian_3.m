% clear,clc,close all;

set(0,'defaultfigurecolor','w');
color_1=[252 41 30]/255;
color_2=[250 200 205]/255;
color_3=[219 249 244]/255;
color_4=[54 195 201]/255;
color_5=[0 70 222]/255;
%% 建立机器人DH参数，初始姿态为竖直
L(1)=Link('d',0.00,'a',0.00,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');

% 设置关节限位
% L(1).qlim=[-pi       pi];
% L(2).qlim=[-pi/2   5*pi/6];
% L(3).qlim=[-pi     5*pi/12];
% L(4).qlim=[-pi       pi];
% L(5).qlim=[-2*pi/3 2*pi/3];
% L(6).qlim=[-pi       pi];
L(1).qlim = deg2rad([-180, 180]);
L(2).qlim = deg2rad([-90, 150]); 
L(3).qlim = deg2rad([-180, 75]);
L(4).qlim = deg2rad([-400, 400]);
L(5).qlim = deg2rad([-125, 120]);
L(6).qlim = deg2rad([-400, 400]);
% 设置动力学参数
% Link 1
L(1).m = 120; 
L(1).r = [0, 0, 0.2]; 
L(1).I = [10,  0,  0;    % Ixx, Ixy, Ixz
           0, 10,  0;    % Iyx, Iyy, Iyz
           0,  0, 12];   % Izx, Izy, Izz

L(2).m = 130; 
L(2).r = [0.1, 0.2, 0]; 
L(2).I = [25,  0,  0;
           0, 22,  0;
           0,  0, 20];

L(3).m = 78; 
L(3).r = [0.28, 0, 0];  
L(3).I = [ 2,  0,  0;
           0, 15,  0;
           0,  0, 15];

L(4).m = 38; 
L(4).r = [0, 0, 0.4];   
L(4).I = [ 1,  0,  0;
           0,  5,  0;
           0,  0,  5];

L(5).m = 20; 
L(5).r = [0, 0, 0]; 
L(5).I = [0.5,  0,   0;
           0, 0.5,   0;
           0,   0, 0.3];

L(6).m = 5; 
L(6).r = [0, 0, 0.02]; 
L(6).I = [0.05,    0,   0;
             0, 0.05,   0;
             0,    0, 0.1];

% --- 摩擦与传动 (这对计算出的力矩数值影响很大) ---
% 工业机器人为了高刚性，摩擦很大。仿真中给一个小值避免除零或震荡。
for i=1:6
    L(i).m = L(i).m * 1.0; % 如果觉得力矩太大，可以调节这个系数 (例如 0.8)
    L(i).B = 0.05;       % 粘性摩擦 (Viscous friction)
    L(i).Tc = 0.50;   % 库伦摩擦 (Coulomb friction: [Tc+ Tc-])
    L(i).Jm = 0; 
    L(i).G = 1; 
end
% L(1).m = 120; L(2).m = 130; L(3).m = 100;
% L(4).m = 50; L(5).m = 20; L(6).m = 5;
% %L(7).m = 0.204;
% 
% % 惯性张量
% L(1).I = [0.003712 0 0; 0 0.003371 0.0; 0 0.0 0.001273];
% L(2).I = [0.001544 0.0 0; 0.0 0.000431 0; 0 0 0.00159];
% L(3).I = [0.01256 0 0; 0 0.01252 0; 0 0 0.001381];
% L(4).I = [0.000905 0 0; 0 0.000468 0; 0 0.0 0.001108];
% L(5).I = [0.0067 0 0; 0 0.006688 0.0; 0 0.0 0.000658];
% L(6).I = [0.000157 0 0; 0 0.0001 0; 0 0 0.000185];
% %L(7).I = [0.000069 0 0; 0 0.000069 0; 0 0 0.000125];
% 
% % 质心距坐标系的距离
% L(1).r=[0;0.0;-0.0759];
% L(2).r=[0.0;-0.042;0.0];
% L(3).r=[0.0051;0.0;0.1273];
% L(4).r=[-0.021;-0.03646;0];
% L(5).r=[0;0;-0.1683];
% L(6).r=[0;-0.01126;0];
%L(7).r=[0;0;-0.01];
% 
% % 粘滞摩擦
% L(1).B = 0.9; L(2).B = 0.9; L(3).B = 0.9;
% L(4).B = 0.9; L(5).B = 0.9; L(6).B = 0.9;
% 
% % 库伦摩擦
% L(1).Tc = 0.9; L(2).Tc = 0.9; L(3).Tc = 0.9;
% L(4).Tc = 0.9; L(5).Tc = 0.9; L(6).Tc = 0.9;

% 根据连杆信息构建机器人
robot=SerialLink(L,'name','zme');
robot.gravity = [0; 0; 9.81];
%% QR分解寻找最小参数集
numb_link=robot.n;
q_min=-pi;
q_max=pi;
qd_max=pi;
q2d_max=pi;

PA = []; 
for i = 1:robot.n
    L = robot.links(i);
    
    % 1. 获取原始参数
    m = L.m;
    r = L.r; % 这是一个 1x3 或 3x1 向量
    r = r(:); % 强制转为 3x1 列向量
    I_com = L.I; % 绕质心的惯量 (3x3)
    
    % 2. [关键] 应用平行轴定理 (Parallel Axis Theorem);I_origin = I_com + m * ( (r'*r)*eye(3) - r*r' ),这一步将惯量从质心移到连杆坐标系原点
    I_origin = I_com + m * ((r' * r) * eye(3) - r * r');
    
    % 3. 提取惯量分量 (使用转换后的 I_origin)
    vec_I = [I_origin(1,1); I_origin(1,2); I_origin(1,3); 
             I_origin(2,2); I_origin(2,3); I_origin(3,3)];
    
    % 4. 组装刚体参数
    PA = vertcat(PA, m, m*r, vec_I);
end

% 5. 提取摩擦参数
fric_vis = zeros(robot.n, 1);
fric_cou = zeros(robot.n, 1);
for i = 1:robot.n
    fric_vis(i) = robot.links(i).B;
    fric_cou(i) = robot.links(i).Tc(1);
end
PA = vertcat(PA, fric_vis, fric_cou);

%构建超定回归矩阵
W = [];
for i = 1:20
    q_rnd = q_min + (q_max - q_min).*rand(numb_link,1);
    qd_rnd = -qd_max + 2*qd_max.*rand(numb_link,1);
    q2d_rnd = -q2d_max + 2*q2d_max.*rand(numb_link,1);
    Y = Y_observation(robot,q_rnd,qd_rnd,q2d_rnd);
    W = vertcat(W,Y);
end
%QR分解
[Q,R,E] = qr(W);
bb = rank(W);
R1 = R(1:bb,1:bb);
R2 = R(1:bb,bb+1:end);
beta = R1\R2;
beta(abs(beta)<sqrt(eps)) = 0;

% Make sure that the relation holds
W1 = W*E(:,1:bb);
W2 = W*E(:,bb+1:end);
if norm(W2 - W1*beta) > 1e-6
    fprintf('Found realationship between W1 and W2 is not correct\n');
    return
end

%根据QR分解确定最小参数集
pi1 = E(:,1:bb)'*PA;     % independent paramters
pi2 = E(:,bb+1:end)'*PA; % dependent paramteres
%以下三种表达式等价
PA_base = pi1 + beta*pi2;
pi_base2 = [eye(bb) beta]*[pi1;pi2];
pi_base3 = [eye(bb) beta]*E'*PA;
rbt_baseQR = struct;
rbt_baseQR.numberOfBaseParameters = bb;
rbt_baseQR.permutationMatrix = E;
rbt_baseQR.beta = beta;
filename = 'rbt_baseQR.mat';
save(filename,'rbt_baseQR')
%% 激励轨迹优化 - MultiStart + SQP 版
if isempty(gcp('nocreate'))
    try 
        parpool; % 开启并行池以加速 MultiStart
    catch
        warning('无法开启并行池，将使用单核运行');
    end
end
% 1. 获取关节限位与基础设置
q_min = robot.qlim(:, 1);
q_max = robot.qlim(:, 2);
nvars = robot.n * 11; 
E1 = rbt_baseQR.permutationMatrix(:, 1:rbt_baseQR.numberOfBaseParameters);

% 2. 优化变量边界设置 (lb, ub)
% 建议：傅里叶系数的上下界不要设得太大，否则很难收敛
coeff_limit = 0.7; 

lb = []; ub = [];
x0_central = zeros(nvars, 1); % 准备一个“中心初始点”

for i = 1:robot.n
    % 构造 lb/ub
    % 结构: [a(5), b(5), c(1)]
    % c 的范围限制在关节限位内，留 0.1 余量
    c_lb_i = q_min(i) + 0.1;
    c_ub_i = q_max(i) - 0.1;

    lb = [lb; -coeff_limit * ones(10,1); c_lb_i];
    ub = [ub;  coeff_limit * ones(10,1); c_ub_i];

    % --- 关键步骤：构造一个必然可行的初始猜测点 x0 ---
    % 将 a, b 系数设为 0 (静止)，将 c 设为关节中间位置
    % 这能确保 MultiStart 至少有一个点是绝对安全不报错的
    idx_start = (i-1)*11 + 1;
    x0_central(idx_start:idx_start+9) = 0;      % a, b = 0
    x0_central(idx_start+10)          = (q_min(i) + q_max(i)) / 2; % c = center
end

%MultiStart + fmincon 设置 ---

% 1. 配置局部求解器 (fmincon) 的选项
% 注意：这里 UseParallel 设为 false，因为我们将在 MultiStart 层级进行并行
% 如果这里也开并行，会导致任务调度冲突，反而变慢
options_local = optimoptions('fmincon', ...
    'Algorithm', 'sqp', ...             % SQP 对非线性约束极其高效
    'Display', 'none', ...              % 局部求解时不刷屏，只由 MultiStart 汇报
    'MaxFunctionEvaluations', 20000, ...% 保证有足够的计算步数
    'MaxIterations', 1000, ...
    'StepTolerance', 1e-8, ...
    'ConstraintTolerance', 1e-3, ...
    'UseParallel', false);            

% 2. 创建优化问题结构 (Problem Structure)
problem = createOptimProblem('fmincon', ...
    'objective', @(x)condition_function_fast(x, robot, E1), ...
    'x0', x0_central, ...               %以此为基础
    'lb', lb, 'ub', ub, ...
    'nonlcon', @(x)constraints_fast(x, robot), ...
    'options', options_local);

% 3. 配置全局多起点求解器 (MultiStart)
ms = MultiStart;
ms.UseParallel = true;  % 【重要】在这里开启并行，同时跑多个 fmincon
ms.Display = 'iter';    % 显示全局搜索进度

% 设定尝试的起点数量
% 20-50 次通常足够。它会随机生成 20 个初始点，加上我们给的 x0_central
num_start_points = 20; 

fprintf('开始 MultiStart 全局优化 (共 %d 个起点)...\n', num_start_points + 1);
t_start = tic;

% 4. 运行优化
% run(ms, problem, N) 会自动在 lb 和 ub 之间随机生成 N 个点，并运行 fmincon
[x_opt, fval, exitflag, output, solutions] = run(ms, problem, num_start_points);

t_end = toc(t_start);

% --- 结果输出 ---
fprintf('\n================ 优化完成 ================\n');
fprintf('耗时: %.2f 分钟\n', t_end/60);
fprintf('最佳条件数 (Min Cond): %.4f\n', fval);
fprintf('收敛状态 (ExitFlag): %d\n', exitflag);

% 如果想看前 5 个最好的解（以此判断是否陷入局部最优）
disp('前 5 个局部最优解的条件数:');
for k = 1:min(5, length(solutions))
    fprintf('Rank %d: %.4f\n', k, solutions(k).Fval);
end
%% 
% 轨迹生成
ab = reshape(x_opt,[11,numb_link]);
a = ab(1:5,:); % sin coeffs
b = ab(6:10,:); % cos coeffs
c = ab(11,:); % p0 coeffs
Total_Time=15;
t=0:0.01:Total_Time;
w = (2 * pi) / Total_Time;
q=[];
qd=[];
qdd=[];
for i=1:numb_link
    [q(:,i),qd(:,i),qdd(:,i)] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
end
rbt_frq.a = a;
rbt_frq.b = b;
rbt_frq.c = c;
rbt_frq.q = q;
rbt_frq.qd = qd;
rbt_frq.qdd = qdd;
filename = 'rbt_frq.mat';
save(filename,'rbt_frq')
figure
subplot(3,1,1)
plot(t,q)
ylabel('$q$','interpreter','latex')
grid on
legend('q1','q2','q3','q4','q5','q6','q7')
subplot(3,1,2)
plot(t,qd)
ylabel('$\dot{q}$','interpreter','latex')
grid on
legend('qd1','qd2','qd3','qd4','qd5','qd6','qd7')
subplot(3,1,3)
plot(t,qdd)
ylabel('$\ddot{q}$','interpreter','latex')
grid on
legend('q2d1','q2d2','q2d3','q2d4','q2d5','q2d6','q2d7')

%% 参数辨识 (数据预处理与构建回归矩阵)
for i=1:size(q,1)
    tau_dyn=rne(robot,q(i,:), qd(i,:), qdd(i,:),[0 0 9.80665])';
    % tau_viscous = fric_viscous.* qd(i, :)';           
    % kk = 100;
    % tau_coulomb = fric_coulomb.* tanh(kk * qd(i, :)'); 
    % xsj = zeros(6, 1);%暂时不加噪声
    TAU0(i, :)=tau_dyn;
end
xsj = 0.4*randn(size(TAU0));
TAU = TAU0 + xsj;
% TAU_filt = TAU;
% fs = size(TAU,1);
% fc = 30;      % 建议：截止频率通常设低一点(10-20Hz)，具体视机器人动态而定
% order = 4;
% Wn = fc / (fs/2);
% [bb_filt, aa_filt] = butter(order, Wn, 'low'); % 避免变量名 bb 冲突，改名
% 
% % 滤波 (零相位滤波)
% TAU_filt = zeros(size(TAU));
% for i=1:numb_link
%     TAU_filt(:,i) = filtfilt(bb_filt, aa_filt, TAU(:,i));
% end
TAU_filt =torque_denoise_wav(TAU);
% 注意：对 q, qd, qdd 最好也进行同样的滤波处理，保证相位一致性
% (假设你的 q, qd, qdd 是从编码器差分得来的，这里省略该步骤，实际建议加上)

% 构建全数据回归矩阵 (HG) 与 力矩向量 (RTAU)
load('rbt_baseQR.mat');
E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
num_samples = size(q,1);
num_base_params = size(E1, 2);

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
    RTAU(row_start:row_end, :) = TAU_filt(i, :)'; 
end

%% 方法1：标准最小二乘法 (作为优化的初值)
fprintf('正在执行最小二乘法(LS)...\n');
PA_LS = (HG' * HG) \ (HG' * RTAU); % 推荐用左除 \ 代替 pinv，速度更快且精度更高

%% 方法2：带约束的非线性优化辨识 (lsqnonlin)
fprintf('正在执行优化辨识...\n');

% 1. 设置初值
x0 = PA_LS; 

% 2. 设置参数上下限 (约束)
% 注意：对于“组合基础参数”(Base Parameters)，物理意义是混合的，
% 通常不能简单限制为 >0。只有独立的摩擦系数通常在基础参数集中保持独立。
% 我们先设置无约束，随后你可以根据 E1 的结构手动锁定摩擦项。
lb = -inf(size(x0));
ub = inf(size(x0));

% --- 进阶：如果知道最后几个参数是摩擦系数，可以强制它们 > 0 ---
% 假设 QR 分解未打乱摩擦系数的顺序，且它们位于参数列表末尾
% (具体需要查看 rbt_baseQR.permutationMatrix 确认)
% 这是一个示例，假设最后 2*numb_link 个参数是摩擦：
% num_fric = 2 * numb_link;
% lb(end-num_fric+1:end) = 0; % 摩擦系数必须非负

% 3. 配置优化选项
options = optimoptions('lsqnonlin', ...
    'Algorithm', 'trust-region-reflective', ...
    'Display', 'iter', ...
    'MaxIterations', 100, ...
    'StepTolerance', 1e-6, ...
    'FunctionTolerance', 1e-6);

% 4. 定义加权矩阵 (可选：WLS)
% 降低大噪音数据或大力矩关节的权重影响
% weight_vec = 1 ./ (std(TAU_filt) + 1e-6); % 按关节标准差加权
% W_matrix = kron(ones(num_samples, 1), weight_vec'); 
% W_vector = W_matrix(:);

% 5. 执行优化
% 目标函数：minimize || HG*x - RTAU ||^2
[PA_Opt, resnorm, residual, exitflag] = lsqnonlin(...
    @(x) (HG * x - RTAU), ... % 如果加权： @(x) W_vector .* (HG * x - RTAU)
    x0, lb, ub, options);

%% 结果验证与绘图
% 计算残差
tau_pred_LS = HG * PA_LS;
tau_pred_Opt = HG * PA_Opt;

% 重塑为 [样本数 x 关节数] 以便绘图
TAU_pred_LS_reshaped = reshape(tau_pred_LS, [numb_link, num_samples])';
TAU_pred_Opt_reshaped = reshape(tau_pred_Opt, [numb_link, num_samples])';

% 计算 RMS 误差
rms_LS = sqrt(mean((TAU_filt - TAU_pred_LS_reshaped).^2));
rms_Opt = sqrt(mean((TAU_filt - TAU_pred_Opt_reshaped).^2));

fprintf('\n辨识结果对比 (RMSE):\n');
fprintf('关节 \t 最小二乘(LS) \t 优化算法(Opt)\n');
for i = 1:numb_link
    fprintf('%d \t %.4f \t\t %.4f\n', i, rms_LS(i), rms_Opt(i));
end

% 绘图对比 (以关节1为例)
figure(1); clf;
for i=1:6
    mm=2*i-1;
subplot(6,2,mm);
plot(TAU_filt(:,i), 'k', 'LineWidth', 1.5); hold on;
plot(TAU_pred_LS_reshaped(:,i), 'b--');
% plot(TAU_pred_Opt_reshaped(:,i), 'r-.');
legend('实测力矩(滤波后)', 'LS预测');
title(sprintf('关节%d力矩跟踪对比', i));
grid on;

subplot(6,2,mm+1);
plot(TAU_filt(:,i) - TAU_pred_LS_reshaped(:,i), 'b'); hold on;
% plot(TAU_filt(:,i) - TAU_pred_Opt_reshaped(:,i), 'r');
legend('LS残差');
title(sprintf('关节%d残差', i));
grid on;
end
%% 
