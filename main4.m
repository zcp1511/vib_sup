clear,clc,close all;

set(0,'defaultfigurecolor','w');
color_1=[252 41 30]/255;
color_2=[250 200 205]/255;
color_3=[219 249 244]/255;
color_4=[54 195 201]/255;
color_5=[0 70 222]/255;
%% 建立机器人DH参数，初始姿态为竖直
% L(1)=Link('d',0.18,'a',0.000,'alpha',0 ,'offset',0   ,'modified');
% L(2)=Link('d',0.000,'a',0.000,'alpha',-pi/2    ,'offset',0   ,'modified');
% L(3)=Link('d',0.42,'a',0.000,'alpha',pi/2   ,'offset',pi/2,'modified');
% L(4)=Link('d',0.000,'a',0.036,'alpha',pi/2 ,'offset',0    ,'modified');
% L(5)=Link('d',0.4,'a',-0.036,'alpha',-pi/2,'offset',0    ,'modified');
% L(6)=Link('d',0.000,'a',0.00,'alpha',pi/2    ,'offset',0   ,'modified');
% %L(7)=Link('d',0.07,'a',0.00,'alpha',-pi/2    ,'offset',0   ,'modified');
L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');

% 设置关节限位
L(1).qlim=[-pi       pi];
L(2).qlim=[-pi/2   5*pi/6];
L(3).qlim=[-pi     5*pi/12];
L(4).qlim=[-pi       pi];
L(5).qlim=[-2*pi/3 2*pi/3];
L(6).qlim=[-pi       pi];

% 设置关节限位
% L(1).qlim=[-pi pi];
% L(2).qlim=[-pi pi];
% L(3).qlim=[-pi pi];
% L(4).qlim=[-pi pi];
% L(5).qlim=[-pi pi];
% L(6).qlim=[-pi pi];
%L(7).qlim=[-pi pi];

% 设置动力学参数
% 质量
L(1).m = 1.02; L(2).m = 0.65; L(3).m = 1.354594;
L(4).m = 0.53; L(5).m = 0.9865; L(6).m = 0.2094;
%L(7).m = 0.204;

% 惯性张量
L(1).I = [0.003712 0 0; 0 0.003371 0.0; 0 0.0 0.001273];
L(2).I = [0.001544 0.0 0; 0.0 0.000431 0; 0 0 0.00159];
L(3).I = [0.01256 0 0; 0 0.01252 0; 0 0 0.001381];
L(4).I = [0.000905 0 0; 0 0.000468 0; 0 0.0 0.001108];
L(5).I = [0.0067 0 0; 0 0.006688 0.0; 0 0.0 0.000658];
L(6).I = [0.000157 0 0; 0 0.0001 0; 0 0 0.000185];
%L(7).I = [0.000069 0 0; 0 0.000069 0; 0 0 0.000125];

% 质心距坐标系的距离
L(1).r=[0;0.0;-0.0759];
L(2).r=[0.0;-0.042;0.0];
L(3).r=[0.0051;0.0;0.1273];
L(4).r=[-0.021;-0.03646;0];
L(5).r=[0;0;-0.1683];
L(6).r=[0;-0.01126;0];
%L(7).r=[0;0;-0.01];

% 粘滞摩擦
L(1).B = 0.9; L(2).B = 0.9; L(3).B = 0.9;
L(4).B = 0.9; L(5).B = 0.9; L(6).B = 0.9;

% 库伦摩擦
L(1).Tc = 0.9; L(2).Tc = 0.9; L(3).Tc = 0.9;
L(4).Tc = 0.9; L(5).Tc = 0.9; L(6).Tc = 0.9;

% 根据连杆信息构建机器人
robot=SerialLink(L,'name','zme');
%% QR分解寻找最小参数集
numb_link=robot.n;
q_min=-pi;
q_max=pi;
qd_max=pi;
q2d_max=pi;

PA = [];
% 1. 添加惯性参数（每个连杆10个）
for i = 1:numb_link
    PA(10*(i-1)+1) = robot.links(i).m;
    temp_pa = robot.links(i).r .* robot.links(i).m;
    PA = vertcat(PA, temp_pa');
    Ixx = robot.links(i).I(1,1);
    Iyy = robot.links(i).I(2,2);
    Izz = robot.links(i).I(3,3);
    Ixy = robot.links(i).I(1,2);
    Ixz = robot.links(i).I(1,3);
    Iyz = robot.links(i).I(2,3);
    temp_pa = [Ixx; Ixy; Ixz; Iyy; Iyz; Izz];
    PA = vertcat(PA, temp_pa);
end

fric_viscous = zeros(numb_link, 1);   % 粘滞摩擦系数 b_i
fric_coulomb = zeros(numb_link, 1);   % 库仑摩擦系数 f_{c,i}

for i = 1:numb_link
    fric_viscous(i) = robot.links(i).B;
    fric_coulomb(i) = robot.links(i).Tc(1);
end
PA = vertcat(PA, fric_viscous, fric_coulomb);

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
%% 激励轨迹优化
% 初始条件
q_min = robot.qlim(:, 1);
q_max = robot.qlim(:, 2);
A = []; b = []; %变量线性约束
Aeq = []; beq = [];%变量等式约束
c_lb = q_min;
c_ub = q_max;
amp_max = (q_max - q_min) / 4;  
a_lb = -amp_max;  a_ub = amp_max;
b_lb = -amp_max;  b_ub = amp_max;
% 合并为 lb, ub
lb = [repmat(a_lb, 5, 1); repmat(b_lb, 5, 1); c_lb];
ub = [repmat(a_ub, 5, 1); repmat(b_ub, 5, 1); c_ub];
lb = lb(:);  % 转为列向量
ub = ub(:);
nvars = numb_link*(2*5+1);  %变量个数
E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
x0 = rand(nvars,1);
% ab=[0.7458    0.0393    0.3631    0.1183   -0.4536    0.5681;
%    -0.6431   -0.3099    0.5566    0.4201    0.0203   -0.0161;
%    -0.6411   -0.1262    0.8363   -0.4773   -0.3185    0.8939;
%     0.7156    0.5030   -0.1993   -0.2195   -0.6703   -0.0094;
%    -0.0607   -0.4791   -0.2340   -0.4007    0.2480   -0.3745;
%     0.0259    0.3325    0.4679   -0.4454   -0.4634   -0.6962;
%    -0.1346   -0.6369    0.4816    0.9445   -0.1279    0.6321;
%    -0.4242    0.0850   -0.5100    0.1093    0.8799   -0.6403;
%     0.6799    0.4292   -0.0391   -0.6099   -0.5416   -0.3355;
%    -0.0683   -0.1667   -0.0631   -0.2499    0.5201   -0.4675;
%     0.0446   -0.6256   -0.1218   -0.2837    0.5285   -1.3156;]; 
% x0=reshape(ab,[1,66]);
optns_ga = optimoptions('ga');  %对遗传算法参数进行设置
optns_ga.Display = 'iter';      %迭代过程可视化
optns_ga.PlotFcn = {'gaplotbestf', 'gaplotmaxconstr'}; % 增加约束违背图，观察收敛情况% {'gaplotbestf', 'gaplotscores'}
optns_ga.MaxGenerations = 80;   %最大迭代数
optns_ga.MaxStallGenerations = 30;   %迭代多少次未改善则终止
optns_ga.PopulationSize = 250; % in each generation.
optns_ga.InitialPopulationRange = [-0.2; 0.2];
% optns_ga.SelectionFcn = 'selectionroulette';
optns_ga.SelectionFcn = 'selectiontournament';
optns_ga.CrossoverFraction = 0.6;  % 交叉概率80%，种群杂交的概率，平衡多样性和收敛性
optns_ga.MutationFcn = 'mutationgaussian'; % 高斯变异，比默认变异算子更适合连续变量优化（傅里叶系数是连续值）
optns_ga.FunctionTolerance = 1e-6;
optns_ga.ConstraintTolerance = 0.001;
optns_ga.UseParallel = true;

[x1,fval,exitflag] = ga(@(x1)condition_function2(x1,robot, E1), nvars,...
    A, b, Aeq, beq,lb ,ub,...
    @(x1)zmb_nonlcon2(x1,robot),optns_ga);
if isempty(gcp('nocreate')), try parpool; catch, end; end
    options = optimoptions('fmincon',...
    'Display','iter',...
    'PlotFcn','optimplotfval',...
    'Algorithm','sqp',...
    'MaxFunctionEvaluations',2e4,... 
    'FunctionTolerance',1e-4,...
    'UseParallel', true);
    [x,fval,exitflag] = fmincon(@(x)condition_function2(x,robot, E1),...
        x1,A,b,Aeq,beq,lb,ub,@(x)zmb_nonlcon2(x,robot),options);
%% 
% 轨迹生成
ab = reshape(x,[11,numb_link]);
a = ab(1:5,:); % sin coeffs
b = ab(6:10,:); % cos coeffs
c = ab(11,:); % p0 coeffs
Total_Time=10;
t=0:0.01:Total_Time;
w = (2 * pi) / Total_Time;
q=[];
qd=[];
qdd=[];
for i=1:numb_link
    [q(:,i),qd(:,i),qdd(:,i)] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
end
%% 参数辨识 (数据预处理与构建回归矩阵)
for i=1:size(q,1)
    tau_dyn=rne(robot,q(i,:), qd(i,:), qdd(i,:),[0 0 9.81])';
    tau_viscous = fric_viscous.* qd(i, :)';           
    kk = 100;
    tau_coulomb = fric_coulomb.* tanh(kk * qd(i, :)');
    % xsj = 0.4*randn(6, 1); 
    xsj = zeros(6, 1);
    TAU(i, :)=tau_dyn+tau_viscous+tau_coulomb+xsj;
end
 % TAU_filt = TAU;
fs = size(TAU,1);
fc = 50;      % 建议：截止频率通常设低一点(10-20Hz)，具体视机器人动态而定
order = 4;
Wn = fc / (fs/2);
[bb_filt, aa_filt] = butter(order, Wn, 'low'); % 避免变量名 bb 冲突，改名

% 滤波 (零相位滤波)
TAU_filt = zeros(size(TAU));
for i=1:numb_link
    TAU_filt(:,i) = filtfilt(bb_filt, aa_filt, TAU(:,i));
end
% TAU_filt =torque_denoise_wav(TAU, varargin);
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
plot(TAU_pred_Opt_reshaped(:,i), 'r-.');
legend('实测力矩(滤波后)', 'LS预测', '优化预测');
title('关节1 力矩跟踪对比');
grid on;

subplot(6,2,mm+1);
plot(TAU_filt(:,i) - TAU_pred_LS_reshaped(:,i), 'b'); hold on;
plot(TAU_filt(:,i) - TAU_pred_Opt_reshaped(:,i), 'r');
legend('LS残差', '优化残差');
title('残差对比');
grid on;
end

% 保存最终优化的基础参数
rbt_baseQR.PA_Identified = PA_Opt;
save('rbt_baseQR_Updated.mat', 'rbt_baseQR');

% %% 步骤 5: 解析最小参数集的物理意义 (修正版：对应原始PA顺序)
% if isempty(ver('symbolic'))
%     error('需要安装 Symbolic Math Toolbox 才能运行此部分代码');
% end
% 
% fprintf('正在推导最小参数集的代数表达式 (匹配原始PA构建顺序)...\n');
% 
% % 1. 定义符号变量
% % 必须严格对应你代码中: PA = vertcat(PA_inertial, fric_viscous, fric_coulomb);
% PA_inertial_sym = [];
% PA_viscous_sym = [];
% PA_coulomb_sym = [];
% 
% for i = 1:numb_link
%     si = num2str(i);
% 
%     % --- 惯性参数 (10个) ---
%     syms(['m', si], ['mrx', si], ['mry', si], ['mrz', si], ...
%          ['Ixx', si], ['Ixy', si], ['Ixz', si], ...
%          ['Iyy', si], ['Iyz', si], ['Izz', si]);
% 
%     % 构建当前连杆的 10 个惯性参数
%     temp_inertial = [eval(['m',si]); 
%                      eval(['mrx',si]); eval(['mry',si]); eval(['mrz',si]); 
%                      eval(['Ixx',si]); eval(['Ixy',si]); eval(['Ixz',si]); 
%                      eval(['Iyy',si]); eval(['Iyz',si]); eval(['Izz',si])];
% 
%     PA_inertial_sym = [PA_inertial_sym; temp_inertial];
% 
%     % --- 摩擦参数 (各1个) ---
%     syms(['B', si], ['Tc', si]);
%     PA_viscous_sym = [PA_viscous_sym; eval(['B',si])];
%     PA_coulomb_sym = [PA_coulomb_sym; eval(['Tc',si])];
% end
% 
% % 2. 按照你原始代码的顺序进行堆叠
% % 顺序：[所有连杆的惯性(10*N); 所有连杆的粘滞(N); 所有连杆的库伦(N)]
% PA_sym = [PA_inertial_sym; PA_viscous_sym; PA_coulomb_sym];
% 
% % -----------------------------------------------------------
% % 以下计算逻辑不变
% % -----------------------------------------------------------
% 
% % 3. 利用 QR 分解的结果进行重组
% bb = rbt_baseQR.numberOfBaseParameters;
% E = rbt_baseQR.permutationMatrix;
% beta = rbt_baseQR.beta;
% 
% % 清洗 beta 中的数值噪声
% beta(abs(beta) < 1e-10) = 0; 
% beta_sym = sym(beta); 
% 
% % 4. 执行线性组合公式
% % 根据 E 矩阵对符号向量进行重新排序
% PA_permuted = E' * PA_sym;
% 
% % 分离独立部分和非独立部分
% pi1_sym = PA_permuted(1:bb);       
% pi2_sym = PA_permuted(bb+1:end);  
% 
% % 计算最小参数集的符号表达式
% PA_base_expressions = pi1_sym + beta_sym * pi2_sym;
% 
% % 5. 打印结果
% fprintf('\n========================================\n');
% fprintf('       最小参数集的物理意义解析\n');
% fprintf('========================================\n');
% 
% % 使用 vpa 将浮点系数显示为小数 (保留4位有效数字)，并简化
% PA_base_expressions = vpa(simplify(PA_base_expressions), 4);
% 
% for i = 1:bb
%     expr = char(PA_base_expressions(i));
%     fprintf('Base Param %2d = %s\n', i, expr);
%     fprintf('----------------------------------------\n');
% end
% 
% % 保存推导结果
% save('base_param_expressions.mat', 'PA_base_expressions');