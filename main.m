%% QR分解-求解最小参数集与动力学参数辨识，适用于MDH建模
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

% 构建动力学参数矩阵，不含电机惯量和摩擦
% PA=[];
% for i=1:numb_link
%     PA(10*(i-1)+1)=robot.links(i).m;
%     temp_pa=robot.links(i).r.*robot.links(i).m;
%     PA=vertcat(PA,temp_pa');
%     Ixx=robot.links(i).I(1,1);Iyy=robot.links(i).I(2,2);Izz=robot.links(i).I(3,3);
%     Ixy=robot.links(i).I(1,2);Ixz=robot.links(i).I(1,3);Iyz=robot.links(i).I(2,3);
%     temp_pa=[Ixx;Ixy;Ixz;Iyy;Iyz;Izz];
%     PA=vertcat(PA,temp_pa);
% end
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

% 2. 添加摩擦参数（每个关节2个：粘滞 + 库仑）
% 注意：这里需要从 robot 对象中获取摩擦参数
% 假设 robot.links(i) 有属性 .b（粘滞）和 .fc（库仑）
% 如果没有，你需要手动定义或设为0（用于仿真）

fric_viscous = zeros(numb_link, 1);   % 粘滞摩擦系数 b_i
fric_coulomb = zeros(numb_link, 1);   % 库仑摩擦系数 f_{c,i}

for i = 1:numb_link
    % 方式1：如果 robot.links(i) 包含摩擦属性
    fric_viscous(i) = robot.links(i).B;
    fric_coulomb(i) = robot.links(i).Tc(1);
    
    % 方式2：如果你只是构建“真实参数”用于仿真，可手动赋值
    % fric_viscous(i) = 0.1;    % 示例值：0.1 N·m·s/rad
    % fric_coulomb(i) = 0.5;    % 示例值：0.5 N·m
end

% 将摩擦参数拼接到 PA 末尾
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
%% 最小参数集结果验证
for i = 1:1000
    q_rnd = q_min + (q_max - q_min).*rand(numb_link,1);
    qd_rnd = -qd_max + 2*qd_max.*rand(numb_link,1);
    q2d_rnd = -q2d_max + 2*q2d_max.*rand(numb_link,1);
    Yi = Y_observation(robot,q_rnd,qd_rnd,q2d_rnd);
    tau_full = Yi*PA;
    Y_base = Yi*E(:,1:bb);
    tau_base = Y_base*PA_base;
    nrm_err(i) = norm(tau_full - tau_base);
end
figure
plot(nrm_err)
ylabel('||\tau - \tau_b||')
grid on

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
% 粗略估计：常数项 c 应在 [q_min, q_max] 内
c_lb = q_min;
c_ub = q_max;
% 傅里叶系数 a, b 的幅值应受限（防止过大振荡）
amp_max = (q_max - q_min) / 4;  % 最大振幅不超过关节范围的 1/4
a_lb = -amp_max;  a_ub = amp_max;
b_lb = -amp_max;  b_ub = amp_max;
% 合并为 lb, ub
lb = [repmat(a_lb, 5, 1); repmat(b_lb, 5, 1); c_lb];
ub = [repmat(a_ub, 5, 1); repmat(b_ub, 5, 1); c_ub];
lb = lb(:);  % 转为列向量
ub = ub(:);
% lb = []; ub = [];%变量上下限
nvars = numb_link*(2*5+1);  %变量个数

E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
% Choose optimization algorithm: 'patternsearch', 'ga','fmincon'
optmznAlgorithm = 'ga';
if strcmp(optmznAlgorithm, 'ga')
    % % 生成初始种群（避免所有个体相似）
    % initial_population = zeros(optns_ga.PopulationSize, nvars);
    % for i = 1:optns_ga.PopulationSize
    %     % 每个个体聚焦不同关节
    %     joint_focus = mod(i-1, numb_link) + 1; % 循环分配到不同关节
    % 
    %     % 为该关节生成显著非零系数
    %     idx_start = (joint_focus-1)*11 + 1;
    %     idx_end = joint_focus*11;
    %     initial_population(i, idx_start:idx_end) = -5 + 10*rand(1,11);
    % 
    %     % 其他关节设为小随机扰动
    %     other_idx = setdiff(1:nvars, idx_start:idx_end);
    %     initial_population(i, other_idx) = -0.5 + rand(1,length(other_idx));
    % end
    % 设置初始种群
    % optns_ga.InitialPopulationMatrix = initial_population;
    optns_ga = optimoptions('ga');  %对遗传算法参数进行设置
    optns_ga.Display = 'iter';      %迭代过程可视化
    optns_ga.PlotFcn = {'gaplotbestf', 'gaplotmaxconstr'}; % 增加约束违背图，观察收敛情况% {'gaplotbestf', 'gaplotscores'}
    optns_ga.MaxGenerations = 80;   %最大迭代数
    optns_ga.MaxStallGenerations = 50;   %迭代多少次未改善则终止
    optns_ga.PopulationSize = 250; % in each generation.
    optns_ga.InitialPopulationRange = [-0.5; 0.5];
    % optns_ga.SelectionFcn = 'selectionroulette';
    optns_ga.SelectionFcn = 'selectiontournament';
    optns_ga.CrossoverFraction = 0.6;  % 交叉概率80%，种群杂交的概率，平衡多样性和收敛性
    optns_ga.MutationFcn = 'mutationgaussian'; % 高斯变异，比默认变异算子更适合连续变量优化（傅里叶系数是连续值）
    optns_ga.FunctionTolerance = 1e-6; 
    optns_ga.ConstraintTolerance = 0.001;

    [x,fval,exitflag] = ga(@(x)condition_function2(x,robot, E1), nvars,...
        A, b, Aeq, beq,lb ,ub,...
        @(x)zmb_nonlcon2(x,robot),optns_ga);
elseif strcmp(optmznAlgorithm, 'fmincon')
    x0 = rand(nvars,1);
    options = optimoptions('fmincon',...
    'Display','iter',...
    'PlotFcn','optimplotfval',...
    'Algorithm','sqp',...
    'MaxFunctionEvaluations',2e4,... 
    'FunctionTolerance',1e-4);
    [x,fval,exitflag] = fmincon(@(x)condition_function2(x,robot, E1),...
        x0,A,b,Aeq,beq,lb,ub,@(x)zmb_nonlcon2(x,robot),options);
elseif strcmp(optmznAlgorithm, 'patternsearch')  %不好用
    x0 = rand(nvars,1);
    %     x0 = reshape([a b], [6*2*traj_par.N, 1]);
    optns_pttrnSrch = optimoptions('patternsearch');
    optns_pttrnSrch.Display = 'iter';
    optns_pttrnSrch.StepTolerance = 1e-1;
    optns_pttrnSrch.FunctionTolerance = 10;
    optns_pttrnSrch.ConstraintTolerance = 1e-6;
    optns_pttrnSrch.MaxTime = inf;
    optns_pttrnSrch.MaxFunctionEvaluations = 1e+6;

    [x,fval] = patternsearch(@(x)condition_function(x,robot, E1), x0, ...
        A, b, Aeq, beq, lb, ub, ...
        @(x)zmb_nonlcon(x), optns_pttrnSrch);
end
%% 
% 轨迹生成
% ab =[-0.0953    0.3019    0.1633   -0.1886   -0.4550   -0.0581;
%      -0.4271    0.1683    0.4527    0.5468   -0.1678    0.3673;
%      -0.4685   -0.2355    0.3159   -0.4371   -0.0721   -0.0229;
%       0.4305    0.0676   -0.2654   -0.3528    0.2270    0.5900;
%       0.4980   -0.4820   -0.4956    0.2723    0.3478    0.4910;
%       0.4009    0.4457    0.3177    0.4025   -1.0646    0.0091;
%       0.3888   -0.3789    0.4159    0.3619   -0.3860    0.2845;
%       0.2834   -0.3009   -0.4046    0.0858    0.1163    0.2515;
%       0.4721    0.6746   -0.3087   -1.1149   -0.1330    0.2166;
%       0.4444   -0.6819   -0.3105   -0.4924   -0.4801    0.5366;
%       0.2908   -0.0369   -0.3410   -0.4290    0.0906   -1.2601];
ab = reshape(x,[11,numb_link]);
a = ab(1:5,:); % sin coeffs
b = ab(6:10,:); % cos coeffs
c = ab(11,:); % p0 coeffs
t=0:0.01:10;
w=0.1*2*pi;
q=[];
qd=[];
qdd=[];
for i=1:numb_link
    [q(:,i),qd(:,i),qdd(:,i)] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
end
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

%%  参数辨识
% 求解力矩
% for i=1:size(q,1)
%     TAU(i,:)=NewtonEuler_MDH(robot,q(i,:), qd(i,:), qdd(i,:));
% end
% t=0:0.01:8;
% x=10*sin(t);
% dx=10*cos(t);
% ddx=-10*sin(t);
% 
% q=[x;x;x;x;x;x]';
% qd=[dx;dx;dx;dx;dx;dx;]';
% qdd=[ddx;ddx;ddx;ddx;ddx;ddx]';
for i=1:size(q,1)
    tau_dyn=rne(robot,q(i,:), qd(i,:), qdd(i,:),[0 0 9.81])';
    tau_viscous = fric_viscous.* qd(i, :)';           
    kk = 100;
    tau_coulomb = fric_coulomb.* tanh(kk * qd(i, :)');
    xsj = 0.4*randn(6, 1); 
    % xsj = zeros(6, 1);
    TAU(i, :)=tau_dyn+tau_viscous+tau_coulomb+xsj;
end
% 滤波处理
% 滤波参数
fs = size(TAU,1);
fc = 50;      % 截止频率
order = 4;
Wn = fc / (fs/2);
[bb, aa] = butter(order, Wn, 'low');
% 滤波
for i=1:6
    tau1=TAU(:,i)';
    TAU_filt1 (i,:)= filtfilt(bb, aa, tau1);
end
TAU_filt=TAU_filt1';
% 全数据辨识，最小二乘法
load('rbt_baseQR.mat');
E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
for i=1:size(q,1)
    HG((i-1)*numb_link+1:numb_link*i,:)=Y_observation(robot,q(i,:), qd(i,:), qdd(i,:))*E1;
    RTAU((i-1)*numb_link+1:numb_link*i,:)=TAU_filt(i,:)';
end
PA = pinv(HG'* HG)*HG'*RTAU;
% 残差
for i=1:size(q,1)
    torque(i,:)=Y_observation(robot,q(i,:), qd(i,:), qdd(i,:))*E1*PA;
end
errm=TAU_filt-torque;
%% 
% 1. 设置优化选项
opts = optimoptions('lsqnonlin', ...
    'Display', 'iter', ...
    'MaxIterations', 200, ...
    'FunctionTolerance', 1e-8, ...
    'StepTolerance', 1e-10);

% % 2. 定义残差函数（向量化，所有时间步合并）
residualFun = @(pi) computeResidual(pi, q, qd, qdd, TAU_filt, robot, E1);

% 3. 设置变量 bounds（确保物理合理性）
n_pi = length(PA);
lb1 = -inf(n_pi, 1);   % 默认无下界
ub1 =  inf(n_pi, 1);   % 默认无上界

% 示例：对质量相关参数设下界（假设前6个是各连杆质量）
% lb(1:6) = 0.01;     % 质量 > 0.01 kg
% lb(7:end) = -100;   % 其他参数合理范围

% 4. 调用优化器（以 PA 为初值）
pi_opt = lsqnonlin(residualFun, PA, lb1, ub1, opts);

% 5. 计算最终残差和 RMSE
final_res = computeResidual(pi_opt, q, qd, qdd, TAU_filt, robot, E1);
rmse = sqrt(mean(final_res.^2));
fprintf('优化后力矩 RMSE: %.4f Nm\n', rmse);
% 验证
for i=1:size(q,1)
    torquex(i,:)=Y_observation(robot,q(i,:), qd(i,:), qdd(i,:))*E1*pi_opt;
end
for i=1:numb_link
    figure();
    plot(t, TAU(:,i), 'linewidth', 2, 'markerfacecolor', [36, 169, 225]/255);
    hold on;
    plot(t, torquex(:,i), 'linewidth', 2, 'markerfacecolor', [29, 191, 151]/255);
    xlabel('Time (s)');
    ylabel('力矩 (N*m)');
    legend('计算力矩', '估计力矩');
end
%% 新轨迹验证
% tt=0:0.01:8;
% x=10*sin(tt);
% dx=10*cos(tt);
% ddx=-10*sin(tt);
% 
% q_yz=[x;x;x;x;x;x]';
% qd_yz=[dx;dx;dx;dx;dx;dx;]';
% qdd_yz=[ddx;ddx;ddx;ddx;ddx;ddx]';
a12 = [ 1.11   -0.80   -0.41   -0.90   -0.05   -0.72;
       -0.67   -0.06    0.77    0.35   -0.59    0.82;
       -0.41   -0.05   -0.15    0.90    0.66    0.76;
       -0.48    0.30    0.71    0.18   -0.53   -1.22;
        0.45    0.46   -0.20   -0.22    0.18   -0.84;]; % sin coeffs
b12 = [0.40   -0.36   -0.33    1.69    0.20   -0.90;
       1.02   -0.34   -1.40    0.30   -1.50    0.21;
      -0.33   -0.95    0.22   -0.29   -0.36    1.02;
      -1.13   -0.03   -0.41   -0.35   -0.66    1.25;
       0.20   -0.30    0.53    0.31   -0.24    0.64;]; % cos coeffs
c12 = [0.43,1.42,-0.01,1.94,-0.51,-0.05]; % p0 coeffs
tt=0:0.01:10;
w3=0.1*2*pi;
q_yz=[];
qd_yz=[];
qdd_yz=[];
for i=1:numb_link
    [q_yz(:,i),qd_yz(:,i),qdd_yz(:,i)] = fourier_series_traj(tt,c12(i),a12(:,i),b12(:,i),w3,5);
end
TAUyz=[];
torqueyz=[];
for i=1:size(q_yz,1)
    tau_dynyz=rne(robot,q_yz(i,:), qd_yz(i,:), qdd_yz(i,:),[0 0 9.81])';
    tau_viscousyz=fric_viscous.* qd_yz(i, :)';           
    tau_coulombyz=fric_coulomb.* tanh(100 * qd_yz(i, :)');
    TAUyz(i, :)=(tau_dynyz + tau_viscousyz + tau_coulombyz);
    torqueyz(i,:)=Y_observation(robot,q_yz(i,:), qd_yz(i,:), qdd_yz(i,:))*E1*pi_opt;
end

for i=1:numb_link
    figure();
    plot(tt,TAUyz(:,i), 'linewidth', 2, 'markerfacecolor', [36, 169, 225]/255);
    hold on;
    plot(tt,torqueyz(:,i), 'linewidth', 2, 'markerfacecolor', [29, 191, 151]/255);
    xlabel('Time (s)');
    ylabel('力矩 (N*m)');
    legend('计算力矩', '估计力矩');
end

% 误差
err = TAUyz-torqueyz;
rate = (err./TAUyz)*100;
for i=1:numb_link
    figure();
    plot(tt,err(:,i), 'linewidth', 1, 'markerfacecolor', [36, 169, 225]/255);
    hold on;
    xlabel('Time (s)');
    ylabel('力矩误差 (N*m)');
end
fprintf('辨识结果误差：')
PA_base-pi_opt