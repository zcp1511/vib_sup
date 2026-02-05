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

fprintf('正在构建回归矩阵...\n');
for i=1:num_samples
    % Y_observation 返回的是 [numb_link x num_standard_params]
    Y_temp = Y_observation(robot, q_all(i,:), qd_all(i,:), qdd_all(i,:)); 
    
    % 映射到最小参数集
    row_start = (i-1)*numb_link + 1;
    row_end = i*numb_link;
    
    HG(row_start:row_end, :) = Y_temp * E1;
    RTAU(row_start:row_end, :) = TAU_filt1(i, :)'; 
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
rms_LS = sqrt(mean((TAU_filt1 - TAU_pred_LS_reshaped).^2));
rms_Opt = sqrt(mean((TAU_filt1 - TAU_pred_Opt_reshaped).^2));

fprintf('\n辨识结果对比 (RMSE):\n');
fprintf('关节 \t 最小二乘(LS) \t 优化算法(Opt)\n');
for i = 1:numb_link
    fprintf('%d \t %.4f \t\t %.4f\n', i, rms_LS(i), rms_Opt(i));
end
%%
% 绘图对比 (以关节1为例)
figure(1); clf;
for i=1:6
    mm=2*i-1;
subplot(6,2,mm);
plot(TAU_filt1(:,i), 'k', 'LineWidth', 1.5); hold on;
plot(TAU_pred_LS_reshaped(:,i), 'b--');
% plot(TAU_pred_Opt_reshaped(:,i), 'r-.');
legend('实测力矩(滤波后)', 'LS预测');
title('关节 力矩跟踪对比');
grid on;

subplot(6,2,mm+1);
plot(TAU_filt1(:,i) - TAU_pred_LS_reshaped(:,i), 'b'); hold on;
% plot(TAU_filt1(:,i) - TAU_pred_Opt_reshaped(:,i), 'r');
legend('LS残差');
title('残差');
grid on;
end
rbt_PA_ID.PALS = PA_LS;
% rbt_PA_ID.PAOPT = PA_Opt;
filename = 'rbt_PA_ID.mat';
save(filename,'rbt_PA_ID');
%%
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