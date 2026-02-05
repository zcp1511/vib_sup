%%轨迹规划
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
%%
%% 六轴机器人取放货轨迹规划 + 抑振优化（基于辨识动力学模型）

%% 2. 定义任务点（笛卡尔 + 姿态）
% 格式: [x, y, z, roll, pitch, yaw] (单位: m, rad)
home_pos    = [0.8, 0, 1.6, 0, pi, 0];     % 起始/等待点
pick_pos    = [1.4, 0.02, 1.05, 0, pi, 0];     % 取货点（贴近工件）
pick_up     = [1.4, 0.02, 1.2, 0, pi, 0];      % 取货后升起
place_above = [-0.2, 1.5, 0.9, 0, pi, 0];      % 放货点上方
place_pos   = [-0.2, 1.5, 0.5, 0, pi, 0];     % 放货点

waypoints = {home_pos, pick_pos, pick_up, place_above, place_pos};

%% 3. 逆运动学求解（获取关节角）
q_waypoints = [];
for i = 1:length(waypoints)
    T = transl(waypoints{i}(1:3)) * rpy2tr(waypoints{i}(4:6)); % 位姿矩阵
    q_sol = robot.ikine(T, 'mask', [1 1 1 1 1 1]);             % 数值 IK
    if isempty(q_sol)
        error('IK failed at waypoint %d', i);
    end
    q_waypoints = [q_waypoints,q_sol'];
end

% 可选：选择连续解（避免关节突变）
% 此处简化，假设解连续

%% 4. 初始轨迹生成（分段5次多项式）
t_segment = 2;          % 每段2秒
dt = 0.01;
n_seg = size(q_waypoints,2) - 1;
t_all = []; q_all = [];

for i = 1:n_seg
    q0 = q_waypoints(:,i);
    qf = q_waypoints(:,i+1);
    t_local = 0:dt:t_segment;
    % 5次多项式（起止速度/加速度=0）
    q_traj = zeros(6, length(t_local));
    for j = 1:6
        a0 = q0(j); a1 = 0; a2 = 0;
        a3 = 10*(qf(j)-q0(j))/t_segment^3;
        a4 = -15*(qf(j)-q0(j))/t_segment^4;
        a5 = 6*(qf(j)-q0(j))/t_segment^5;
        q_traj(j,:) = a0 + a1*t_local + a2*t_local.^2 + ...
                      a3*t_local.^3 + a4*t_local.^4 + a5*t_local.^5;
    end
    t_all = [t_all, t_local];
    q_all = [q_all, q_traj];
end
t_all(1) = 0; % 修正首时间

%% 5. 轨迹参数化（用于优化）—— 使用 B样条控制点
% 为简化，我们直接优化每个时间步的 q（或使用 fewer 控制点）
% 此处采用“分段优化”：每段用 7 次多项式，优化系数

% 更高效做法：用 B样条，但为教学目的，我们直接优化离散点（带平滑约束）

N = size(q_all,2);  % 总点数
q0_vec = q_all(:);  % 初始猜测（列向量）

%% 6. 定义优化问题
% 目标：最小化 jerk（加加速度）
% 约束：
%   - 起点/终点固定
%   - 关节限位
%   - （可选）动力学力矩不超过最大值（需辨识模型）

% === 动力学模型函数（由你提供）===
% 假设你已有以下函数（基于辨识参数）：
%   M = getInertiaMatrix(q)        % 6x6
%   C = getCoriolisMatrix(q, qd)   % 6x6
%   G = getGravityVector(q)        % 6x1

% 示例（占位符，你需替换）：
getInertiaMatrix = @(q) eye(6);       % 替换为你的辨识模型
getCoriolisMatrix = @(q,qd) zeros(6); % 替换
getGravityVector = @(q) [0;0;0;0;0;0];% 替换

% === 优化选项 ===
options = optimoptions('fmincon', ...
    'Display', 'iter', ...
    'MaxIterations', 500, ...
    'MaxFunctionEvaluations',3e4,... 
    'Algorithm', 'interior-point');

% === 边界约束 ===
q_min = robot.qlim(:,1);  % 从 DH 模型获取
q_max = robot.qlim(:,2);
lb = repmat(q_min, N, 1);
ub = repmat(q_max, N, 1);

% === 固定起点和终点 ===
Aeq = []; beq = [];

% 起点：第1个时间步（i=1）
for k = 1:6
    idx = (1 - 1) * 6 + k;  % = k
    row = sparse(1, idx, 1, 1, 6*N);  % 1×(6N) 行向量
    Aeq = [Aeq; row];
    beq = [beq; q_waypoints(k, 1)];
end

% 终点：第N个时间步（i=N）
for k = 1:6
    idx = (N - 1) * 6 + k;
    row = sparse(1, idx, 1, 1, 6*N);
    Aeq = [Aeq; row];
    beq = [beq; q_waypoints(k, end)];
end
% === 非线性约束（可选：力矩限制）===
% 此处先不启用（计算量大），你可后续加入
nonlcon = []; % @(x) torque_constraint(x, dt, getInertiaMatrix, getCoriolisMatrix, getGravityVector);

%% 7. 执行优化（最小化 jerk）
obj_fun = @(x) compute_jerk_cost(x, dt, N);

[q_opt, fval] = fmincon(obj_fun, q0_vec, [], [], Aeq, beq, lb, ub, nonlcon, options);

% 重塑为 6 x N
q_opt = reshape(q_opt, 6, N);

%% 8. 可视化结果
figure;
subplot(2,1,1);
plot((0:N-1)*dt, q_all'); title('Initial Trajectory'); xlabel('Time [s]'); ylabel('Joint Angle [rad]');
subplot(2,1,2);
plot((0:N-1)*dt, q_opt'); title('Optimized (Low-Jerk) Trajectory'); xlabel('Time [s]'); ylabel('Joint Angle [rad]');

% 计算 jerk 对比
jerk_init = compute_total_jerk(q_all, dt);
jerk_opt  = compute_total_jerk(q_opt, dt);
fprintf('Jerk reduced from %.2f to %.2f (%.1f%% reduction)\n', ...
    jerk_init, jerk_opt, 100*(1 - jerk_opt/jerk_init));

%% 9. （可选）机器人动画
q_opt1=q_opt';
figure('Color', 'w'); % 设置白色背景
% 先绘制初始位置 (创建机器人图形对象)
robot.plot(q_opt1(1, :), 'workspace', [-2 2 -2 2 0 2.5], ...
           'scale', 0.5, ...   % 调整关节坐标系大小
           'floorlevel', 0);   % 如果需要地平面
for k = 1:5:N  % 技巧：每隔 5 帧画一次，极大提升视觉速度，看起来更流畅
    
    % A. 更新机器人姿态 (核心优化：animate)
    robot.animate(q_opt1(k, :));
    drawnow limitrate; 
    
    % 如果觉得太快看不清，可以保留微小的延时，否则由于 limitrate 可能会瞬间播完
    % pause(0.001); 
end
% 使用 robot.plot(q_opt(:,k)) 循环播放（略）

%% ================== 子函数 ==================

function cost = compute_jerk_cost(x, dt, N)
    q = reshape(x, 6, N);
    % 数值微分计算 jerk
    qd = gradient(q, dt, 2);
    qdd = gradient(qd, dt, 2);
    qddd = gradient(qdd, dt, 2);
    cost = sum(qddd(:).^2); % L2 norm of jerk
end

function total_jerk = compute_total_jerk(q, dt)
    qd = gradient(q, dt, 2);
    qdd = gradient(qd, dt, 2);
    qddd = gradient(qdd, dt, 2);
    total_jerk = sum(qddd(:).^2);
end

% （可选）力矩非线性约束
function [c, ceq] = torque_constraint(x, dt, M_func, C_func, G_func)
    q = reshape(x, 6, []);
    N = size(q,2);
    qd = gradient(q, dt, 2);
    qdd = gradient(qd, dt, 2);
    
    tau_max = [150, 150, 100, 50, 50, 30]; % 示例最大力矩（替换为你的电机参数）
    c = []; % 不等式约束：tau <= tau_max
    for i = 1:N
        M = M_func(q(:,i));
        C = C_func(q(:,i), qd(:,i));
        G = G_func(q(:,i));
        tau = M * qdd(:,i) + C * qd(:,i) + G;
        c = [c; tau - tau_max'; -tau - tau_max']; % |tau| <= tau_max
    end
    ceq = [];
end