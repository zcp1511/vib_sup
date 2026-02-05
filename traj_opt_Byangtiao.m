clear; clc; close all;

%% 1. 机器人建模 (参数保持不变)
L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');
% 关节限位
L(1).qlim=[-pi pi]; L(2).qlim=[-pi/2 5*pi/6]; L(3).qlim=[-pi 5*pi/12];
L(4).qlim=[-pi pi]; L(5).qlim=[-2*pi/3 2*pi/3]; L(6).qlim=[-pi pi];
% 动力学参数
L(1).m=1.02; L(2).m=0.65; L(3).m=1.354594; L(4).m=0.53; L(5).m=0.9865; L(6).m=0.2094;
L(1).I=[0.003712 0 0;0 0.003371 0;0 0 0.001273]; L(2).I=[0.001544 0 0;0 0.000431 0;0 0 0.00159];
L(3).I=[0.01256 0 0;0 0.01252 0;0 0 0.001381]; L(4).I=[0.000905 0 0;0 0.000468 0;0 0 0.001108];
L(5).I=[0.0067 0 0;0 0.006688 0;0 0 0.000658]; L(6).I=[0.000157 0 0;0 0.0001 0;0 0 0.000185];
L(1).r=[0;0;-0.0759]; L(2).r=[0;-0.042;0]; L(3).r=[0.0051;0;0.1273];
L(4).r=[-0.021;-0.03646;0]; L(5).r=[0;0;-0.1683]; L(6).r=[0;-0.01126;0];
L(1).B=0.9; L(2).B=0.9; L(3).B=0.9; L(4).B=0.9; L(5).B=0.9; L(6).B=0.9;
L(1).Tc=0.9; L(2).Tc=0.9; L(3).Tc=0.9; L(4).Tc=0.9; L(5).Tc=0.9; L(6).Tc=0.9;
robot=SerialLink(L,'name','WaferBot');

%% 2. 任务定义与初始轨迹生成 (用于拟合初值)
% --- 任务点 ---
pick_pos    = [1.4, 0.02, 1.05, 0, pi, 0];
pick_up     = [1.4, 0.02, 1.4, 0, pi, 0];
place_above = [-0.2, 1.5, 0.9, 0, pi, pi];
place_pos   = [-0.2, 1.5, 0.5, 0, pi, pi];
waypoints = {pick_pos, pick_up, place_above, place_pos};

% --- 生成初始离散轨迹 (仅用于给控制点提供初始猜测) ---
% total_time = 7; 
% N_lift = 24; N_move = 50; N_drop = 26;
% N_actual = N_lift + N_move + N_drop; 
% dt = total_time / (N_actual - 1);
 % 密集时间网格

%% 3. 逆运动学求解
q_waypoints = [];
% 使用 mask 限制求解自由度，确保数值解稳定
for i = 1:length(waypoints)
    T = transl(waypoints{i}(1:3)) * rpy2tr(waypoints{i}(4:6));
    
    % --- 智能设置初始猜测值 (q_guess) ---
    if i == 1
        q_guess = [0 0 0 0 0 0];
    else
        q_guess = q_waypoints(:,end)'; % 默认用上一个点的解作为初值
    end
    
    % 【关键修改】针对第3个点(place_above)，手动修改 J6 的猜测值
    % 提示求解器：这个点需要末端旋转 180 度
    if i == 3 
        q_guess(6) = pi; % 或者 -pi，取决于你想往哪个方向转
    end
    
    % 求解
    q_sol = robot.ikine(T, 'q0', q_guess, 'mask', [1 1 1 1 1 1]); 
    
    if isempty(q_sol)
        fprintf('Error: IK failed at waypoint %d\n', i);
        error('IK solution not found.');
    end
    q_waypoints = [q_waypoints, q_sol'];
end

%% 4. 【改进】混合初始轨迹生成 (直线 + 旋转)
% 定义各段时间分配 (总计 N 点)
% 使用 mstraj 或 样条插值生成连续运动
% 这里使用 spline 进行简单平滑插值，不再强制中间点速度为0
total_time = 7; % 总时间 8秒
N_lift = 24;    % 提升段点数 (直线)
N_move = 50;    % 平移段点数 (平滑 + 旋转)
N_drop = 26;    % 下降段点数 (直线)
N = N_lift + N_move + N_drop;   % 离散点数量 (适当减少以加快优化)
dt = total_time / (N-1);
% 预计算关键点的齐次变换矩阵
T_pick  = transl(pick_pos(1:3)) * rpy2tr(pick_pos(4:6));
T_up    = transl(pick_up(1:3)) * rpy2tr(pick_up(4:6));
T_above = transl(place_above(1:3)) * rpy2tr(place_above(4:6));
T_place = transl(place_pos(1:3)) * rpy2tr(place_pos(4:6));

% --- A. 提升段 (Cartesian Interpolation -> 直线) ---
% ctraj 在笛卡尔空间插值，保证末端走直线
T_traj_lift = ctraj(T_pick, T_up, N_lift); 
q_lift = zeros(6, N_lift);
q_prev = robot.ikine(T_pick, 'mask', [1 1 1 1 1 1]); % 初始解
for i=1:N_lift
    % 连续逆解
    q_lift(:,i) = robot.ikine(T_traj_lift(:,:,i), 'q0', q_prev, 'mask', [1 1 1 1 1 1])';
    q_prev = q_lift(:,i)';
end

% --- B. 平移段 (Joint Interpolation -> 旋转 + 平滑) ---
% jtraj 在关节空间插值，虽然末端走弧线，但适合大范围运动和姿态翻转
% 起点是提升段的终点，终点是下降段的起点(需先算出来)
q_up_end = q_lift(:,end)'; % 确保是行向量

% 1. 构建更加智能的初始猜测值 (Smart Initial Guess)
% 我们知道目标点相对于上一个点旋转了 180度 (pi)
% 所以我们手动把上一个点的第6轴加上 pi，作为猜测值告诉求解器
q_guess = q_up_end; 
q_guess(6) = q_guess(6) + pi; % 强行提示：去 180度 那里找答案！

% 2. 执行逆运动学求解
% 注意：T_above 已经在前面计算好了
q_above_start = robot.ikine(T_above, 'q0', q_guess, 'mask', [1 1 1 1 1 1]);

% 3. 增加错误检查 (防止后面 jtraj 报错)
if isempty(q_above_start)
    fprintf('错误：Place Above 点的逆解失败！\n');
    % 尝试备用方案：放宽猜测范围或打印调试信息
    % 有时可能是因为 +pi 超出了限位，尝试 -pi
    q_guess(6) = q_up_end(6) - pi;
    q_above_start = robot.ikine(T_above, 'q0', q_guess, 'mask', [1 1 1 1 1 1]);
    
    if isempty(q_above_start)
        error('无法找到 Place Above 点的逆解，请检查关节 6 的限位或目标点坐标是否超限。');
    else
        fprintf('提示：使用 -pi 修正后逆解成功。\n');
    end
end

% 4. 生成平滑轨迹
[q_move, ~, ~] = jtraj(q_up_end, q_above_start, N_move);
q_move = q_move'; % 转置为 6xN

% --- C. 下降段 (Cartesian Interpolation -> 直线) ---
T_traj_drop = ctraj(T_above, T_place, N_drop);
q_drop = zeros(6, N_drop);
q_prev = q_move(:,end)';
for i=1:N_drop
    q_drop(:,i) = robot.ikine(T_traj_drop(:,:,i), 'q0', q_prev, 'mask', [1 1 1 1 1 1])';
    q_prev = q_drop(:,i)';
end

% --- D. 拼接 ---
% 注意去除重复点 (拼接处的点)
q_init = [q_lift(:, 1:end-1), q_move(:, 1:end-1), q_drop];
q0_vec = q_init(:);
N_actual = size(q_init, 2); % 更新实际点数
t_dense = linspace(0, total_time, N_actual);
fprintf('正在生成初始参考轨迹...\n');
% % [用户请保留原有的 IK 和 Initial Guess 代码，确保 q_init 存在]
% % ----------------------------------------------------------------
% % 临时代码：为了让这段程序能跑通，我先用插值生成一个假的 q_init
% % 正式使用时请删除下面这几行，对接你自己的 IK 结果
% q_pick = [0 0 0 0 0 0]'; q_place = [pi/2 0 0 0 0 pi]';
% q_init = zeros(6, N_actual);
% for i=1:6, q_init(i,:) = linspace(q_pick(i), q_place(i), N_actual); end
% % ----------------------------------------------------------------

%% 3. 【核心】B样条基函数预计算
fprintf('正在构建 B样条基函数矩阵...\n');

% --- B样条参数设置 ---
k_order = 4;         % 4阶 = 3次 B样条 (C2连续，保证加速度连续)
N_ctrl = 15;         % 控制点数量 (变量数 = 15 * 6 = 90，比原来的 600 少得多！)

% --- 生成节点向量 (Knot Vector) ---
% 使用 Clamped Uniform Knots (首尾节点重复 k 次，保证曲线经过首尾控制点)
% 内部节点数量 = N_ctrl - k_order
num_internal_knots = N_ctrl - k_order;
knots = [zeros(1, k_order), linspace(0, total_time, num_internal_knots + 2), ...
         repmat(total_time, 1, k_order-1)];
% 去掉linspace产生的首尾重复
knots = knots([1:k_order, k_order+2 : end-k_order, end-k_order+1:end]);

% --- 预计算映射矩阵 (Basis Matrices) ---
% 这里的矩阵可以将 控制点(P) 直接映射为 密集轨迹(Q, Qd, Qdd)
% Q = P * Basis
Basis      = zeros(N_ctrl, N_actual);
Basis_dot  = zeros(N_ctrl, N_actual);
Basis_ddot = zeros(N_ctrl, N_actual);

for i = 1:N_actual
    t = t_dense(i);
    % 计算 t 时刻所有控制点对应的基函数值及其导数
    [val, dval, ddval] = bspline_basis_val(k_order, knots, t, N_ctrl);
    Basis(:, i)      = val;
    Basis_dot(:, i)  = dval;
    Basis_ddot(:, i) = ddval;
end

%% 4. 初始猜测拟合 (Inverse Fitting)
% 我们有初始轨迹 q_init (6x100)，需要找到对应的控制点 P_init (6x15)
% 这是一个最小二乘问题: P * Basis = q_init  =>  P = q_init / Basis
fprintf('正在拟合初始控制点...\n');

P_init = q_init / Basis; % 右除求解 (Least Squares)
x0 = P_init(:);          % 转换为列向量作为 fmincon 初值

fprintf('优化变量数: %d (原变量数: %d)\n', length(x0), 6*N_actual);
%% 5. 优化约束定义
% === 边界设置 ===
q_min = robot.qlim(:,1);
q_max = robot.qlim(:,2);
% B样条凸包性质：如果控制点在范围内，轨迹就在范围内
lb = repmat(q_min, N_ctrl, 1);
ub = repmat(q_max, N_ctrl, 1);

% === 线性等式约束 Aeq * x = beq ===
Aeq = []; beq = [];

% 1. 必经点约束 (Waypoints)
% 我们知道关键点在 t_dense 中的索引: idx_1, idx_2, idx_3, idx_4
knot_indices = [1, N_lift, N_lift + N_move - 1, N_actual]; % 对应时间索引

% % 由于 q_waypoints 尚未计算，这里假设你之前的代码已经有了 q_waypoints
% % 如果没有，请把你的 IK 代码得到 q_waypoints
% % 假设 q_waypoints 是 6x4 矩阵
% % ------------------------------------------------------------
% % 临时：生成假的 waypoints 供演示
% q_waypoints = q_init(:, knot_indices); 
% % ------------------------------------------------------------

for k = 1:length(knot_indices)
    t_idx = knot_indices(k);
    
    % 取出该时刻的基函数向量 (1 x N_ctrl)
    b_vec = Basis(:, t_idx)'; 
    
    % 对每个关节构建约束: P_joint * b_vec' = q_target
    for j = 1:6
        % 变量索引：第j个关节的 N_ctrl 个控制点
        % x排列: [Joint1_P1...P15, Joint2_P1...P15, ...]
        idx_start = (j-1)*N_ctrl + 1;
        idx_end   = j*N_ctrl;
        
        row = zeros(1, 6*N_ctrl);
        row(idx_start:idx_end) = b_vec; % 填入基函数系数
        
        Aeq = [Aeq; row];
        beq = [beq; q_waypoints(j, k)];
    end
end

% 2. 首尾静止约束 (Clamped B-Spline Properties)
% 对于 Clamped B样条：
% P1 = P2 = P3  =>  速度=0, 加速度=0 (起点)
% Pend = Pend-1 = Pend-2 => 速度=0, 加速度=0 (终点)

for j = 1:6
    idx_base = (j-1)*N_ctrl;
    
    % 起点: P1 - P2 = 0
    row = zeros(1, 6*N_ctrl);
    row(idx_base + 1) = 1; row(idx_base + 2) = -1;
    Aeq = [Aeq; row]; beq = [beq; 0];
    
    % 起点: P2 - P3 = 0
    row = zeros(1, 6*N_ctrl);
    row(idx_base + 2) = 1; row(idx_base + 3) = -1;
    Aeq = [Aeq; row]; beq = [beq; 0];
    
    % 终点: Pend - Pend-1 = 0
    row = zeros(1, 6*N_ctrl);
    row(idx_base + N_ctrl) = 1; row(idx_base + N_ctrl - 1) = -1;
    Aeq = [Aeq; row]; beq = [beq; 0];
    
    % 终点: Pend-1 - Pend-2 = 0
    row = zeros(1, 6*N_ctrl);
    row(idx_base + N_ctrl - 1) = 1; row(idx_base + N_ctrl - 2) = -1;
    Aeq = [Aeq; row]; beq = [beq; 0];
end

%% 6. 执行优化
% 设置非线性约束参数
mu_wafer = 0.3;
tau_limit = [100; 100; 80; 40; 40; 20];
idx_lift = 1 : N_lift;
idx_drop = (N_actual - N_drop + 1) : N_actual;

% 封装函数句柄
% 注意：我们将预计算好的 Basis 矩阵传进去，避免重复计算
nonlcon_func = @(x) bspline_constraints(x, N_ctrl, Basis, Basis_dot, Basis_ddot, ...
                    robot, mu_wafer, tau_limit, ...
                    idx_lift, pick_pos(1:2), idx_drop, place_pos(1:2));

obj_fun = @(x) bspline_objective(x, N_ctrl, Basis_ddot, dt); 
% 注：Basis_ddot 足以计算加速度，若要计算 Jerk，可用 Basis_dddot 或数值差分

% 开启并行
if isempty(gcp('nocreate')), try parpool; catch, end; end

options = optimoptions('fmincon', ...
    'Display', 'iter-detailed', ...
    'Algorithm', 'sqp', ...
    'MaxIterations', 200, ...
    'MaxFunctionEvaluations', 1e5, ... % 增加评价次数上限
    'StepTolerance', 1e-6, ...
    'UseParallel', true);

fprintf('开始 B样条轨迹优化...\n');
tic;
[x_opt, fval, exitflag] = fmincon(obj_fun, x0, [], [], Aeq, beq, lb, ub, nonlcon_func, options);
opt_time = toc;
fprintf('优化完成，耗时 %.2f 秒\n', opt_time);

%% 7. 结果恢复 (从控制点生成最终轨迹)
P_opt = reshape(x_opt, N_ctrl, 6)'; % [6 x N_ctrl]
% 映射回密集轨迹
q_opt   = P_opt * Basis;
qd_opt  = P_opt * Basis_dot;
qdd_opt = P_opt * Basis_ddot;

% 计算 Jerk (数值差分即可，B样条保证了光滑性)
qddd_opt = gradient(qdd_opt, dt);
%% 8. 结果分析与绘图 (适配 B样条版)
fprintf('正在生成高精度绘图数据...\n');

% === 1. 生成高精度时间网格与基函数矩阵 ===
% B样条的优势：可以在任意分辨率下精确重构，无需插值
dt_fine = 0.005; % 5ms 采样周期 (200Hz)
t_fine = 0 : dt_fine : total_time;
N_fine = length(t_fine);

% 重新计算高分辨率的基函数矩阵
Basis_fine      = zeros(N_ctrl, N_fine);
Basis_dot_fine  = zeros(N_ctrl, N_fine);
Basis_ddot_fine = zeros(N_ctrl, N_fine);

% 注意：这里调用脚本末尾定义的 bspline_basis_val 函数
for i = 1:N_fine
    [val, dval, ddval] = bspline_basis_val(k_order, knots, t_fine(i), N_ctrl);
    Basis_fine(:, i)      = val;
    Basis_dot_fine(:, i)  = dval;
    Basis_ddot_fine(:, i) = ddval;
end

% === 2. 轨迹重构 (Reconstruction) ===
% 还原控制点矩阵 [6 x N_ctrl]
P_opt  = reshape(x_opt, N_ctrl, 6)'; 
P_init = reshape(x0,    N_ctrl, 6)';

% 利用矩阵乘法直接生成高精度轨迹 (核心数学优势)
% 优化后轨迹
q_opt_fine   = P_opt * Basis_fine;
qd_opt_fine  = P_opt * Basis_dot_fine;
qdd_opt_fine = P_opt * Basis_ddot_fine;
% 初始轨迹 (初始控制点生成的 B样条)
q_init_fine   = P_init * Basis_fine;
qd_init_fine  = P_init * Basis_dot_fine;
qdd_init_fine = P_init * Basis_ddot_fine;

% 计算 Jerk (数值差分，B样条保证了C2连续，Jerk是分段常数或线性，差分足够准)
qddd_opt_fine  = gradient(qdd_opt_fine, dt_fine);
qddd_init_fine = gradient(qdd_init_fine, dt_fine);

% === 3. 动力学与安全性计算 ===
fprintf('正在计算动力学验证数据...\n');
tau_init = zeros(6, N_fine);
tau_opt  = zeros(6, N_fine);
risk_init = zeros(1, N_fine);
risk_opt  = zeros(1, N_fine);

% 循环计算 RNE 和 滑移风险
for i = 1:N_fine
    % A. 逆动力学力矩
    tau_init(:,i) = robot.rne(q_init_fine(:,i)', qd_init_fine(:,i)', qdd_init_fine(:,i)');
    tau_opt(:,i)  = robot.rne(q_opt_fine(:,i)',  qd_opt_fine(:,i)',  qdd_opt_fine(:,i)');
    
    % B. 晶圆滑移风险
    % 优化后
    J = robot.jacob0(q_opt_fine(:,i));
    dJ_qd = robot.jacob_dot(q_opt_fine(:,i), qd_opt_fine(:,i));
    acc_vec = J * qdd_opt_fine(:,i) + dJ_qd;
    a_horiz = norm(acc_vec(1:2));
    a_vert  = acc_vec(3);
    limit = mu_wafer * (9.81 + a_vert);
    if limit <= 0, risk_opt(i) = 10; else, risk_opt(i) = a_horiz / limit; end
    
    % 初始
    J0 = robot.jacob0(q_init_fine(:,i));
    dJ0_qd0 = robot.jacob_dot(q_init_fine(:,i), qd_init_fine(:,i));
    acc_vec0 = J0 * qdd_init_fine(:,i) + dJ0_qd0;
    a_horiz0 = norm(acc_vec0(1:2));
    a_vert0  = acc_vec0(3);
    limit0 = mu_wafer * (9.81 + a_vert0);
    if limit0 <= 0, risk_init(i) = 10; else, risk_init(i) = a_horiz0 / limit0; end
end

%% ================= 绘图 A: 运动学特性对比 =================
figure('Color', 'w', 'Name', 'Kinematics Comparison (B-Spline)', 'Position', [100 100 1000 800]);

% --- 子图 1: 关节位置 ---
subplot(3,1,1); hold on; grid on; box on;
plot(t_fine, q_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1); 
h_opt = plot(t_fine, q_opt_fine', 'LineWidth', 1.5); 
title('关节位置 (Joint Positions)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Angle (rad)');
legend([h_opt(1)], {'Optimized (B-Spline)'}, 'Location', 'best'); 

% --- 子图 2: 关节加速度 ---
subplot(3,1,2); hold on; grid on; box on;
plot(t_fine, qdd_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1);
plot(t_fine, qdd_opt_fine', 'LineWidth', 1.5);
title('关节加速度 (Joint Accelerations) - 注意观察平滑度', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Acc (rad/s^2)');

% --- 子图 3: Jerk ---
subplot(3,1,3); hold on; grid on; box on;
jerk_norm_init = sum(abs(qddd_init_fine)); 
jerk_norm_opt  = sum(abs(qddd_opt_fine));
area(t_fine, jerk_norm_init, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'none', 'DisplayName', 'Initial Jerk Sum');
plot(t_fine, jerk_norm_opt, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Optimized Jerk Sum');
title('加加速度总和 (Total Jerk Cost)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Jerk Cost'); xlabel('Time (s)');
legend('Location', 'best');

%% ================= 绘图 B: 晶圆安全性与动力学 =================
figure('Name', 'Wafer Safety & Dynamics', 'Color', 'w', 'Position', [150 150 1000 700]);

% --- 子图 1: 晶圆滑移风险 ---
subplot(2,1,1); hold on; grid on; box on;
patch([t_fine fliplr(t_fine)], [ones(size(t_fine)) zeros(size(t_fine))], 'g', 'FaceAlpha', 0.1, 'EdgeColor', 'none');
yline(1, 'r--', 'LineWidth', 2, 'Label', 'Slip Threshold');
plot(t_fine, risk_init, 'k--', 'LineWidth', 1, 'DisplayName', 'Initial Risk');
plot(t_fine, risk_opt, 'b-', 'LineWidth', 2, 'DisplayName', 'Optimized Risk');
title('晶圆滑移风险 (Wafer Slip Risk)');
ylabel('Risk Ratio'); legend('Safe Zone', 'Limit', 'Initial', 'Optimized');

% 检查最大风险
max_risk = max(risk_opt);
if max_risk > 1
    fprintf('注意：最终轨迹最大滑移系数为 %.3f (略微超限)\n', max_risk);
else
    fprintf('成功：最终轨迹最大滑移系数为 %.3f (安全)\n', max_risk);
end

% --- 子图 2: 关节力矩 ---
subplot(2,1,2); hold on; grid on; box on;
% 绘制力矩限制 (以关节1为例)
yline(tau_limit(1), 'r--', 'LineWidth', 1); yline(-tau_limit(1), 'r--', 'LineWidth', 1);
plot(t_fine, tau_init', '--', 'Color', [0.7 0.7 0.7]);
plot(t_fine, tau_opt', 'LineWidth', 1.5);
title('关节力矩 (Joint Torques) - B样条通常更平滑');
ylabel('Nm'); xlabel('Time (s)');
% 自动调整Y轴
ylim([-max(tau_limit)*1.2, max(tau_limit)*1.2]);

%% 9. 动画演示
figure('Color', 'w');
robot.plot(q_opt_fine(:,1)', 'workspace', [-1.5 1.5 -1.6 1.6 0 2], 'scale', 0.5);
hold on;
h_traj = plot3(nan,nan,nan, 'b-', 'LineWidth', 1.5);
ee_pos = [];
fprintf('播放 B样条高精度动画...\n');

% 降采样播放，否则太慢
play_step = max(1, round(N_fine / 150)); 

for i = 1 : play_step : N_fine
    robot.animate(q_opt_fine(:,i)');
    
    T = robot.fkine(q_opt_fine(:,i)');
    if isa(T, 'SE3'), pos = T.t'; else, pos = T(1:3,4)'; end
    ee_pos = [ee_pos; pos];
    set(h_traj, 'XData', ee_pos(:,1), 'YData', ee_pos(:,2), 'ZData', ee_pos(:,3));
    
    drawnow limitrate;
end

%% ================== 核心函数定义 ==================

% --- 1. 目标函数: 最小化 Jerk ---
function cost = bspline_objective(x, N_ctrl, Basis_ddot, dt)
    % x: [6*N_ctrl x 1] 控制点向量
    P = reshape(x, N_ctrl, 6)'; % [6 x N_ctrl]
    
    % 1. 恢复加速度
    Qdd = P * Basis_ddot; % [6 x N_actual]
    
    % 2. 计算 Jerk (加速度的导数)
    % 由于 Basis_ddot 已经是解析导数，Jerk 可以用数值差分近似，或者预计算 Basis_dddot
    % 这里用差分足够快且准
    Qddd = diff(Qdd, 1, 2) / dt;
    
    % 3. 平方和
    cost = sum(Qddd(:).^2);
end

% --- 2. 非线性约束 (晶圆 + 力矩 + 垂直) ---
function [c, ceq] = bspline_constraints(x, N_ctrl, Basis, Basis_dot, Basis_ddot, ...
                                        robot, mu, tau_max, ...
                                        idx_lift, xy_pick, idx_drop, xy_place)
    
    % 1. 从控制点恢复密集轨迹 (核心提速点：矩阵乘法代替了复杂的插值)
    P = reshape(x, N_ctrl, 6)'; 
    
    q   = P * Basis;      % [6 x 100]
    qd  = P * Basis_dot;
    qdd = P * Basis_ddot;
    
    N = size(q, 2);
    
    % 2. 之后的逻辑和你原来的代码完全一样！
    % (直接复制你原来 constraints_with_vertical 的逻辑，删掉 compute_derivatives 即可)
    
    c_wafer = zeros(N, 1);
    g = 9.81;
    
    % 力矩计算
        tau = robot.rne(q', qd', qdd')';

    for i = 1:N
        % 晶圆滑移
        J = robot.jacob0(q(:,i));
        dJ_qd = robot.jacob_dot(q(:,i), qd(:,i));
        x_dd = J * qdd(:,i) + dJ_qd;
        
        a_horiz = norm(x_dd(1:2));
        a_vert  = x_dd(3);
        
        effective_gravity = g + a_vert;
        if effective_gravity < 0
            c_wafer(i) = 1e3;
        else
            c_wafer(i) = a_horiz - mu * effective_gravity * 0.95; % 留余量
        end
    end
    
    % 力矩约束
    c_torque = [tau(:) - repmat(tau_max, N, 1); -tau(:) - repmat(tau_max, N, 1)];
    
    % 垂直约束
    c_vertical = [];
    tol = 0.002;
    for i = idx_lift
        T = robot.fkine(q(:,i));
        pos = T.t(1:2);
        c_vertical = [c_vertical; norm(pos - xy_pick(1:2)') - tol];
    end
    for i = idx_drop
        T = robot.fkine(q(:,i));
        pos = T.t(1:2);
        c_vertical = [c_vertical; norm(pos - xy_place(1:2)') - tol];
    end
    
    c = [c_wafer; c_torque; c_vertical];
    ceq = [];
end

% --- 3. B样条基函数计算 (Cox-de Boor 算法) ---
% 这是一个通用的 B样条计算器，不用依赖 Curve Fitting Toolbox
% --- 3. B样条基函数计算 (Cox-de Boor 算法) ---
% --- 3. B样条基函数计算 (Cox-de Boor 算法) ---
function [val, dval, ddval] = bspline_basis_val(order, knots, t, n_ctrl)
    % order: 阶数 (k=4 for cubic)
    % knots: 节点向量
    % t: 当前时间
    % n_ctrl: 控制点数量
    
    val   = zeros(n_ctrl, 1);
    
    % 【关键修正 1】防止 t 小于 0 或大于最大时间
    if t < knots(1), t = knots(1); end
    if t >= knots(end), t = knots(end) - 1e-8; end
    
    % 查找 t 在 knots 中的区间索引
    idx = find(knots > t, 1) - 1;
    
    if isempty(idx), return; end
    
    % 初始化基函数 N_{i,0}
    N = zeros(length(knots), order);
    N(idx, 1) = 1;
    
    % 递归计算 N_{i,p}
    for p = 1:order-1
        for i = (idx-p):idx
            % 左项
            if knots(i+p) - knots(i) == 0
                term1 = 0;
            else
                term1 = (t - knots(i)) / (knots(i+p) - knots(i)) * N(i, p);
            end
            
            % 右项
            if knots(i+p+1) - knots(i+1) == 0
                term2 = 0;
            else
                term2 = (knots(i+p+1) - t) / (knots(i+p+1) - knots(i+1)) * N(i+1, p);
            end
            
            N(i, p+1) = term1 + term2;
        end
    end
    
    % 提取值
    val(1:n_ctrl) = N(1:n_ctrl, order);
    
    % --- 计算导数 (数值差分) ---
    dt_local = 1e-4;
    
    % 调用子函数计算前后扰动值
    v2 = bspline_basis_val_simple(order, knots, t + dt_local, n_ctrl);
    v1 = bspline_basis_val_simple(order, knots, t - dt_local, n_ctrl);
    
    dval = (v2 - v1) / (2*dt_local);
    ddval = (v2 - 2*val + v1) / (dt_local^2);
end

% 简化的递归 (仅计算值，供差分调用)
function val = bspline_basis_val_simple(order, knots, t, n_ctrl)
     % 【关键修正 2】这里也要加上范围限制，防止 t-dt 变成负数
     if t < knots(1), t = knots(1); end
     if t >= knots(end), t = knots(end) - 1e-8; end
     
     idx = find(knots > t, 1) - 1;
     
     % 防止极端情况下 idx 为空或 0
     if isempty(idx) || idx < 1, val = zeros(n_ctrl, 1); return; end
     
     N = zeros(length(knots), order);
     N(idx, 1) = 1;
     for p = 1:order-1
        for i = (idx-p):idx
            d1 = knots(i+p) - knots(i);
            d2 = knots(i+p+1) - knots(i+1);
            t1 = 0; t2 = 0;
            if d1~=0, t1 = (t - knots(i))/d1 * N(i,p); end
            if d2~=0, t2 = (knots(i+p+1) - t)/d2 * N(i+1,p); end
            N(i, p+1) = t1 + t2;
        end
     end
     val = N(1:n_ctrl, order);
end