clear; clc; close all;

%% 1. 机器人建模
L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');
L(1).qlim=[-pi pi]; L(2).qlim=[-pi/2 5*pi/6]; L(3).qlim=[-pi 5*pi/12];
L(4).qlim=[-pi pi]; L(5).qlim=[-2*pi/3 2*pi/3]; L(6).qlim=[-pi pi];
L(1).m=1.02; L(2).m=0.65; L(3).m=1.354594; L(4).m=0.53; L(5).m=0.9865; L(6).m=0.2094;
L(1).I=[0.003712 0 0;0 0.003371 0;0 0 0.001273]; L(2).I=[0.001544 0 0;0 0.000431 0;0 0 0.00159];
L(3).I=[0.01256 0 0;0 0.01252 0;0 0 0.001381]; L(4).I=[0.000905 0 0;0 0.000468 0;0 0 0.001108];
L(5).I=[0.0067 0 0;0 0.006688 0;0 0 0.000658]; L(6).I=[0.000157 0 0;0 0.0001 0;0 0 0.000185];
L(1).r=[0;0;-0.0759]; L(2).r=[0;-0.042;0]; L(3).r=[0.0051;0;0.1273];
L(4).r=[-0.021;-0.03646;0]; L(5).r=[0;0;-0.1683]; L(6).r=[0;-0.01126;0];
L(1).B=0.9; L(2).B=0.9; L(3).B=0.9; L(4).B=0.9; L(5).B=0.9; L(6).B=0.9;
L(1).Tc=0.9; L(2).Tc=0.9; L(3).Tc=0.9; L(4).Tc=0.9; L(5).Tc=0.9; L(6).Tc=0.9;
robot=SerialLink(L,'name','WaferBot');

%% 2. 任务定义与密集参考轨迹生成 (修复跳变版)
% 必须先生成一条靠谱的 dense 轨迹，用它来反解出初始的控制点
pick_pos    = [1.41023, 0.02154, 1.05133, 0, pi, 0];
pick_up     = [1.41023, 0.02154, 1.40133, 0, pi, 0];
place_above = [-0.23631, 1.50316, 0.87841, 0, pi, pi];
place_pos   = [-0.23631, 1.50316, 0.47841, 0, pi, pi];
waypoints = {pick_pos, pick_up, place_above, place_pos};

% 时间分配
total_time = 5; 
N_lift = 25; N_move = 60; N_drop = 25;
N_actual = N_lift + N_move + N_drop; 
dt = total_time / (N_actual - 1);
t_dense = linspace(0, total_time, N_actual);

% --- 2.1 逆运动学求解关键点 (保证构型连续) ---
q_waypoints = zeros(6, 4);
fprintf('正在求解逆运动学...\n');

% 第1点
T = transl(waypoints{1}(1:3)) * rpy2tr(waypoints{1}(4:6));
q_waypoints(:,1) = robot.ikine(T, 'mask', [1 1 1 1 1 1])';

% 第2-4点 (使用上一点作为初值 q0，防止构型翻转)
for i = 2:4
    T = transl(waypoints{i}(1:3)) * rpy2tr(waypoints{i}(4:6));
    q_prev = q_waypoints(:,i-1)';
    
    % 特殊处理 Place Above (第3点)，提示它可能需要旋转
    if i == 3, q_prev(6) = q_prev(6) + pi; end 
    
    q_sol = robot.ikine(T, 'q0', q_prev, 'mask', [1 1 1 1 1 1]);
    
    if isempty(q_sol), error('IK failed at point %d', i); end
    q_waypoints(:,i) = q_sol';
end

% --- 2.2 生成密集参考轨迹 (混合轨迹) ---

% A. 提升段 (直线)
T_pick = robot.fkine(q_waypoints(:,1)); 
T_up   = robot.fkine(q_waypoints(:,2));
T_traj_lift = ctraj(T_pick, T_up, N_lift);
q_lift = robot.ikine(T_traj_lift, 'q0', q_waypoints(:,1)', 'mask', [1 1 1 1 1 1])';

% B. 平移段 (关节插值)
% 这里的关键是：确保 jtraj 的起点和 q_lift 的终点在数值上是连续的
q_lift_end = q_lift(:, end);
q_above_target = q_waypoints(:,3);

% 【核心修正 1】对齐第6轴，防止 jtraj 走冤枉路
% 如果起点是 3.1，终点是 -3.1，jtraj 会傻傻地转回去。我们强行把终点改成 3.18
for j = 1:6
    while q_above_target(j) - q_lift_end(j) > pi
        q_above_target(j) = q_above_target(j) - 2*pi;
    end
    while q_above_target(j) - q_lift_end(j) < -pi
        q_above_target(j) = q_above_target(j) + 2*pi;
    end
end
q_move = jtraj(q_lift_end, q_above_target, N_move)'; 

% C. 下降段 (直线)
T_above = robot.fkine(q_waypoints(:,3)); 
T_place = robot.fkine(q_waypoints(:,4));
T_traj_drop = ctraj(T_above, T_place, N_drop);
q_drop = robot.ikine(T_traj_drop, 'q0', q_move(:,end)', 'mask', [1 1 1 1 1 1])';

% D. 拼接 (去重)
q_init_dense = [q_lift(:, 1:end-1), q_move(:, 1:end-1), q_drop];

% 【核心修正 2】全局解缠 (The Ultimate Fix)
% 这一步会扫描所有关节数据，只要发现相邻点跳变超过 pi，就自动加减 2pi
% 彻底消除 "断崖"，让轨迹变平滑
q_init_dense = unwrap(q_init_dense, [], 2); 

% E. 更新维度信息
N_actual = size(q_init_dense, 2); 
dt = total_time / (N_actual - 1);
t_dense = linspace(0, total_time, N_actual);

fprintf('参考轨迹生成完毕 (N=%d)。已执行全局 Unwrap 处理跳变。\n', N_actual);
% 【新增】强制抹平参考轨迹的首尾，消除 Tracking 目标与静止约束的冲突
force_static_frames = 5; % 头尾各5个点强制静止
for j = 1:6
    % 强制起点静止
    q_init_dense(j, 1:force_static_frames) = q_init_dense(j, 1);
    % 强制终点静止
    q_init_dense(j, end-force_static_frames+1:end) = q_init_dense(j, end);
end
fprintf('已强制抹平参考轨迹首尾，防止初值冲突。\n');

%% 3. B样条初始化 (修改参数)
fprintf('正在初始化 B样条...\n');
k_order = 6;         % 5次 B样条
N_ctrl = 30;         % 【修改】增加到 30 个点，增加柔性，解决不可行问题

fprintf('正在初始化 B样条 (N_ctrl=%d, k=%d)...\n', N_ctrl, k_order);

% 生成节点向量
num_internal = N_ctrl - k_order;
knots = [zeros(1, k_order), linspace(0, total_time, num_internal + 2), repmat(total_time, 1, k_order-1)];
knots = knots([1:k_order, k_order+2 : end-k_order, end-k_order+1:end]);

% 计算基函数矩阵
Basis = zeros(N_ctrl, N_actual);
Basis_dot = zeros(N_ctrl, N_actual);
Basis_ddot = zeros(N_ctrl, N_actual);
for i=1:N_actual
    [val, dval, ddval] = bspline_basis_val(k_order, knots, t_dense(i), N_ctrl);
    Basis(:,i) = val; Basis_dot(:,i) = dval; Basis_ddot(:,i) = ddval;
end

%% 4. 构建约束 (Aeq, beq) - 修正版：加入直线引导点
fprintf('正在构建线性约束 (加入直线引导点)...\n');
Aeq = []; beq = [];

% --- 定义必经点 (Waypoints) ---
% 我们不仅约束原来的4个关键点，还要在 Lift 和 Drop 中间增加约束
% 这样能强迫 Stage 1 生成直的轨迹，而不是弧线

% 1. 原有的关键点索引
key_indices = [1, N_lift, N_lift+N_move-1, N_actual]; 

% 2. [新增] 直线段中间的引导点索引 (比如每隔 5 个点约束一次)
% lift_guides = 5 : 5 : (N_lift-1); 
% drop_guides = (N_lift+N_move-1 + 5) : 5 : (N_actual-1);

% 合并所有需要约束的索引
% all_constraint_indices = unique([key_indices, lift_guides, drop_guides]);
all_constraint_indices = unique([key_indices]);
q_targets_all = q_init_dense(:, all_constraint_indices); % 获取这些点的目标角度

% fprintf('  -> 增加了 %d 个中间引导点以保证直线度。\n', length(lift_guides) + length(drop_guides));

% --- 约束 1: 所有必经点 (Keypoints + Guides) ---
for k = 1:length(all_constraint_indices)
    t_now = t_dense(all_constraint_indices(k));
    [b_vec, ~, ~] = bspline_basis_val(k_order, knots, t_now, N_ctrl);
    b_vec = b_vec'; 
    
    for j = 1:6
        idx_start = (j-1)*N_ctrl + 1;
        idx_end   = j*N_ctrl;
        row = sparse(1, 6*N_ctrl);
        row(idx_start:idx_end) = b_vec; 
        Aeq = [Aeq; row];
        beq = [beq; q_targets_all(j, k)];
    end
end

% % --- 约束 2: 首尾静止 (降级为 P1=P2=P3) ---
% % 只约束速度和加速度为0，允许 Jerk 在 t=0 时刻跳变
% 
% for j = 1:6
%     idx_base = (j-1)*N_ctrl;
% 
%     % === 起点 (P1 = P2 = P3) ===
%     % 1. P1 - P2 = 0 (Vel = 0)
%     row = sparse(1, 6*N_ctrl); row(idx_base+1)=1; row(idx_base+2)=-1; Aeq=[Aeq;row]; beq=[beq;0];
%     % 2. P2 - P3 = 0 (Acc = 0)
%     row = sparse(1, 6*N_ctrl); row(idx_base+2)=1; row(idx_base+3)=-1; Aeq=[Aeq;row]; beq=[beq;0];
%     % 【关键】删除了 P3-P4=0 的约束
% 
%     % === 终点 (Pend = Pend-1 = Pend-2) ===
%     % 1. Pend - Pend-1 = 0
%     row = sparse(1, 6*N_ctrl); row(idx_base+N_ctrl)=1; row(idx_base+N_ctrl-1)=-1; Aeq=[Aeq;row]; beq=[beq;0];
%     % 2. Pend-1 - Pend-2 = 0
%     row = sparse(1, 6*N_ctrl); row(idx_base+N_ctrl-1)=1; row(idx_base+N_ctrl-2)=-1; Aeq=[Aeq;row]; beq=[beq;0];
%     % 【关键】删除了 Pend-2 - Pend-3 的约束
% end
% --- 约束 2: 首尾静止 (升级为 P1=P2=P3=P4) ---
% 强制 速度=0, 加速度=0, 加加速度(Jerk)=0
for j = 1:6
    idx_base = (j-1)*N_ctrl;
    
    % === 起点 (P1 = P2 = P3 = P4) ===
    % 1. P1 - P2 = 0 (Vel = 0)
    row = sparse(1, 6*N_ctrl); row(idx_base+1)=1; row(idx_base+2)=-1; Aeq=[Aeq;row]; beq=[beq;0];
    % 2. P2 - P3 = 0 (Acc = 0)
    row = sparse(1, 6*N_ctrl); row(idx_base+2)=1; row(idx_base+3)=-1; Aeq=[Aeq;row]; beq=[beq;0];
    % 3. [新增] P3 - P4 = 0 (Jerk = 0)
    row = sparse(1, 6*N_ctrl); row(idx_base+3)=1; row(idx_base+4)=-1; Aeq=[Aeq;row]; beq=[beq;0];
    
    % === 终点 (Pend = ... = Pend-3) ===
    % 1. Pend - Pend-1 = 0
    row = sparse(1, 6*N_ctrl); row(idx_base+N_ctrl)=1; row(idx_base+N_ctrl-1)=-1; Aeq=[Aeq;row]; beq=[beq;0];
    % 2. Pend-1 - Pend-2 = 0
    row = sparse(1, 6*N_ctrl); row(idx_base+N_ctrl-1)=1; row(idx_base+N_ctrl-2)=-1; Aeq=[Aeq;row]; beq=[beq;0];
    % 3. [新增] Pend-2 - Pend-3 = 0 (Jerk = 0)
    row = sparse(1, 6*N_ctrl); row(idx_base+N_ctrl-2)=1; row(idx_base+N_ctrl-3)=-1; Aeq=[Aeq;row]; beq=[beq;0];
end

Aeq = full(Aeq);

% 边界约束 (排列修正版)
q_min = robot.qlim(:,1); q_max = robot.qlim(:,2);
lb = []; ub = [];
for j=1:6
    lb = [lb; repmat(q_min(j), N_ctrl, 1)];
    ub = [ub; repmat(q_max(j), N_ctrl, 1)];
end

% 定义权重 (这是最难调的部分)
w_jerk   = 1.0;     % 基准
w_track  = 10.0;    % 保持形状
w_length = 100.0;   % 【新增】轨迹长度权重。试着给大一点，因为 rad 长度数值很小

%% 5. 第一阶段优化：跟踪+平滑预优化 (Hybrid Warm Start)
fprintf('--------------------------------------------------\n');
fprintf('STAGE 1: 混合预优化 (平滑度 + 形状保持)...\n');

% % --- 1. 生成并修正初值 ---
% P_fit = q_init_dense / Basis; 
% 
% % 【修改】只覆盖前3个点和后3个点 (配合新的 Aeq)
% for j = 1:6
%     P_fit(j, 1:3) = q_waypoints(j, 1);       % P1=P2=P3
%     P_fit(j, end-2:end) = q_waypoints(j, 4); % Pend=...
% end
% x_warm_start_guess = reshape(P_fit', [], 1); 

% --- 1. 生成并修正初值 ---
P_fit = q_init_dense / Basis; 
% 【修改】覆盖前4个点和后4个点 (配合 Jerk=0 的新约束)
for j = 1:6
    P_fit(j, 1:4) = q_waypoints(j, 1);       % P1=P2=P3=P4
    P_fit(j, end-3:end) = q_waypoints(j, 4); % Pend=...=Pend-3
end
x_warm_start_guess = reshape(P_fit', [], 1);

W_vec = ones(1, N_actual);   % 初始化全为 1
W_vec(1:8) = 0;              % 起点前 8 个点不强制跟踪 (给 Jerk=0 留出缓冲)
W_vec(end-7:end) = 0;        % 终点后 8 个点不强制跟踪
% --- 2. 权重微调 ---
w_jerk = 1.0; 
w_track = 1.0; % 【建议】先调小一点，给优化器更多自由度去满足 Feasibility

% 使用匿名函数传入额外的参数 (q_init_dense)
% obj_fun_stage1 = @(x) bspline_objective_hybrid(x, N_ctrl, Basis, Basis_dot, Basis_ddot, dt, ...
%                       q_init_dense, w_jerk, w_track, w_length, W_vec);
obj_fun_stage1 = @(x) bspline_objective(x, N_ctrl, Basis_ddot, dt);
% --- 3. 运行 Stage 1 ---
% 这一步不再只是为了平滑，更是为了在满足约束的同时"锁住"轨迹形状
options_stage1 = optimoptions('fmincon', 'Display', 'iter', ...
    'Algorithm', 'sqp', 'MaxIterations', 80,  'MaxFunctionEvaluations', 2e5);

fprintf('正在运行混合优化 (锁定形状 + 消除抖动)...\n');
[x_warm, fval1] = fmincon(obj_fun_stage1, x_warm_start_guess, [], [], Aeq, beq, lb, ub, [], options_stage1);

% === 诊断 Stage 1 ===
P_warm_chk = reshape(x_warm, N_ctrl, 6)';
q_warm_chk = P_warm_chk * Basis;
track_err = max(max(abs(q_warm_chk - q_init_dense)));
fprintf('STAGE 1 诊断: 最大偏离度 = %.4f rad (应 < 0.2)\n', track_err);
fprintf('--------------------------------------------------\n');

%% 6. 第二阶段优化：全动力学优化
fprintf('STAGE 2: 动力学与防滑移优化...\n');

% 目标函数切换回纯 Jerk (因为 Stage 1 已经给了很好的形状，Stage 2 只需要微调)
% 或者：如果你担心 Stage 2 也会乱飞，可以继续使用 hybrid 目标，但把 w_track 调小
obj_fun_stage2 = @(x) bspline_objective_hybrid(x, N_ctrl, Basis, Basis_dot, Basis_ddot, dt, ...
                      q_init_dense, w_jerk, 0, w_length, []); % w_track=0 (不再强制跟踪初值)

mu_wafer = 0.25;
tau_limit = [100; 100; 80; 50; 50; 20];
idx_lift_range = 1 : N_lift;
idx_drop_range = (N_actual - N_drop + 1) : N_actual;

nonlcon_func = @(x) bspline_constraints(x, N_ctrl, Basis, Basis_dot, Basis_ddot, ...
                    robot, mu_wafer, tau_limit, ...
                    idx_lift_range, pick_pos(1:2), idx_drop_range, place_pos(1:2));

if isempty(gcp('nocreate')), try parpool; catch, end; end
options = optimoptions('fmincon', 'Display', 'iter-detailed', ...
    'Algorithm', 'sqp', ...
    'MaxIterations', 200, ... 
    'MaxFunctionEvaluations', 2e5, ...
    'UseParallel', true);

% 使用 Stage 1 的结果作为初值
[x_opt, fval] = fmincon(obj_fun_stage2, x_warm, [], [], Aeq, beq, lb, ub, nonlcon_func, options);

%% ================= 1. 数据恢复与预处理 =================
fprintf('正在恢复轨迹数据...\n');

% 1.1 基础参数定义 (统一时间轴)
t_fine = t_dense; % 将原程序的 t_dense 映射为 t_fine
N_fine = length(t_fine);

% 1.2 从优化后的控制点 (x_opt) 恢复轨迹
P_opt = reshape(x_opt, N_ctrl, 6)'; % [6 x N_ctrl]
q_opt_fine   = P_opt * Basis;       % 位置 [6 x N_fine]
qd_opt_fine  = P_opt * Basis_dot;   % 速度
qdd_opt_fine = P_opt * Basis_ddot;  % 加速度

% 1.3 计算加加速度 (Jerk) - 数值微分
qddd_opt_fine = gradient(qdd_opt_fine, dt);

%% 1.4 从初始控制点 (x0) 恢复初始轨迹 (用于对比)
% 注意：此处假设 x0 是优化前的初始猜测控制点
if exist('x_warm_start_guess', 'var')
    P_init = reshape(x_warm_start_guess, N_ctrl, 6)';
    q_init_fine   = P_init * Basis;
    qdd_init_fine = P_init * Basis_ddot;
    qddd_init_fine = gradient(qdd_init_fine, dt);
else
    warning('未找到变量 x0，将跳过初始轨迹对比，仅显示优化结果。');
    q_init_fine = q_opt_fine; % 兜底防止报错
    qdd_init_fine = qdd_opt_fine;
    qddd_init_fine = qddd_opt_fine;
end
%% 
% 1.5 保存结果结构体
rbt_transport1_traj = struct;
rbt_transport1_traj.q = q_opt_fine; 
rbt_transport1_traj.qd = qd_opt_fine; 
rbt_transport1_traj.qdd = qdd_opt_fine; 
rbt_transport1_traj.t = t_fine;
rbt_transport1_traj.dt = dt;
rbt_transport1_traj.P_opt = P_opt;%控制点
rbt_transport1_traj.N = N_ctrl;%控制点数量
filename = 'rbt_transport1_traj.mat';
save(filename, 'rbt_transport1_traj');
fprintf('数据已保存至 %s\n', filename);

%% 
load('rbt_transport1_traj');
q_opt_fine=rbt_transport1_traj.q ; 
qd_opt_fine = rbt_transport1_traj.qd; 
qdd_opt_fine = rbt_transport1_traj.qdd; 
t_fine = rbt_transport1_traj.t;
dt = rbt_transport1_traj.dt;
P_opt = rbt_transport1_traj.P_opt;%控制点
N_ctrl = rbt_transport1_traj.N;%控制点数量
qddd_opt_fine = gradient(qdd_opt_fine, dt);

%% ================= 2. 绘图 A: 基础关节状态分析 =================
figure('Color','w', 'Name', 'Basic Joint States', 'Position', [50 50 1000 700]);
sgtitle('B-Spline Optimization Results: Joint States');

% --- 子图 1: 位置 ---
subplot(2,2,1); 
plot(t_fine, q_opt_fine', 'LineWidth', 1.2); 
title('关节位置 (Position)'); xlabel('Time (s)'); ylabel('rad'); 
grid on; axis tight; box on;

% --- 子图 2: 速度 ---
subplot(2,2,2); 
plot(t_fine, qd_opt_fine', 'LineWidth', 1.2); 
title('关节速度 (Velocity)'); xlabel('Time (s)'); ylabel('rad/s'); 
grid on; axis tight; box on;

% --- 子图 3: 加速度 ---
subplot(2,2,3); 
plot(t_fine, qdd_opt_fine', 'LineWidth', 1.2); 
title('关节加速度 (Acceleration)'); xlabel('Time (s)'); ylabel('rad/s^2'); 
grid on; axis tight; box on;

% --- 子图 4: 加加速度 (Jerk) ---
subplot(2,2,4); 
plot(t_fine, qddd_opt_fine', 'LineWidth', 1.2); 
title('关节加加速度 (Jerk)'); xlabel('Time (s)'); ylabel('rad/s^3'); 
grid on; axis tight; box on;

%% ================= 3. 绘图 B: 运动学特性对比 (优化前 vs 优化后) =================
figure('Color', 'w', 'Name', 'Kinematics Comparison', 'Position', [100 100 1000 800]);

% --- 子图 1: 关节位置对比 ---
subplot(3,1,1); hold on; grid on; box on;
% 技巧：只给第一条线加 Handle，用于生成干净的 Legend
h_init = plot(t_fine, q_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1); 
h_opt  = plot(t_fine, q_opt_fine', 'LineWidth', 1.5); 
% 使用 ColorOrder 自动分配颜色，但覆盖初始化轨迹为灰色
title('关节位置对比 (Position Comparison)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Angle (rad)');
% 仅显示两类图例
legend([h_init(1), h_opt(1)], {'Initial (Ref)', 'Optimized'}, 'Location', 'best'); 

% --- 子图 2: 关节加速度对比 ---
subplot(3,1,2); hold on; grid on; box on;
plot(t_fine, qdd_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1);
plot(t_fine, qdd_opt_fine', 'LineWidth', 1.5);
title('关节加速度对比 (Acceleration Comparison)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Acc (rad/s^2)');

% --- 子图 3: Jerk 代价 (总和) 对比 ---
subplot(3,1,3); hold on; grid on; box on;
% 计算每个时刻所有关节 Jerk 的绝对值之和 (L1 Norm)
jerk_cost_init = sum(abs(qddd_init_fine), 1); 
jerk_cost_opt  = sum(abs(qddd_opt_fine), 1);

% 使用面积图显示初始 Jerk，实线显示优化后 Jerk
area(t_fine, jerk_cost_init, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'none', 'DisplayName', 'Initial Jerk Sum');
plot(t_fine, jerk_cost_opt, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Optimized Jerk Sum');

title('平滑度分析: 加加速度总和 (Total Jerk Cost)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Sum |Jerk|'); xlabel('Time (s)');
legend('show', 'Location', 'best');

%% ================= 4. 绘图 C: 晶圆安全性检查 (High Resolution) =================
% 前置检查：确保 robot 对象和计算函数存在
if exist('robot', 'var') && exist('calculate_slip_risk', 'file')
    
    figure('Name', 'Wafer Safety Check', 'Color', 'w', 'Position', [150 150 800 600]);
    
    % --- 4.1 计算风险 ---
    % 注意：传入的是 qd_opt_fine (速度) 而不是 qd_fine
    risk_opt_fine = calculate_slip_risk(q_opt_fine, qd_opt_fine, qdd_opt_fine, robot, mu_wafer);
    
    % --- 子图 1: 滑移风险 ---
    subplot(2,1,1); hold on; grid on; box on;
    
    % 绘制安全区域背景 (绿色)
    patch([t_fine fliplr(t_fine)], [ones(size(t_fine)) zeros(size(t_fine))], ...
          'g', 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'DisplayName', 'Safe Zone');
    
    % 绘制阈值线
    yline(1, 'r--', 'LineWidth', 2, 'Label', 'Slip Threshold', 'LabelHorizontalAlignment', 'left');
    
    % 绘制风险曲线
    plot(t_fine, risk_opt_fine, 'b-', 'LineWidth', 2, 'DisplayName', 'Risk Ratio');
    
    title('晶圆滑移风险 (Slip Risk Ratio)', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel('Risk Ratio (<1 is Safe)'); 
    legend('Location', 'best');
    
    % 终端输出警告
    max_risk = max(risk_opt_fine);
    if max_risk > 1
        fprintf(2, '警告：插值后的轨迹在某些点超过滑移阈值 (Max: %.4f)。\n', max_risk);
    else
        fprintf('安全检查通过：最大滑移风险为 %.4f (安全阈值 1.0)\n', max_risk);
    end

    % --- 子图 2: 末端笛卡尔加速度 ---
    subplot(2,1,2); hold on; grid on; box on;
    acc_cart_fine = zeros(1, N_fine);
    
    % 循环计算每个点的笛卡尔加速度
    for k=1:N_fine
        J = robot.jacob0(q_opt_fine(:,k));
        dJ = robot.jacob_dot(q_opt_fine(:,k), qd_opt_fine(:,k));
        % 笛卡尔加速度 = J*qdd + dJ*qd (此处注意 dJ 计算时需要 qd)
        % 假设 robot.jacob_dot 返回的是 J_dot * qd 的结果项，或者 dJ 矩阵
        % 通常公式为: acc = J * qdd + J_dot * qd
        
        % 如果 robot.jacob_dot 返回矩阵 dJ/dt:
        acc = J * qdd_opt_fine(:,k) + dJ; 
        
        % *注意*：如果你的 robot.jacob_dot 已经包含了乘法 (即返回 vector)，请去掉后面的乘法
        % 此处按标准机器人学公式写通用形式
        
        acc_cart_fine(k) = norm(acc(1:3)); % 仅取线加速度 xyz
    end
    
    plot(t_fine, acc_cart_fine, 'k-', 'LineWidth', 1.5);
    title('末端笛卡尔加速度 (End-Effector Cartesian Acceleration)', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel('Acc (m/s^2)'); xlabel('Time (s)');
    
else
    warning('未检测到 "robot" 对象或 "calculate_slip_risk" 函数，跳过安全性绘图。');
end

%% 9. 动画演示
fprintf('\n按任意键开始播放动画...\n');
pause(1); % 等待绘图完成

figure('Color', 'w', 'Name', 'Animation');
robot.plot(q_opt_fine(:,1)', 'workspace', [-1.5 1.5 -1.6 1.6 0 2], 'scale', 0.5, 'view', [45 30]);
hold on;

% 绘制末端轨迹线
ee_pos = [];
h_traj = plot3(nan, nan, nan, 'b-', 'LineWidth', 1.5);

for i = 1:2:N_actual % 隔点播放加速
    robot.animate(q_opt_fine(:,i)');
    
    T = robot.fkine(q_opt_fine(:,i)');
    if isa(T, 'SE3'), p = T.t'; else, p = T(1:3,4)'; end
    ee_pos = [ee_pos; p];
    set(h_traj, 'XData', ee_pos(:,1), 'YData', ee_pos(:,2), 'ZData', ee_pos(:,3));
    
    drawnow limitrate;
end

%% ================== 子函数定义 ==================
function cost = bspline_objective(x, N_ctrl, Basis_ddot, dt)
    P = reshape(x, N_ctrl, 6)';
    Qdd = P * Basis_ddot;
    Qddd = diff(Qdd, 1, 2) / dt; % 差分求 Jerk
    cost = sum(Qddd(:).^2);
end

function [c, ceq] = bspline_constraints(x, N_ctrl, Basis, Basis_dot, Basis_ddot, ...
                                        robot, mu, tau_max, ...
                                        idx_lift, xy_pick, idx_drop, xy_place)
    P = reshape(x, N_ctrl, 6)';
    q = P * Basis; qd = P * Basis_dot; qdd = P * Basis_ddot;
    N = size(q, 2);
    
    % 力矩与滑移
    c_wafer = zeros(N, 1);
    g = 9.81;
    % 简化计算，实际可用 robot.rne
    % 这里仅做结构演示，请确保 compute_dynamics 或 robot.rne 可用
        tau = robot.rne(q', qd', qdd')';
 
    for i = 1:N
        J = robot.jacob0(q(:,i));
        dJ_qd = robot.jacob_dot(q(:,i), qd(:,i));
        acc = J * qdd(:,i) + dJ_qd;
        a_horiz = norm(acc(1:2)); a_vert = acc(3);
        eff_g = g + a_vert;
        if eff_g < 0, c_wafer(i) = 1e3; else, c_wafer(i) = a_horiz - mu * eff_g * 0.9; end
    end
    c_torque = [tau(:) - repmat(tau_max, N, 1); -tau(:) - repmat(tau_max, N, 1)];
    
    % 垂直约束 (只在特定段)
    c_vert = [];
    tol = 0.0002;
    % 仅取样几个点检查以加速
    for i = idx_lift(1:3:end)
        T = robot.fkine(q(:,i)); pos = T.t(1:2);
        c_vert = [c_vert; norm(pos - xy_pick(1:2)') - tol];
    end
    for i = idx_drop(1:3:end)
        T = robot.fkine(q(:,i)); pos = T.t(1:2);
        c_vert = [c_vert; norm(pos - xy_place(1:2)') - tol];
    end
    
    c = [c_wafer; c_torque; c_vert];
    ceq = [];
end

function [val, dval, ddval] = bspline_basis_val(order, knots, t, n_ctrl)
    val = zeros(n_ctrl, 1);
    if t < knots(1), t = knots(1); end
    if t >= knots(end), t = knots(end) - 1e-8; end
    idx = find(knots > t, 1) - 1;
    if isempty(idx), return; end
    N = zeros(length(knots), order); N(idx, 1) = 1;
    for p = 1:order-1
        for i = (idx-p):idx
            if knots(i+p)==knots(i), t1=0; else, t1=(t-knots(i))/(knots(i+p)-knots(i))*N(i,p); end
            if knots(i+p+1)==knots(i+1), t2=0; else, t2=(knots(i+p+1)-t)/(knots(i+p+1)-knots(i+1))*N(i+1,p); end
            N(i, p+1) = t1 + t2;
        end
    end
    val(1:n_ctrl) = N(1:n_ctrl, order);
    
    dt = 1e-4;
    v2 = bspline_basis_val_simple(order, knots, t+dt, n_ctrl);
    v1 = bspline_basis_val_simple(order, knots, t-dt, n_ctrl);
    dval = (v2-v1)/(2*dt);
    ddval = (v2-2*val+v1)/(dt^2);
end

function val = bspline_basis_val_simple(order, knots, t, n_ctrl)
    if t < knots(1), t = knots(1); end
    if t >= knots(end), t = knots(end) - 1e-8; end
    idx = find(knots > t, 1) - 1;
    N = zeros(length(knots), order); N(idx, 1) = 1;
    for p = 1:order-1
        for i = (idx-p):idx
            if knots(i+p)==knots(i), t1=0; else, t1=(t-knots(i))/(knots(i+p)-knots(i))*N(i,p); end
            if knots(i+p+1)==knots(i+1), t2=0; else, t2=(knots(i+p+1)-t)/(knots(i+p+1)-knots(i+1))*N(i+1,p); end
            N(i, p+1) = t1 + t2;
        end
    end
    val = N(1:n_ctrl, order);
end
% --- 新增：混合目标函数 (Jerk + Tracking) ---
function cost = bspline_objective_hybrid(x, N_ctrl, Basis, Basis_dot, Basis_ddot, dt, q_ref, w_jerk, w_track, w_length, W_vec)
    P = reshape(x, N_ctrl, 6)';
    
    % --- 1. Jerk 项 (平滑度) ---
    % 数量级通常很大 (10^3 ~ 10^5)，取决于时间 dt
    Qdd = P * Basis_ddot;
    Qddd = diff(Qdd, 1, 2) / dt; 
    cost_jerk = sum(Qddd(:).^2);
    
    % --- 2. Tracking 项 (形状保持) ---
    % 数量级通常较小 (10^0 ~ 10^2)
    Q_current = P * Basis;
    diff_track = Q_current - q_ref;
    if nargin >= 11 && ~isempty(W_vec)
        weighted_diff = diff_track .* repmat(W_vec, 6, 1);
        cost_track = sum(weighted_diff(:).^2);
    else
        cost_track = sum(diff_track(:).^2);
    end
    
    % --- 3. [新增] Length 项 (轨迹长度) ---
    % 计算相邻点之间的欧氏距离之和
    % 数量级通常很小 (10^0 ~ 10^1 rad)
    diff_q = diff(Q_current, 1, 2); % 相邻点差分
    segment_lengths = sqrt(sum(diff_q.^2, 1)); % 每一步的长度
    cost_length = sum(segment_lengths);
    
    % --- 4. 总代价 (加权求和) ---
    % 注意：由于 Jerk 数值很大，Length 数值很小
    % w_length 通常需要设得很大 (比如 1000 或 10000) 才能产生影响
    cost = w_jerk * cost_jerk + w_track * cost_track + w_length * cost_length;
end
function risk = calculate_slip_risk(q, qd, qdd, robot, mu)
    N = size(q, 2);
    risk = zeros(1, N);
    g = 9.81;
    for i = 1:N
        J = robot.jacob0(q(:,i));
        dJ_qd = robot.jacob_dot(q(:,i), qd(:,i)); % 注意这里是向量
        x_dd = J * qdd(:,i) + dJ_qd;
        
        a_horiz = norm(x_dd(1:2));
        a_vert  = x_dd(3);
        
        limit = mu * (g + a_vert);
        if limit <= 0
            risk(i) = 10; % 危险：失重
        else
            risk(i) = a_horiz / limit;
        end
    end
end