clear; clc; close all;

%% 1. 机器人建模 (保持你的参数不变)
L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');

% 关节限位
L(1).qlim=[-pi pi]; L(2).qlim=[-pi/2 5*pi/6]; L(3).qlim=[-pi 5*pi/12];
L(4).qlim=[-pi pi]; L(5).qlim=[-2*pi/3 2*pi/3]; L(6).qlim=[-pi pi];

% 动力学参数 (保持不变)
L(1).m = 1.02; L(2).m = 0.65; L(3).m = 1.354594;
L(4).m = 0.53; L(5).m = 0.9865; L(6).m = 0.2094;
L(1).I = [0.003712 0 0; 0 0.003371 0.0; 0 0.0 0.001273];
L(2).I = [0.001544 0.0 0; 0.0 0.000431 0; 0 0 0.00159];
L(3).I = [0.01256 0 0; 0 0.01252 0; 0 0 0.001381];
L(4).I = [0.000905 0 0; 0 0.000468 0; 0 0.0 0.001108];
L(5).I = [0.0067 0 0; 0 0.006688 0.0; 0 0.0 0.000658];
L(6).I = [0.000157 0 0; 0 0.0001 0; 0 0 0.000185];
L(1).r=[0;0.0;-0.0759]; L(2).r=[0.0;-0.042;0.0]; L(3).r=[0.0051;0.0;0.1273];
L(4).r=[-0.021;-0.03646;0]; L(5).r=[0;0;-0.1683]; L(6).r=[0;-0.01126;0];
L(1).B = 0.9; L(2).B = 0.9; L(3).B = 0.9; L(4).B = 0.9; L(5).B = 0.9; L(6).B = 0.9;
L(1).Tc = 0.9; L(2).Tc = 0.9; L(3).Tc = 0.9; L(4).Tc = 0.9; L(5).Tc = 0.9; L(6).Tc = 0.9;

robot=SerialLink(L,'name','WaferBot');

%% 2. 任务点定义
% home_pos    = [0.8, 0, 1.6, 0, pi, 0];
pick_pos    = [1.4, 0.02, 1.05, 0, pi, 0];
pick_up     = [1.4, 0.02, 1.4, 0, pi, 0];
place_above = [-0.2, 1.5, 0.9, 0, pi, pi];
place_pos   = [-0.2, 1.5, 0.5, 0, pi, pi];
waypoints = {pick_pos, pick_up, place_above, place_pos};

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

%% 5. 优化问题定义
% 目标：最小化 Jerk (平滑)
% 约束：
% 1. 关节位置限位 (Bounds)
% 2. 必须经过 Waypoints (Equality)
% 3. 晶圆不滑动 (加速度 < mu*g) (Inequality)
% 4. 电机力矩限制 (Inequality)
if isempty(gcp('nocreate'))
    try
        parpool; % 尝试启动默认并行池
    catch
        fprintf('警告: 无法启动并行池，可能未安装 Parallel Computing Toolbox。\n');
        options.UseParallel = false; % 如果没工具箱，就关掉并行
    end
end
options = optimoptions('fmincon', ...
    'Display', 'iter-detailed', ...
    'MaxIterations', 200, ...      % 演示用，实际可设大
    'MaxFunctionEvaluations', 5e4, ...
    'Algorithm', 'sqp', ...        % SQP 算法对非线性约束处理较好
    'StepTolerance', 1e-6);
options.UseParallel = true;
% === 边界约束 (Bounds) ===
q_min = robot.qlim(:,1);
q_max = robot.qlim(:,2);
lb = repmat(q_min, N_actual, 1);
ub = repmat(q_max, N_actual, 1);

% === 等式约束 (必须经过 Waypoints) ===
% 由于采用了分段生成，关键点索引必须根据各段点数精确指定，不能用 linspace

% 1. 定义关键点在总轨迹中的精确索引
% 对应 waypoints = {pick_pos, pick_up, place_above, place_pos}
idx_1 = 1;                          % Pick Pos
idx_2 = N_lift;                     % Pick Up
idx_3 = N_lift + N_move - 1;        % Place Above
idx_4 = N_actual;                   % Place Pos

knot_indices = [idx_1, idx_2, idx_3, idx_4];
% 【新增】 2. 边界静止约束 (Zero Velocity & Acceleration at Ends)
% ==========================================================
% 强制 q(:,1)==q(:,2)==q(:,3) 和 q(:,end)==q(:,end-1)==q(:,end-2)
% 这样自然保证了 起点和终点 的 速度=0, 加速度=0

% --- A. 起点静止 (Start Rest) ---
% 约束 q(:,1) - q(:,2) = 0
% 2构建约束矩阵
Aeq = []; beq = [];

% 确保 q_waypoints 的列数与 knot_indices 长度一致 (应该是4)
if size(q_waypoints, 2) ~= length(knot_indices)
    error('关键点数量与 q_waypoints 列数不匹配，请检查 waypoints 定义');
end

for k = 1:length(knot_indices)
    idx_in_var = knot_indices(k); % 当前关键点在轨迹中的时间步索引
    
    % 对每个关节施加约束
    for joint = 1:6
        % 计算变量在优化向量 x 中的全局索引
        % x 排列方式: [q_t1; q_t2; ...; q_tN]
        idx_global = (idx_in_var - 1) * 6 + joint;
        
        % 构建稀疏矩阵行
        row = sparse(1, idx_global, 1, 1, 6 * N_actual);
        
        Aeq = [Aeq; row];
        beq = [beq; q_waypoints(joint, k)];
    end
end

for joint = 1:6
    % q(:,1) 的索引是 joint
    % q(:,2) 的索引是 joint + 6
    idx_t1 = joint;
    idx_t2 = joint + 6;
    
    row = sparse(1, 6*N_actual);
    row(idx_t1) = 1;
    row(idx_t2) = -1;
    
    Aeq = [Aeq; row];
    beq = [beq; 0];
end

% 约束 q(:,2) - q(:,3) = 0 (配合上面，实现加速度为0)
for joint = 1:6
    idx_t2 = joint + 6;
    idx_t3 = joint + 12;
    
    row = sparse(1, 6*N_actual);
    row(idx_t2) = 1;
    row(idx_t3) = -1;
    
    Aeq = [Aeq; row];
    beq = [beq; 0];
end

% --- B. 终点静止 (End Rest) ---
% 约束 q(:,end) - q(:,end-1) = 0
for joint = 1:6
    idx_tend   = (N_actual - 1) * 6 + joint;
    idx_tend_1 = (N_actual - 2) * 6 + joint;
    
    row = sparse(1, 6*N_actual);
    row(idx_tend)   = 1;
    row(idx_tend_1) = -1;
    
    Aeq = [Aeq; row];
    beq = [beq; 0];
end

% 约束 q(:,end-1) - q(:,end-2) = 0
for joint = 1:6
    idx_tend_1 = (N_actual - 2) * 6 + joint;
    idx_tend_2 = (N_actual - 3) * 6 + joint;
    
    row = sparse(1, 6*N_actual);
    row(idx_tend_1) = 1;
    row(idx_tend_2) = -1;
    
    Aeq = [Aeq; row];
    beq = [beq; 0];
end

% 消除稀疏矩阵警告 (可选)
Aeq = full(Aeq);

% === 非线性约束函数句柄 ===
% 需要传入 robot 对象和物理参数
mu_wafer = 0.3; % 晶圆摩擦系数 (典型值 0.2-0.4)
tau_limit = [100; 100; 80; 40; 40; 20]; % 电机峰值力矩
% 定义各阶段的索引范围
idx_lift = 1 : N_lift;
idx_drop = (N_actual - N_drop + 1) : N_actual;
nonlcon_func = @(x) constraints_with_vertical(x, dt, robot, mu_wafer, tau_limit, ...
                    idx_lift, pick_pos(1:2), ...   % 提升段需保持 pick_pos 的 xy
                    idx_drop, place_pos(1:2));     % 下降段需保持 place_pos 的 xy
%% 6. 执行优化
fprintf('开始轨迹优化 (粗粒度 N=%d)...\n', N_actual);
tic;
obj_fun = @(x) objective_min_jerk(x, dt, N_actual);
[q_opt_vec, fval, exitflag] = fmincon(obj_fun, q0_vec, [], [], Aeq, beq, lb, ub, nonlcon_func, options);
opt_time = toc;
fprintf('优化完成，耗时 %.2f 秒\n', opt_time);

% 得到粗粒度的优化结果
q_opt_coarse = reshape(q_opt_vec, 6, N_actual);
t_coarse = (0:N_actual-1) * dt;

rbt_q_opt = struct;
rbt_q_opt.qopt = q_opt_coarse;
filename = 'rbt_q_opt.mat';
save(filename,'rbt_q_opt');
% load('rbt_q_opt.mat');
% q_opt_coarse = rbt_q_opt.qopt;
% t_coarse = (0:N_actual-1) * dt;
%% 6.5 [新增] 后处理：高精度重采样 (Resampling)
% 目的：将粗糙的优化结果平滑化，生成用于控制和绘图的高密度轨迹
fprintf('正在进行高精度重采样...\n');

% 定义新的高频时间步长 (例如 0.005s = 200Hz，或与你控制器的周期一致)
dt_fine = 0.005; 
t_fine = 0 : dt_fine : total_time;
N_fine = length(t_fine);

q_opt_fine = zeros(6, N_fine);

% 使用平滑样条 (Cubic Smoothing Spline)
% p 是平滑参数 (0 = 最小二乘直线, 1 = 硬插值)
% 对于机器人轨迹，通常 0.999 到 0.99999 效果最好
smooth_p = 0.999; 

for i = 1:6
    % csaps(x, y, p, x_new)
    q_opt_fine(i, :) = csaps(t_coarse, q_opt_coarse(i,:), smooth_p, t_fine);
end
% for i = 1:6
%     % 使用 pchip 保形插值
%     q_opt_fine(i, :) = pchip(t_coarse, q_opt_coarse(i,:), t_fine);
% end
% 保存最终的高精度轨迹

%% 7. 结果分析与绘图 (全部基于 Fine 数据)
fprintf('正在计算详细对比数据 (基于高精度网格)...\n');

% --- 1. 计算高精度导数 ---
% 注意：必须基于 dt_fine 计算，否则速度加速度数值会错
[qd_fine, qdd_fine, qddd_fine] = compute_derivatives(q_opt_fine, dt_fine);

% --- 2. 还原初始轨迹并重采样 (为了对比画图) ---
q_init_coarse = reshape(q0_vec, 6, N_actual);
q_init_fine = zeros(6, N_fine);
for i=1:6
    q_init_fine(i,:) = spline(t_coarse, q_init_coarse(i,:), t_fine); % 同样插值以便对比
end
[qd_init_fine, qdd_init_fine, qddd_init_fine] = compute_derivatives(q_init_fine, dt_fine);

% --- 3. 计算动力学力矩 (基于高精度) ---
tau_init = zeros(6, N_fine);
tau_opt  = zeros(6, N_fine);

% 建议使用循环以避免内存溢出，或者分块计算
try
    % 如果内存够大，尝试一次性计算
    tau_init = robot.rne(q_init_fine', qd_init_fine', qdd_init_fine')';
    tau_opt  = robot.rne(q_opt_fine',  qd_fine',      qdd_fine')';
catch
    % 否则循环计算
    for k = 1:N_fine
        tau_init(:,k) = robot.rne(q_init_fine(:,k)', qd_init_fine(:,k)', qdd_init_fine(:,k)');
        tau_opt(:,k)  = robot.rne(q_opt_fine(:,k)',  qd_fine(:,k)',      qdd_fine(:,k)');
    end
end

%% ================= 绘图 A: 运动学特性对比 =================
figure('Color', 'w', 'Name', 'Kinematics Comparison (Fine Grid)', 'Position', [100 100 1000 800]);

% --- 子图 1: 关节位置 ---
subplot(3,1,1); hold on; grid on; box on;
plot(t_fine, q_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1); 
h_opt = plot(t_fine, q_opt_fine', 'LineWidth', 1.5); 
title('关节位置 (Joint Positions)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Angle (rad)');
legend([h_opt(1)], {'Optimized (Fine)'}, 'Location', 'best'); 

% --- 子图 2: 关节加速度 ---
subplot(3,1,2); hold on; grid on; box on;
plot(t_fine, qdd_init_fine', '--', 'Color', [0.7 0.7 0.7], 'LineWidth', 1);
plot(t_fine, qdd_fine', 'LineWidth', 1.5);
title('关节加速度 (Joint Accelerations)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Acc (rad/s^2)');

% --- 子图 3: Jerk ---
subplot(3,1,3); hold on; grid on; box on;
jerk_norm_init = sum(abs(qddd_init_fine)); 
jerk_norm_opt  = sum(abs(qddd_fine));
area(t_fine, jerk_norm_init, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'none');
plot(t_fine, jerk_norm_opt, 'b-', 'LineWidth', 1.5);
title('加加速度总和 (Total Jerk Cost)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Jerk Cost'); xlabel('Time (s)');

%% ================= 绘图 B: 晶圆安全性检查 (基于高精度) =================
figure('Name', 'Wafer Safety Check (Fine Grid)', 'Color', 'w', 'Position', [150 150 800 600]);

% 重新计算风险 (传入 fine 数据)
risk_opt_fine = calculate_slip_risk(q_opt_fine, qd_fine, qdd_fine, robot, mu_wafer);

subplot(2,1,1); hold on; grid on; box on;
patch([t_fine fliplr(t_fine)], [ones(size(t_fine)) zeros(size(t_fine))], 'g', 'FaceAlpha', 0.1, 'EdgeColor', 'none');
yline(1, 'r--', 'LineWidth', 2, 'Label', 'Slip Threshold');
plot(t_fine, risk_opt_fine, 'b-', 'LineWidth', 2);
title('晶圆滑移风险 (High Resolution Check)');
ylabel('Risk Ratio'); 

% 检查插值后是否超标
max_risk = max(risk_opt_fine);
if max_risk > 1
    fprintf('警告：插值后的轨迹在某些点略微超过滑移阈值 (Max: %.4f)。建议在优化约束中留出5%%余量。\n', max_risk);
end

% 笛卡尔加速度
subplot(2,1,2); hold on; grid on; box on;
acc_cart_fine = zeros(1, N_fine);
for k=1:N_fine
    J = robot.jacob0(q_opt_fine(:,k));
    dJ = robot.jacob_dot(q_opt_fine(:,k), qd_fine(:,k));
    acc = J * qdd_fine(:,k) + dJ;
    acc_cart_fine(k) = norm(acc(1:3));
end
plot(t_fine, acc_cart_fine, 'r-', 'LineWidth', 1.5);
title('末端笛卡尔加速度'); ylabel('m/s^2'); xlabel('Time (s)');

%% 8. 动画演示 (使用高精度数据)
figure('Color', 'w');
robot.plot(q_opt_fine(:,1)', 'workspace', [-1.5 1.5 -1.6 1.6 0 2], 'scale', 0.5);
hold on;
h_traj = plot3(nan,nan,nan, 'b-', 'LineWidth', 1.5);
ee_pos = [];
fprintf('播放高精度动画...\n');

% 降采样播放，否则 1400 帧播太久
play_step = max(1, round(N_fine / 200)); 

for i = 1 : play_step : N_fine
    robot.animate(q_opt_fine(:,i)');
    
    T = robot.fkine(q_opt_fine(:,i)');
    if isa(T, 'SE3'), pos = T.t'; else, pos = T(1:3,4)'; end
    ee_pos = [ee_pos; pos];
    % 动画轨迹不需要画那么密，每隔几次更新一下即可
    set(h_traj, 'XData', ee_pos(:,1), 'YData', ee_pos(:,2), 'ZData', ee_pos(:,3));
    
    drawnow limitrate;
end

%% ================== 辅助函数 ==================

% 1. 目标函数：最小化 Jerk
function cost = objective_min_jerk(x, dt, N)
    q = reshape(x, 6, N);
    % 三阶差分近似 Jerk
    % 这里的权重可以调整，比如加上加速度项防止过冲
    [~, ~, qddd] = compute_derivatives(q, dt);
    cost = sum(sum(qddd.^2)) * dt; 
end


function [c, ceq] = constraints_with_vertical(x, dt, robot, mu, tau_max, idx_lift, xy_pick, idx_drop, xy_place)
    % ... (前面的代码保持不变: 还原 q, 计算导数, 晶圆滑移, 力矩约束) ...
    q = reshape(x, 6, []);
    N = size(q, 2);
    
    % 2. 计算导数
    % 确保 gradient 沿时间轴(列)计算
    [qd, qdd, ~] = compute_derivatives(q, dt);

    c_wafer = zeros(N, 1);

    g = 9.81;

    % 3. 动力学力矩计算 (RNE)
    % try
        % 尝试批量计算 (部分版本支持)
        tau = robot.rne(q', qd', qdd')'; % 转置以匹配 [6 x N]
    % catch
    %     % 循环计算 (兼容旧版本)
    %     tau = zeros(6, N);
    %     for i=1:N
    %         tau(:,i) = robot.rne(q(:,i)', qd(:,i)', qdd(:,i)');
    %     end
    % end

    for i = 1:N
        % --- A. 晶圆滑移约束 ---
        J = robot.jacob0(q(:,i));
        J_dot_qd = robot.jacob_dot(q(:,i), qd(:,i)); 

        % 笛卡尔加速度公式: acc = J*qdd + (J_dot*qd)
        x_dd = J * qdd(:,i) + J_dot_qd;

        % 分解水平和垂直加速度
        % 假设基座坐标系 z 轴垂直向上
        a_horiz = norm(x_dd(1:2));
        a_vert  = x_dd(3);

        % 约束：水平惯性力 <= 摩擦力
        % ma_horiz <= mu * m(g + a_vert)  ==> a_horiz <= mu * (g + a_vert)

        effective_gravity = g + a_vert;

        % 防止失重 (如果向下加速度超过 g，晶圆会悬空)
        if effective_gravity < 0
            c_wafer(i) = 1e3; % 给一个巨大的惩罚值
        else
            c_wafer(i) = a_horiz - mu * effective_gravity*0.95;
        end
    end

    % --- B. 力矩约束 ---
    % 将矩阵展开为列向量进行约束比较
    c_torque = [tau(:) - repmat(tau_max, N, 1); 
                -tau(:) - repmat(tau_max, N, 1)];

    % 要求在 idx_lift 和 idx_drop 期间，末端 x, y 与目标值的偏差为 0
    
    c_vertical = []; % 使用不等式约束 |error| < tolerance 往往比等式约束收敛更快
    tol = 0.002;     % 允许 2mm 的偏差 (为了给优化留一点点余地，避免过于刚性)
    
    % 预计算末端位置 (只算需要的点以加速)
    % 1. 提升段检查
    for i = idx_lift
        T = robot.fkine(q(:,i));
        if isa(T, 'SE3'), pos = T.t(1:2); else, pos = T(1:2,4); end
        dist = norm(pos - xy_pick(1:2)');
        c_vertical = [c_vertical; dist - tol]; % dist <= tol
    end
    
    % 2. 下降段检查
    for i = idx_drop
        T = robot.fkine(q(:,i));
        if isa(T, 'SE3'), pos = T.t(1:2); else, pos = T(1:2,4); end
        dist = norm(pos - xy_place(1:2)');
        c_vertical = [c_vertical; dist - tol];
    end

    % 合并所有约束
    c = [c_wafer; c_torque; c_vertical]; % 垂直约束作为不等式加入
    ceq = [];
end

% 3. 导数计算辅助函数
function [qd, qdd, qddd] = compute_derivatives(q, dt)
    % 使用 gradient 进行中心差分
    qd   = gradient(q, dt);     % 沿行方向（时间）差分
    qdd  = gradient(qd, dt);
    qddd = gradient(qdd, dt);
end
%  计算滑移风险 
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

% %% ================= 图1：关节位置对比 (Position) =================
% figure('Name', '1. Joint Positions', 'Color', 'w', 'Position', [100, 100, 1200, 600]);
% sgtitle('关节位置对比 (Joint Positions)', 'FontSize', 14, 'FontWeight', 'bold');
% 
% for i = 1:6
%     subplot(2, 3, i); hold on; grid on; box on;
%     % 初始轨迹：灰色虚线
%     plot(t_vec, q_init_mat(i,:), 'k--', 'LineWidth', 1, 'DisplayName', 'Initial');
%     % 优化轨迹：蓝色实线
%     plot(t_vec, q_opt(i,:),      'b-',  'LineWidth', 1.5, 'DisplayName', 'Optimized');
% 
%     % 绘制关节限位 (如果有的话)
%     yline(robot.qlim(i,1), 'r:', 'LineWidth', 1);
%     yline(robot.qlim(i,2), 'r:', 'LineWidth', 1);
% 
%     xlabel('Time (s)'); ylabel('Rad');
%     title(['Joint ', num2str(i)]);
% 
%     if i == 1; legend('Location', 'best'); end % 只在第1个图显示图例
% end
% 
% 
% %% ================= 图4：关节力矩对比 (Torque) =================
% figure('Name', '4. Joint Torques', 'Color', 'w', 'Position', [250, 250, 1200, 600]);
% sgtitle('关节力矩对比 (Joint Torques)', 'FontSize', 14, 'FontWeight', 'bold');
% 
% % 获取所有关节的最大力矩限制 (假设 tau_limit 是 6x1 向量)
% % 如果之前代码没定义 tau_limit，这里给个默认值防止报错
% if ~exist('tau_limit', 'var'), tau_limit = [100;100;80;50;50;20]; end
% 
% for i = 1:6
%     subplot(2, 3, i); hold on; grid on; box on;
% 
%     % 绘制力矩限制区域
%     yline(tau_limit(i), 'r--', 'LineWidth', 1);
%     yline(-tau_limit(i), 'r--', 'LineWidth', 1);
% 
%     plot(t_vec, tau_init(i,:), 'k--', 'LineWidth', 1, 'DisplayName', 'Initial');
%     plot(t_vec, tau_opt(i,:),  'm-',  'LineWidth', 1.5, 'DisplayName', 'Optimized'); % 品红代表力矩
% 
%     xlabel('Time (s)'); ylabel('Nm');
%     title(['Joint ', num2str(i)]);
% 
%     % 自动调整Y轴范围，确保能看到限制线
%     max_val = max([abs(tau_init(i,:)), abs(tau_opt(i,:)), tau_limit(i)]) * 1.2;
%     ylim([-max_val, max_val]);
% 
%     if i == 1; legend('Initial', 'Optimized', 'Limits'); end
% end
%% 
% figure('Name', 'Optimization Results');
% subplot(3,1,1); 
% plot(t_vec, q_opt'); grid on; title('优化后的关节角度'); ylabel('rad');
% subplot(3,1,2);
% plot(t_vec, qdd_opt'); grid on; title('关节加速度'); ylabel('rad/s^2');
% subplot(3,1,3);
% plot(t_vec, acc_wafer, 'r', 'LineWidth', 1.5); hold on;
% yline(1, 'k--'); 
% grid on; title('晶圆滑移风险系数 ( >1 代表滑移)'); ylabel('Risk Ratio');
% xlabel('Time (s)');

