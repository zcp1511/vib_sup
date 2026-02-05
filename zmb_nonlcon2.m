function [c_ineq, ceq] = zmb_nonlcon2(opt_vars, robot)

    N = robot.n;

    %% 1. 快速轨迹生成
    ab = reshape(opt_vars, [11, N]);
    t = (0:0.5:10)'; % 保持与目标函数一致的时间步长
    w = 0.1 * 2 * pi;

    % 仅生成位置 q，约束通常不需要速度和加速度
    q = zeros(length(t), N);
    for i = 1:N
        [q(:,i), ~, ~] = fourier_series_traj(t, ab(11,i), ab(1:5,i), ab(6:10,i), w, 5);
    end

    %% 2. 关节限位 (完全向量化，无需循环)
    q_min = robot.qlim(:, 1)'; % 转为行向量 (1 x N)
    q_max = robot.qlim(:, 2)';

    % 计算最大违背量即可，fmincon 只需要知道是否 > 0
    % 这种写法比 cat 大量数组要快
    violation_max = q - q_max;      % > 0 违规
    violation_min = q_min - q;      % > 0 违规

    % 将矩阵展平为向量
    c_limits = [max(violation_max, [], 1)'; max(violation_min, [], 1)'];

    %% 3. 正运动学相关约束 (最耗时，需批量处理)
    % 预分配
    z_min = 0.1;
    d_min = 0.15;
    num_points = size(q, 1);

    c_height = zeros(num_points, 1);
    c_collision = []; % 碰撞约束较难预分配大小，暂且动态

    % Robotics Toolbox 的 fkine 通常支持传入 (N x q) 矩阵
    % 如果你的版本支持 T = robot.fkine(q)，请直接使用，那将快 100 倍。
    % 如果不支持，我们优化循环：

    % 获取连杆对象引用，避免重复寻址
    Links = robot.links;

    for k = 1:num_points
        % 计算当前时刻的所有变换矩阵
        % 这是一个 4x4xN 的矩阵或者结构体数组
        % 使用 SerialLink.fkine 获取末端
        T_ee = robot.fkine(q(k,:)); 

        % --- 高度约束 ---
        % 获取 Z 高度 (兼容 SE3 对象或 4x4 矩阵)
        if isa(T_ee, 'SE3')
            z_ee = T_ee.t(3);
        else
            z_ee = T_ee(3, 4);
        end
        c_height(k) = z_min - z_ee;

        % --- 自碰撞约束 (仅当需要非常严格时才跑这个，非常慢) ---
        % 为了速度，建议：只检查关键点，或者每隔几个时间点检查一次
        % 下面是优化过的逻辑：

        % 快速获取所有关节位置 (不再调用 fkine 多次)
        % 许多版本的 toolbox fkine 可以返回中间 link 的位置，
        % 如果不行，手动通过 trchain 计算会更快，但这里为了兼容性：
        link_pos = zeros(3, N);
        T_current = eye(4); 
        if isempty(robot.base) == 0
            T_current = double(robot.base);
        end

        for j = 1:N
            % 递归计算，比独立调用 fkine 快
            T_current = T_current * double(Links(j).A(q(k,j)));
            link_pos(:, j) = T_current(1:3, 4);
        end

        % 向量化距离计算
        % 只计算 j > i+1 的情况
        dist_sq_vec = [];
        for i = 1:N-2
            % 提取需要对比的后续连杆 (i+2 到 N)
            others = link_pos(:, i+2:end);
            current = link_pos(:, i);
            % 批量计算距离
            diffs = others - current;
            dists = sqrt(sum(diffs.^2, 1));
            dist_sq_vec = [dist_sq_vec, dists];
        end

        % d_min - dist <= 0
        c_collision = [c_collision; (d_min - dist_sq_vec(:))];
    end

    %% 4. 整合所有约束
    % 聚合约束，减少 fmincon 处理的变量数有助于梯度计算
    % 这里我们保留所有点以获得平滑梯度，但如果太慢，可以只取 max
    c_ineq = [c_limits; c_height; c_collision];
    ceq = [];
end
