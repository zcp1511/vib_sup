function out = condition_function2(opt_vars, robot, E1)
    % 输入: 
    %   opt_vars: 优化变量向量
    %   robot: 机器人对象
    %   E1: 最小参数集置换矩阵 (Pre-calculated)
    
    %% 1. 变量解析 (向量化)
    % 假设 robot.n = 6
    N = robot.n;
    % 利用 reshape 避免多次索引
    ab = reshape(opt_vars, [11, N]);
    
    %% 2. 轨迹生成 (一次性生成矩阵)
    % 时间点设置 (保持你原有的稀疏采样以保证速度)
    t_vec = (0:0.5:10)'; 
    num_t = length(t_vec);
    w = 0.1 * 2 * pi;
    
    % 预分配 q, qd, qdd (num_t x N)
    % 假设 fourier_series_traj 支持向量化 t 输入 (大多数实现都支持)
    q = zeros(num_t, N);
    qd = zeros(num_t, N);
    qdd = zeros(num_t, N);
    
    for j = 1:N
        [q(:,j), qd(:,j), qdd(:,j)] = ...
            fourier_series_traj(t_vec, ab(11,j), ab(1:5,j), ab(6:10,j), w, 5);
    end
    
    %% 3. 构建观测矩阵 (这是最耗时的部分)
    dof = N;
    num_base = size(E1, 2);
    
    % 预分配大矩阵，避免动态扩展
    HG = zeros(num_t * dof, num_base);
    
    % 循环必然存在(除非重写底层的Y_observation)，但我们要让循环体内最轻量化
    for i = 1:num_t
        % 假设 Y_observation 返回 (dof x num_params)
        % 直接乘 E1 减少存储量
        Y_step = Y_observation(robot, q(i,:), qd(i,:), qdd(i,:));
        
        % 索引计算 (比 row = row + dof 快微乎其微，但更清晰)
        idx_start = (i-1)*dof + 1;
        idx_end   = i*dof;
        HG(idx_start:idx_end, :) = Y_step * E1;
    end
    
    %% 4. 条件数计算 (速度与精度的权衡)
    % 方法 A: 标准 SVD (最稳健，但稍慢)
    [~, S, ~] = svd(HG, 'econ');
    s_vals = diag(S);
    out = max(s_vals) / (min(s_vals) + eps);
    
    % 方法 B: 推荐用于优化迭代过程 (速度极快)
    % 使用 QR 分解估计条件数，通常比 SVD 快 2-3 倍
    % R = qr(HG, 0); % 经济型 QR 分解
    % diag_R = abs(diag(R));
    % % 这种近似通常对优化足够有效
    % out = max(diag_R) / (min(diag_R) + eps); 
end