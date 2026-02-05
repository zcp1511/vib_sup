function out = condition_function_fast(opt_vars, robot, E1)
     %% 1. 变量解析 (向量化)
    % 假设 robot.n = 6
    N = robot.n;
    Total_Time = 15;
    % 利用 reshape 避免多次索引
    ab = reshape(opt_vars, [11, N]);
    
    %% 2. 轨迹生成 (一次性生成矩阵)
    % 时间点设置 (保持你原有的稀疏采样以保证速度)
    t_vec = (0:0.5:Total_Time)'; 
    num_t = length(t_vec);
    w = (2 * pi) / Total_Time;
    
    % 预分配 q, qd, qdd (num_t x N)
    % 假设 fourier_series_traj 支持向量化 t 输入 (大多数实现都支持)
    q = zeros(num_t, N);
    qd = zeros(num_t, N);
    qdd = zeros(num_t, N);
    
    for j = 1:N
        [q(:,j), qd(:,j), qdd(:,j)] = ...
            fourier_series_traj(t_vec, ab(11,j), ab(1:5,j), ab(6:10,j), w, 5);
    end
    
    % 采样点可以适当比约束检查更密一些，例如 51 个点
    % t_vec = linspace(0, Total_Time, 101)'; 
    
%% 3. 构建观测矩阵 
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
    
    % 优化建议：使用 cond 而不是 svd，或者手动 svd 但不做输出
    % 使用 'econ' 是对的
    [~, S, ~] = svd(HG, 'econ');
    s = diag(S);
    
    % 加上一个很小的正则项，防止除零
    out = max(s) / (min(s) + 1e-9);
    
    % 【重要技巧】：如果是辨识，你可能更想最大化最小奇异值，
    % 而不仅仅是条件数。有时候 condition number 小，但所有奇异值都很小(激励不足)。
    % 备选目标函数： out = -min(s); 
    % 但目前先按你的条件数写。
end