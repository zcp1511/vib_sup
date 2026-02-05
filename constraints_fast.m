function [c_ineq, ceq] = constraints_fast(opt_vars, robot)
    N = robot.n;
    % --- 这里的 Total_Time 要和你主程序一致 ---
    Total_Time = 15;       
    w = (2 * pi) / Total_Time; 
    num_harmonics = 5; % 建议使用 10 阶
    
    % 1. 解析变量
    ab = reshape(opt_vars, [11, N]);
    a_coeffs = ab(1:5, :);
    b_coeffs = ab(6:10, :);
    c_coeffs = ab(11, :);
    
    %% --- 等式约束 (起点位置固定, 速度/加速度为0) ---
    q_home = zeros(1, N); 
    k = (1:num_harmonics)';
    kw = k * w;
    
    q_t0 = zeros(1, N);
    qd_t0 = zeros(1, N);
    qdd_t0 = zeros(1, N);
    
    for i = 1:N
        q_t0(i)   = c_coeffs(i) - sum(b_coeffs(:, i) ./ kw);
        qd_t0(i)  = sum(a_coeffs(:, i));
        qdd_t0(i) = sum(b_coeffs(:, i) .* kw);
    end
    ceq = [(q_t0 - q_home)'; qd_t0'; qdd_t0'];
    
    %% --- 不等式约束 ---
    t_samples = linspace(0, Total_Time, 76)'; % 50个点
    num_points = length(t_samples);
    
    % 生成轨迹
    q_traj = zeros(num_points, N);
    for i = 1:N
         [q_traj(:,i), ~, ~] = fourier_series_traj(t_samples, c_coeffs(i), a_coeffs(:,i), b_coeffs(:,i), w, num_harmonics);
    end
    
    % 1. 关节限位约束
    q_min_vec = robot.qlim(:, 1)';
    q_max_vec = robot.qlim(:, 2)';
    viol_upper = max(q_traj - q_max_vec, [], 1);
    viol_lower = max(q_min_vec - q_traj, [], 1);
    
    % 2. 几何空间约束 (球面 + 地板)
    % --- 参数定义 ---
    Sphere_Center = [0, 0, 0]; % 球心
    Sphere_Radius = 0.60;          % 球半径 (禁区)
    Z_floor_min   = 0.00;          % 最低高度限制
    R_work_max    = 1.90;          % 最大臂展 (防止奇异)

    c_geo_vec = zeros(num_points * 3, 1); % 预分配空间
    idx = 1;
    
    for k = 1:num_points
        % 正运动学
        T = robot.fkine(q_traj(k, :));
        if isa(T, 'SE3'), p = T.t; else, p = T(1:3, 4); end
        p = p(:)'; % [x, y, z]
        
        x = p(1); y = p(2); z = p(3);
        
        % --- A. 球面避障约束 ---
        % 计算点到球心的欧氏距离
        dist_sq = (x - Sphere_Center(1))^2 + ...
                  (y - Sphere_Center(2))^2 + ...
                  (z - Sphere_Center(3))^2;
        dist = sqrt(dist_sq);
        
        % 约束逻辑: dist 必须大于 Radius
        % Radius - dist <= 0
        c_sphere = Sphere_Radius - dist;
        
        % --- B. 高度约束 ---
        % z >= 0.4 => 0.4 - z <= 0
        c_floor = Z_floor_min - z;
        
        % --- C. 最大臂展约束 (可选) ---
        r_origin = sqrt(x^2 + y^2 + z^2);
        c_reach = r_origin - R_work_max;
        
        % 存入约束向量
        c_geo_vec(idx)   = c_sphere;
        c_geo_vec(idx+1) = c_floor;
        c_geo_vec(idx+2) = c_reach;
        idx = idx + 3;
    end
    
    % 合并不等式
    c_ineq = [
        max(viol_upper)'; 
        max(viol_lower)'; 
        c_geo_vec  % 这里不取 max，而是保留所有点的约束，这会让 fmincon 梯度更准
    ];
end