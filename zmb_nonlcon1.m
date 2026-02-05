function [c_ineq, ceq] = zmb_nonlcon1(opt_vars)
% 非线性约束函数：确保轨迹物理可行
%
% 输入: opt_vars = [a1..a5; b1..b5; c]^T for N joints (11*N x 1)
% 输出: 
%   c_ineq <= 0 : 不等式约束
%   ceq = 0     : 等式约束（此处为空）

    % === 从 base workspace 获取必要变量 ===
    robot = evalin('base', 'robot');  % 机器人模型
    N = robot.n;                      % 实际关节数（不要硬编码为6！）
    
    % === 参数解析 ===
    ab = reshape(opt_vars, [11, N]);
    a = ab(1:5, :);   % 5 x N
    b = ab(6:10, :);  % 5 x N
    c_const = ab(11, :); % 1 x N，重命名为 c_const 避免冲突

    % === 轨迹生成（降低分辨率加速）===
    t = 0:0.5:10;  % 时间向量
    w = 0.1 * 2 * pi;
    
    q = zeros(length(t), N);
    for i = 1:N
        [q(:,i), ~, ~] = fourier_series_traj(t, c_const(i), a(:,i), b(:,i), w, 5);
    end

    % === 初始化不等式约束向量 ===
    c_ineq = [];

    % === 1. 关节限位约束（使用 robot.qlim）===
    q_min = robot.qlim(:, 1);
    q_max = robot.qlim(:, 2);
    
    for i = 1:N
        c_ineq = [c_ineq; ...
            max(q(:,i) - q_max(i)); ...   % q <= q_max → q - q_max <= 0
            max(q_min(i) - q(:,i))];      % q >= q_min → q_min - q <= 0
    end

    % === 2. 末端执行器 z 坐标约束（z >= z_min）===
    z_min = 0.1;  % 最小允许高度（米）
    for k = 1:size(q, 1)
        T = fkine(robot, q(k, :)');
        z_ee = T.t(3);  % 末端 z 坐标
        % z_ee = T(4,3);
        c_ineq = [c_ineq; z_min - z_ee];  % z >= z_min → z_min - z <= 0
    end

    % === 3. 连杆干涉避免（简化：最小距离 > d_min）===
    d_min = 0.15;  % 安全距离（米）
    for k = 1:size(q, 1)
        % 获取所有连杆坐标系原点位置 (3 x N)
        link_pos = zeros(3, N);
        for i = 1:N
            T_link = fkine(robot, q(k, :)', robot.links(i).name);
            link_pos(:, i) = T_link.t;
        end
        
        % 检查非相邻连杆对（相邻连杆允许靠近）
        for i = 1:N-2
            for j = i+2:N  % 跳过相邻连杆（i 和 i+1）
                dist = norm(link_pos(:,i) - link_pos(:,j));
                c_ineq = [c_ineq; d_min - dist];  % dist >= d_min → d_min - dist <= 0
            end
        end
    end

    % === 等式约束（无）===
    ceq = [];
end