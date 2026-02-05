% %% % 获取末端执行器在所有时刻的位置
% N = size(q,1);
% ee_pos = zeros(N, 3);  % 存储末端位置 (x, y, z)
% 
% % 预计算末端位置
% ee_pos = zeros(N, 3);
% for k = 1:N
%     T_se3 = fkine(robot, q(k, :));
%     T_mat = T_se3.T;
%     ee_pos(k, :) = T_mat(1:3, 4)';  % 兼容所有版本
% end
% 
% % 创建图形
% figure;
% hold on;
% grid on;
% axis equal;
% xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
% title('Robot Motion with End-Effector Trajectory');
% 
% % 绘制初始机器人（获取图形句柄）
% plot(robot, q);  % 旧版返回 hggroup 句柄
% 
% %% 
% % 初始化轨迹线（空）
% h_traj = plot3(nan, nan, nan, 'r-', 'LineWidth', 2);
% xlim([-1.5 1.5]); ylim([-1.5 1.5]); zlim([0 2]);
% % 动画循环
% for k = 1:N
%     % 更新轨迹线
%     set(h_traj, 'XData', ee_pos(1:k, 1), ...
%                 'YData', ee_pos(1:k, 2), ...
%                 'ZData', ee_pos(1:k, 3));
% 
%     drawnow;
%     pause(0.01);
% end
% 
% hold off;
% %% figure;
% % 创建图形窗口
% figure;
% plot(robot, q);  % 初始位姿
% grid on;
% axis equal;
% % 设置坐标轴范围（可选，避免跳动）
% xlim([-1.5 1.5]); ylim([-1.5 1.5]); zlim([0 2]);
% 
% % 动画循环
% % 动画循环
% for k = 1:size(q, 1)
%     plot(robot, q(k,:)');   % 每次重绘
%     drawnow;                % 立即刷新（可选，但推荐）
%     pause(0.01);
% end
%% 1. 数据预处理：预计算末端轨迹 (避免在绘图循环中计算FK)
N = size(q, 1);
ee_pos = zeros(N, 3);

% 检查 fkine 返回类型以兼容不同版本 Toolbox
temp_T = robot.fkine(q(1,:)); 
is_SE3 = isa(temp_T, 'SE3'); % 检查是否为 SE3 对象 (RTB 10.x+)

fprintf('正在预计算末端轨迹...\n');
for k = 1:N
    T = robot.fkine(q(k, :));
    if is_SE3
        ee_pos(k, :) = T.t';       % RTB 10.x写法
    else
        ee_pos(k, :) = T(1:3, 4)'; % RTB 9.x写法
    end
end

%% 2. 初始化图形环境
figure('Color', 'w'); % 设置白色背景
% 先绘制初始位置 (创建机器人图形对象)
robot.plot(q(1, :), 'workspace', [-1.6 1.6 -1.6 1.6 -0.3 2.2], ...
           'scale', 0.5, ...   % 调整关节坐标系大小
           'floorlevel', 0);   % 如果需要地平面
hold on;
grid on;
view(3); % 设置三维视角

% 初始化轨迹线 (红色实线，初始为空)
h_traj = plot3(nan, nan, nan, 'r-', 'LineWidth', 1.5);

% 初始化当前末端点 (蓝色圆点，方便看清当前头在哪里)
h_point = plot3(nan, nan, nan, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 6);

title('Robot Motion Optimization');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');

%% 3. 高效动画循环
fprintf('开始动画演示...\n');

% 很多Toolbox版本plot后会自动hold off，这里强制hold on确保轨迹不消失
hold on; 

for k = 1:5:N  % 技巧：每隔 5 帧画一次，极大提升视觉速度，看起来更流畅
    
    % A. 更新机器人姿态 (核心优化：animate)
    robot.animate(q(k, :));
    
    % B. 更新轨迹线数据 (利用 set 修改属性比 plot 快)
    set(h_traj, 'XData', ee_pos(1:k, 1), ...
                'YData', ee_pos(1:k, 2), ...
                'ZData', ee_pos(1:k, 3));
            
    % C. 更新当前末端点
    set(h_point, 'XData', ee_pos(k, 1), ...
                 'YData', ee_pos(k, 2), ...
                 'ZData', ee_pos(k, 3));
    
    % D. 刷新绘图
    % limitrate: 限制刷新率不超过屏幕刷新率(通常60Hz)，防止计算过快导致卡顿
    drawnow limitrate; 
    
    % 如果觉得太快看不清，可以保留微小的延时，否则由于 limitrate 可能会瞬间播完
    % pause(0.001); 
end

fprintf('动画结束。\n');