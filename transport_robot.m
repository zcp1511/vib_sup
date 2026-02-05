load('rbt_transport1_traj.mat');
load('rbt_baseQR.mat');
load('rbt_PA_ID.mat');
numb_link=6;

k_order = 6;         % 5次 B样条
N_ctrl = rbt_transport1_traj.N;   % 【修改】增加到 30 个点，增加柔性，解决不可行问题
P_opt = rbt_transport1_traj.P_opt;
N_actual = 5001;
total_time = 5;
t_dense = linspace(0, total_time, N_actual);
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
q_fine0   = P_opt * Basis;       % 位置 [6 x N_fine]
qd_fine0  = P_opt * Basis_dot;   % 速度
qdd_fine0 = P_opt * Basis_ddot;  % 加速度

%轨迹前后加入一段静止轨迹
ts=0:0.001:0.499;
te=ts+total_time+0.501;
qss=[];qse=[];qdss=[];qdse=[];qddss=[];qddse=[];
for i=1:size(ts,2)
    qss(i,:)=q_fine0(:,1)';
    qse(i,:)=q_fine0(:,end)';
    qdss(i,:)=qd_fine0(:,1)';
    qdse(i,:)=qd_fine0(:,end)';
    qddss(i,:)=qdd_fine0(:,1)';
    qddse(i,:)=qdd_fine0(:,end)';
end
t_all=[ts,t_dense+0.5,te];
q_fine=[qss;q_fine0';qse]';
qd_fine=[qdss;qd_fine0';qdse]';
qdd_fine=[qddss;qdd_fine0';qddse]';
traj_dataq = [t_all', q_fine'];
traj_dataqd = [t_all', qd_fine'];
traj_dataqdd = [t_all', qdd_fine'];

% traj_dataq = [t_dense', q_fine'];
% traj_dataqd = [t_dense', qd_fine'];
% traj_dataqdd = [t_dense', qdd_fine'];

L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');
L(1).qlim = deg2rad([-180, 180]);
L(2).qlim = deg2rad([-90, 150]); 
L(3).qlim = deg2rad([-180, 75]);
L(4).qlim = deg2rad([-400, 400]);
L(5).qlim = deg2rad([-125, 120]);
L(6).qlim = deg2rad([-400, 400]);
robot=SerialLink(L,'name','WaferBot');

E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
PALS=rbt_PA_ID.PALS;
PA_base=rbt_PA_ID.PAOPT;
num_samples=size(t_dense',1);

PA_DF = rbt_PA_ID.PADF; % Delta F
PA_vs = rbt_PA_ID.PAvs;  % vs
PA_full = [PA_base;PA_DF;PA_vs];

% for i=1:num_samples
%    TAU(:,i)=Y_observation(robot, q_fine(:,i)', qd_fine(:,i)', qdd_fine(:,i)')*E1*PA;
% end
% traj_datatau = [t_dense', TAU'];
%% 

rbt=zeros(4,6);
for i=1:numb_link
    rbt(1,i)=robot.links(i).d;
    rbt(2,i)=robot.links(i).a;
    rbt(3,i)=robot.links(i).alpha;
    rbt(4,i)=robot.offset(i);
end

%%
% 绘图对比 (以关节1为例)
q_act=[-out.transport_q.Data(:,1),-out.transport_q.Data(:,2),-out.transport_q.Data(:,3),...
    out.transport_q.Data(:,4),-out.transport_q.Data(:,5),out.transport_q.Data(:,6),];
figure(1); clf;
for i=1:6
    mm=2*i-1;
subplot(6,2,mm);
plot(180/pi*q_fine(i,:)', 'k', 'LineWidth', 1.5); hold on;
plot(180/pi*q_act(:,i), 'b--');
% plot(TAU_pred_Opt_reshaped(:,i), 'r-.')
legend('理论位置', '仿真位置');
title(sprintf('关节%d轨迹跟踪对比', i));
grid on;

subplot(6,2,mm+1);
plot(180/pi*q_fine(i,:)'- 180/pi*q_act(:,i), 'b'); hold on;
% plot(TAU_filt1(:,i) - TAU_pred_Opt_reshaped(:,i), 'r');
legend('位置误差');
title(sprintf('关节%d轨迹误差', i));
grid on;
end
%%


%% 轨迹误差判断--- 前置准备：数据整理 ---
% 假设 q_fine 是理论关节角 [6 x N]，需要转置为 [N x 6] 以适配 RTB
q_ref_matrix = q_fine'; 

% q_act 是你代码中已经整理好的仿真实际关节角 [N x 6]
% 务必确认 q_act 的单位是弧度（rad），RTB默认只接受弧度

%% --- 第一步：计算正运动学 (FK) ---
disp('正在计算正运动学，请稍候...');

% 1. 确保 q_ref_matrix 是 Nx6 格式 (N是时间步数，6是关节数)
% 假设 q_fine 是 [6 x N] (关节 x 时间)，这是常见的 Simulink 格式
if size(q_fine, 1) == 6 && size(q_fine, 2) ~= 6
    q_ref_matrix = q_fine'; 
else
    q_ref_matrix = q_fine;
end

% 2. 预分配内存
N_ref = size(q_ref_matrix, 1);
N_act = size(q_act, 1);
pos_ref = zeros(N_ref, 3);
pos_act = zeros(N_act, 3);

% 3. 循环计算理论轨迹 (确保兼容所有版本)
for k = 1:N_ref
    T = robot.fkine(q_ref_matrix(k,:)); 
    % 强制转换为 4x4 矩阵提取位移，避开对象属性差异
    T_matrix = double(T); 
    pos_ref(k,:) = T_matrix(1:3, 4)'; 
end

% 4. 循环计算实际仿真轨迹
for k = 1:N_act
    T = robot.fkine(q_act(k,:));
    T_matrix = double(T);
    pos_act(k,:) = T_matrix(1:3, 4)';
end
% 计算误差
error_xyz = pos_ref - pos_act; % [dx, dy, dz]
error_norm = sqrt(sum(error_xyz.^2, 2)); % 欧氏距离误差 (总位置误差)

%% --- 第二步：三维空间轨迹对比图 ---
figure(2); clf;
set(gcf, 'Name', '三维空间轨迹对比', 'Color', 'w');

% 绘制理论轨迹
plot3(pos_ref(:,1), pos_ref(:,2), pos_ref(:,3), 'k', 'LineWidth', 1.5); hold on;
% 绘制仿真实际轨迹
plot3(pos_act(:,1)-99*error_xyz(:,1), pos_act(:,2)-99*error_xyz(:,2), pos_act(:,3)-99*error_xyz(:,3), 'b--', 'LineWidth', 1.2);

% 美化绘图
grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
legend('理论末端轨迹', '仿真末端轨迹');
title('机器人末端三维空间轨迹跟踪效果');
view(45, 30); % 设置一个较好的初始视角

% 可选：标出起点和终点
plot3(pos_ref(1,1), pos_ref(1,2), pos_ref(1,3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
plot3(pos_ref(end,1), pos_ref(end,2), pos_ref(end,3), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);

%% --- 第三步：笛卡尔空间误差分析图 ---
figure(3); clf;
set(gcf, 'Name', '笛卡尔空间位置误差', 'Color', 'w');

% 对应的时间轴 (如果没有时间变量，就用采样点索引)
if exist('out', 'var') && isfield(out, 'transport_q')
    t_axis = out.transport_q.Time;
else
    t_axis = 1:length(error_norm);
end

subplot(2,1,1);
plot(t_axis, error_xyz(:,1)*1000, 'r', 'LineWidth', 1); hold on;
plot(t_axis, error_xyz(:,2)*1000, 'g', 'LineWidth', 1);
plot(t_axis, error_xyz(:,3)*1000, 'b', 'LineWidth', 1);
grid on;
legend('X轴误差', 'Y轴误差', 'Z轴误差');
ylabel('分量误差 [mm]');
title('笛卡尔坐标系分量误差');

subplot(2,1,2);
plot(t_axis, error_norm*1000, 'k', 'LineWidth', 1.5);
grid on;
xlabel('时间 [ms]');
ylabel('总误差 [mm]');
title(['末端绝对位置误差 (最大误差: ', sprintf('%.2f', max(error_norm)*1000), ' mm)']);

%% --- 第四步：输出统计信息 ---
fprintf('--- 轨迹跟踪精度统计 ---\n');
fprintf('X轴 RMS误差: %.4f mm\n', rms(error_xyz(:,1))*1000);
fprintf('Y轴 RMS误差: %.4f mm\n', rms(error_xyz(:,2))*1000);
fprintf('Z轴 RMS误差: %.4f mm\n', rms(error_xyz(:,3))*1000);
fprintf('总位置 RMS误差: %.4f mm\n', rms(error_norm)*1000);

%% 1. 数据预处理：预计算末端轨迹 (避免在绘图循环中计算FK)
% q1=q_fine';
% N = size(q1, 1);
% ee_pos = zeros(N, 3);
% 
% % 检查 fkine 返回类型以兼容不同版本 Toolbox
% temp_T = robot.fkine(q1(1,:)); 
% is_SE3 = isa(temp_T, 'SE3'); % 检查是否为 SE3 对象 (RTB 10.x+)
% 
% fprintf('正在预计算末端轨迹...\n');
% for k = 1:N
%     T = robot.fkine(q1(k, :));
%     if is_SE3
%         ee_pos(k, :) = T.t';       % RTB 10.x写法
%     else
%         ee_pos(k, :) = T(1:3, 4)'; % RTB 9.x写法
%     end
% end
% 
% %% 2. 初始化图形环境
% figure('Color', 'w'); % 设置白色背景
% % 先绘制初始位置 (创建机器人图形对象)
% 
% robot.plot(q1(1, :), 'workspace', [-1.6 1.6 -1.6 1.6 -0.3 2.2], ...
%            'scale', 0.5,...   % 调整关节坐标系大小
%             'floorlevel', 0);   % 如果需要地平面
% hold on;
% grid on;
% view(3); % 设置三维视角
% 
% % 初始化轨迹线 (红色实线，初始为空)
% h_traj = plot3(nan, nan, nan, 'r-', 'LineWidth', 1.5);
% 
% % 初始化当前末端点 (蓝色圆点，方便看清当前头在哪里)
% h_point = plot3(nan, nan, nan, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 6);
% 
% title('Robot Motion Optimization');
% xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
% 
% % 3. 高效动画循环
% fprintf('开始动画演示...\n');
% 
% % 很多Toolbox版本plot后会自动hold off，这里强制hold on确保轨迹不消失
% hold on; 
% 
% for k = 1:50:N  % 技巧：每隔 5 帧画一次，极大提升视觉速度，看起来更流畅
% 
%     % A. 更新机器人姿态 (核心优化：animate)
%     robot.animate(q1(k, :));
% 
%     % B. 更新轨迹线数据 (利用 set 修改属性比 plot 快)
%     set(h_traj, 'XData', ee_pos(1:k, 1), ...
%                 'YData', ee_pos(1:k, 2), ...
%                 'ZData', ee_pos(1:k, 3));
% 
%     % C. 更新当前末端点
%     set(h_point, 'XData', ee_pos(k, 1), ...
%                  'YData', ee_pos(k, 2), ...
%                  'ZData', ee_pos(k, 3));
% 
%     % D. 刷新绘图
%     % limitrate: 限制刷新率不超过屏幕刷新率(通常60Hz)，防止计算过快导致卡顿
%     drawnow limitrate; 
% 
%     % 如果觉得太快看不清，可以保留微小的延时，否则由于 limitrate 可能会瞬间播完
%     % pause(0.001); 
% end
% 
% fprintf('动画结束。\n');

%% 1. 环境准备 
% % 假设你的 RTB 机器人对象名为 robot_rtb
% num_links = robot.n;
% robot_rst = rigidBodyTree('DataFormat', 'row'); % 设置数据格式为行向量，方便匹配轨迹数据
% 
% last_body_name = robot_rst.BaseName;
% 
% for i = 1:num_links
%     % 1. 获取 RTB Link 的参数
%     L = robot.links(i);
% 
%     % 2. 创建 RST Body 和 Joint
%     body = rigidBody(['link' num2str(i)]);
%     % 关键点：如果是 MDH 参数，必须在这里指定 'Modified'
%     jnt = rigidBodyJoint(['joint' num2str(i)], 'revolute');
% 
%     % 3. 填入 DH 参数 [a alpha d theta]
%     % 注意：RST 的 setFixedTransform 接受的是标准的 [a alpha d theta] 向量
%     setFixedTransform(jnt, [L.a, L.alpha, L.d, L.offset], 'mdh');
% 
%     % 4. 注入动力学参数（如果你之前辨识出了 P_A）
%     body.Mass = L.m;
%     body.CenterOfMass = L.r;
%     % 将惯量 1x6 [Ixx Iyy Izz Ixy Iyz Ixz] 转换为 RST 格式
%     body.Inertia = [L.I(1,1) L.I(2,2) L.I(3,3) L.I(1,2) L.I(2,3) L.I(1,3)];
% 
%     % 5. 组装
%     body.Joint = jnt;
%     addBody(robot_rst, body, last_body_name);
%     last_body_name = body.Name;
% end
% %% 注意：RST 的 show 函数默认在当前坐标系绘图
% fig = figure('Color', 'w');
% ax = axes(fig);
% hold(ax, 'on');
% grid(ax, 'on');
% view(3);
% 
% % 设置坐标轴范围
% axis(ax, [-1.6 1.6 -1.6 1.6 -0.3 2.2]);
% 
% % 初始化轨迹线和当前点 (保持不变)
% h_traj = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 1.5);
% h_point = plot3(ax, nan, nan, nan, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 6);
% 
% title('IRB 4600 Motion Optimization (RST)');
% xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
% 
% %% 2. 初始姿态绘制
% % 'PreservePlot', false 是关键，它能防止每一帧都创建新对象，从而提升性能
% show(robot_rst, q1(1, :), 'Parent', ax, 'PreservePlot', false, 'Frames', 'off');
% 
% %% 3. 高效动画循环
% fprintf('开始 RST 动画演示...\n');
% 
% for k = 1:10:N
%     % A. 更新机器人姿态
%     % 在 RST 中，show 函数配合 'PreservePlot', false 会自动更新现有模型
%     show(robot_rst, q1(k, :), 'Parent', ax, 'PreservePlot', false, 'Frames', 'off');
% 
%     % B. 更新轨迹线数据
%     set(h_traj, 'XData', ee_pos(1:k, 1), ...
%                 'YData', ee_pos(1:k, 2), ...
%                 'ZData', ee_pos(1:k, 3));
% 
%     % C. 更新当前末端点
%     set(h_point, 'XData', ee_pos(k, 1), ...
%                  'YData', ee_pos(k, 2), ...
%                  'ZData', ee_pos(k, 3));
% 
%     % D. 刷新绘图
%     drawnow limitrate;
% end
% fprintf('动画结束。\n');
%%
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
