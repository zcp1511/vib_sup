
% 1. 转换
my_robot = urdfread1('IRB4600_60_205m.urdf');

% 2. 检查生成的动力学参数
my_robot.dyn


function robot_rtb = urdfread1(urdf_filename)
% URDF_TO_SERIALLINK 将 URDF 文件转换为 RTB SerialLink 对象
% 注意：DH 参数通常无法从 URDF 完美反推，本脚本采用 IRB4600 标准 MDH 骨架，
% 仅从 URDF 中提取动力学参数 (Mass, CoM, Inertia)。

    %% 1. 使用官方工具导入 URDF (作为解析器)
    % 这一步利用 RST 的强大解析能力，避免手写 XML 解析
    try
        robot_rst = importrobot(urdf_filename);
        robot_rst.DataFormat = 'row';
        fprintf('成功加载 URDF: %s\n', urdf_filename);
    catch ME
        error('无法加载 URDF 文件，请检查路径或安装 Robotics System Toolbox。\n错误信息: %s', ME.message);
    end

    %% 2. 定义 IRB 4600 的标准 MDH 骨架 (这是 SerialLink 的基础)
    % 既然你是 IRB 4600，我们直接建立准确的运动学骨架。
    % 如果你的 URDF 尺寸不同，请修改这里的 d 和 a 参数。
    % [theta, d, a, alpha]
    
    % IRB 4600-60/2.05 (根据 ABB 手册标准参数)
    % 注意：你需要确认你的 URDF 里的 link 长度是否与此一致，否则 CoM 位置会有偏差
L(1)=Link('d',0.495,'a',0.000,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');

    %% 3. 自动匹配并注入动力学参数
    % URDF 中的 Body 名称通常是 'link_1', 'link_2' 等
    % 我们需要遍历 RST 的 Body，找到对应的参数并转换单位/坐标系
    
    % 获取 RST 中按父子关系排序的 Body 名称列表
    bodyNames = robot_rst.BodyNames; 
    % 假设 URDF 中的连杆顺序是从 Base 到 Tool 依次排列的
    % 剔除 base_link (因为它通常是固定的，没有对应关节)
    
    % 注意：这里需要根据你的 URDF 实际命名进行匹配
    % 这是一个常见的映射循环
    link_index = 1;
    
    fprintf('\n开始提取动力学参数...\n');
    fprintf('%-10s %-10s %-20s\n', 'RTB Link', 'URDF Body', 'Mass (kg)');
    fprintf('------------------------------------------------\n');

    for i = 1:numel(bodyNames)
        bodyName = bodyNames{i};
        body = getBody(robot_rst, bodyName);
        
        % 跳过质量极小或无惯量的 dummy link (通常是 base 或 tool 坐标系)
        if body.Mass < 0.001
            continue;
        end
        
        if link_index > 6
            break; 
        end
        
        % --- A. 提取质量 ---
        L(link_index).m = body.Mass;
        
        % --- B. 提取质心 (Center of Mass) ---
        % URDF 的 CoM 通常是相对于 Link 自身坐标系的
        % RTB 的 r 也是相对于 Link 坐标系的
        % *前提假设*：URDF 的 Link 坐标系与 MDH 定义的坐标系方向一致
        % 如果你的坐标系反向 (如你之前提到的)，这里需要乘以旋转矩阵 R
        L(link_index).r = body.CenterOfMass; 
        
        % --- C. 提取惯性张量 (Inertia) ---
        % RST 格式: [Ixx Iyy Izz Iyz Ixz Ixy] (注意最后三项的顺序)
        % RTB 格式: [Ixx Iyy Izz Ixy Iyz Ixz] (通常习惯) 或 3x3 矩阵
        
        rst_I = body.Inertia;
        % 构建 3x3 惯量矩阵 (标准对称矩阵)
        I_mat = [rst_I(1), rst_I(6), rst_I(5); ...  % Ixx, Ixy, Ixz
                 rst_I(6), rst_I(2), rst_I(4); ...  % Ixy, Iyy, Iyz
                 rst_I(5), rst_I(4), rst_I(3)];     % Ixz, Iyz, Izz
        
        L(link_index).I = I_mat;
        
        % 设置关节限制 (可选，从 RST 获取)
        % L(link_index).qlim = ... 
        
        fprintf('Link %d     %-10s %-10.4f\n', link_index, bodyName, body.Mass);
        
        link_index = link_index + 1;
    end
    
    %% 4. 生成 SerialLink 对象
    robot_rtb = SerialLink(L, 'name', 'IRB4600_From_URDF');
    
    % 设置重力方向 (RTB 默认可能是 Z 轴向下或向上，视版本而定)
    robot_rtb.gravity = [0; 0; 9.81]; 
    
    fprintf('\n转换完成！已生成 SerialLink 对象。\n');
end