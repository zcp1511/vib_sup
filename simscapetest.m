% clear,clc,close all;
L(1)=Link('d',0.00,'a',0.00,'alpha', 0 ,'offset',0  ,'modified');
L(2)=Link('d',0.00,'a',0.175,'alpha', -pi/2  ,'offset',-pi/2   ,'modified');
L(3)=Link('d',0.00,'a',0.9,'alpha', 0 ,'offset',0 ,'modified');
L(4)=Link('d',0.96,'a',0.175,'alpha', -pi/2 ,'offset',0    ,'modified');
L(5)=Link('d',0.00,'a',0.00,'alpha', pi/2,'offset',-pi    ,'modified');
L(6)=Link('d',0.135,'a',0.00,'alpha', pi/2    ,'offset',0   ,'modified');
robot1 = SerialLink(L, 'name', 'IRB4600');

% 同步每个连杆的动力学参数
for i = 1:6
    % 1. 获取 Simscape 模块路径（根据你 URDF 导出的名字修改）
    solidPath = ['IRB4600_60_205m/Link' num2str(i) '/Inertia' ];
    
% 2. 读取 Simscape 中的参数
    m_val = str2num(get_param(solidPath, 'Mass'));
    r_val = str2num(get_param(solidPath, 'CenterOfMass'));
    
    % 读取主惯矩 [Ixx Iyy Izz]
    moments = str2num(get_param(solidPath, 'MomentsOfInertia'));
    % 读取惯性积 [Ixy Ixz Iyz]
    products = str2num(get_param(solidPath, 'ProductsOfInertia'));
    
    % 3. 重构为 RTB 需要的 3x3 惯性张量矩阵
    % Simscape 的惯性积定义通常与标准力学矩阵对应关系如下：
    I_val = [ moments(1), -products(1), -products(2);
             -products(1),  moments(2), -products(3);
             -products(2), -products(3),  moments(3)];
    
    % 4. 赋值给 RTB 对象
    robot1.links(i).m = m_val;
    robot1.links(i).r = r_val;
    robot1.links(i).I = I_val; % RTB 的 .I 属性可以直接接收 3x3 矩阵 
end

% 关键：同步重力加速度
gravity_val = [0 0 9.81]; % 根据你 Mechanism Config 里的设置
robot1.gravity = gravity_val;