%% 逆动力学求解 theta, theta_d, theta_dd 均为行向量
function tau = NewtonEuler_MDH(robot,theta, theta_d, theta_dd,v0d)
if(~exist('v0d','var'))
    v0d = [0; 0; 9.81];  % 重力加速度项，如果未出现该变量，则对其进行赋值
end
%% 初始化
% DH参数
a=robot.a;
d=robot.d;
alpha=robot.alpha;
offset=robot.offset;
theta=theta+offset;
% 初始条件
w0 = [0; 0; 0]; v0 = [0; 0; 0]; w0d = [0; 0; 0];  %基座运动初始条件
fe = [0; 0; 0]; ne = [0; 0; 0];  % 末端受力
% 轴向向量
z = [0; 0; 1];
% 各连杆质量
for i = 1:robot.n
    m(i) = robot.links(1,i).m;
end
% 惯性张量
for i = 1:robot.n
    I(:,:,i) = robot.links(1,i).I;
end
% 旋转矩阵,各关节p
for i = 1:robot.n
    T = T_para_mdh(theta(i),d(i),a(i),alpha(i));
    p(:,i) = T(1: 3, 4);
    R  = T(1:3, 1:3);
    RF(:,:,i) = R;
    RI(:,:,i) = R';
end
R = [1 0 0; 0 1 0; 0 0 1]; 
RF(:,:,robot.n+1) = R;
RI(:,:,robot.n+1) = R';
p(:,robot.n+1) = [0, 0, 0]';

% 各link质心pc的距离
for i = 1:robot.n
    pc(:,i) = robot.links(1,i).r';
end

%% Outward iterations: i: 0->n-1
% 连杆1到连杆n向外迭代
for i = 1:robot.n
    if i == 1
        w(:,i) = RI(:,:,i)*w0 + theta_d(1)*z;
        wd(:,i) = RI(:,:,i)*w0d + cross( RI(:,:,i)*w0, z*theta_d(1)) + theta_dd(1)*z;
        vd(:,i) = RI(:,:,i)*( cross( w0d,p(:,i) )  + cross( w0, cross(w0,p(:,i)))+v0d );
        vcd(:,i) = cross( wd(:,i),pc(:,i) ) + cross(w(:,i), cross(w(:,i),pc(:,i))) +  vd(:,i);
        F(:,i) = m(i)* vcd(:,i);
        N(:,i) = I(:,:,i)*wd(:,i) + cross(w(:,i), I(:,:,i)*w(:,i));
    else
        w(:,i) = RI(:,:,i)*w(:,i-1) + theta_d(i)*z;
        wd(:,i) = RI(:,:,i)*wd(:,i-1) + cross( RI(:,:,i)*w(:,i-1), z*theta_d(i)) + theta_dd(i)*z;
        vd(:,i) = RI(:,:,i)*( cross( wd(:,i-1),p(:,i) )  + cross( w(:,i-1), cross(w(:,i-1),p(:,i)))+vd(:,i-1) );
        vcd(:,i) = cross( wd(:,i),pc(:,i) ) + cross( w(:,i), cross(w(:,i),pc(:,i)) ) +  vd(:,i);
        F(:,i) = m(i)* vcd(:,i);
        N(:,i) = I(:,:,i)*wd(:,i) + cross(w(:,i), I(:,:,i)*w(:,i));
    end
end
%% Inward iterations: i: n->1
% 连杆n到连杆1向内迭代
for i = robot.n:-1:1
    if i == robot.n
         f(:,i) = RF(:,:,i+1)*fe + F(:,i);
         n(:,i) = N(:,i) + RF(:,:,i+1)*ne + cross( pc(:,i)  ,F(:,i) ) + cross(p(:,i+1), RF(:,:,i+1)*fe);
         tau(i) =  n(:,i)'*z;
    else
         f(:,i) = RF(:,:,i+1)*f(:,i+1) + F(:,i);
         n(:,i) = N(:,i) + RF(:,:,i+1)*n(:,i+1) + cross( pc(:,i)  ,F(:,i) ) + cross(p(:,i+1), RF(:,:,i+1)*f(:,i+1));
         tau(i) =  n(:,i)'*z;
    end
end

end
