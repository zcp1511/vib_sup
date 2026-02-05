function [HG] = Y_observation(robot,theta,theta_d,theta_dd,v00d,kk)
% if(~exist('v00d','var'))
%     v00d = [0; 0; 9.80665];  % 重力加速度项，如果未出现该变量，则对其进行赋值
% end
if nargin < 4 || isempty(v00d)
    v00d = [0; 0; 9.80665];  % 重力加速度项，如果未出现该变量，则对其进行赋值
end
if(~exist('kk','var'))
    kk = 100;  % 重力加速度项，如果未出现该变量，则对其进行赋值
end
% 计算观测矩阵，观测矩阵仅与机器人状态相关
%***********************力矩线性表达式：TAU = HG * P **********************%
%----------------------------机器人参数--------------------------------%
number_links=robot.n;
th=zeros(1,number_links);
d=zeros(1,number_links);
a=zeros(1,number_links);
alp=zeros(1,number_links);
for i=1:number_links
    d(i)=robot.links(i).d;
    a(i)=robot.links(i).a;
    alp(i)=robot.links(i).alpha;
end
offset=robot.offset;
theta=theta+offset;
%------------------------求解观测矩阵所需参数------------------------------%

%----------------------------各齐次矩阵-----------------------------------%
T=cell(number_links,1);
for i=1:number_links
    T{i}=T_para_mdh(theta(i),d(i),a(i),alp(i));
end
%----------------------------各关节位置p-----------------------------------%
p=cell(number_links+1,1);
for i=1:number_links
    p{i}=T{i}(1: 3, 4);
end
p{number_links+1}=[0 0 0]';

%-------------------------------旋转矩阵-----------------------------------%
R=cell(number_links+1,1);
R_t=cell(number_links+1,1);
for i=1:number_links
    R{i}=T{i}(1: 3, 1:3);
    R_t{i}=R{i}';
end
R{number_links+1}=eye(3);
R_t{number_links+1}=R{number_links+1}';
%------------------------------力-力变换矩阵Tf-----------------------------------%
%T = 6X6
Tf=cell(number_links,1);
for i=1:number_links
    Tf{i}=[R{i} zeros(3,3);mycross(p{i})*R{i} R{i}];
end

%------------各连杆的角速度、角加速度、质心加速度、系数矩阵A-----------------%

%---------------------------------基坐标-----------------------------------%
w00 = [0; 0; 0]; v00 = [0; 0; 0]; w00d = [0; 0; 0]; %v00d = [0; 0; 9.8];
z=[0;0;1];Z=[0 0 0 0 0 1];

%------------------------------A系数矩阵-----------------------------------%

A=cell(number_links,1);
w=cell(number_links,1);
wd=cell(number_links,1);
vd=cell(number_links,1);
for i=1:number_links
    if i==1
        w{i}=R_t{i}*w00+theta_d(i)*z;
        wd{i}=R_t{i}*w00d + cross(R_t{i}*w00, z*theta_d(1)) + theta_dd(1)*z;
        vd{i}=R_t{i}*(cross(w00d, p{i}) + cross(w00, cross(w00, p{i})) + v00d);
    else
        w{i}=R_t{i}*w{i-1}+theta_d(i)*z;
        wd{i}=R_t{i}*wd{i-1} + cross(R_t{i}*w{i-1}, theta_d(i).*z) + theta_dd(i).*z;
        vd{i}=R_t{i}*(cross(wd{i-1}, p{i}) + cross(w{i-1}, cross(w{i-1}, p{i})) + vd{i-1});
    end
    A{i}=[vd{i} mycross(wd{i})+mycross(w{i})*mycross(w{i}) zeros(3,6);
        zeros(3,1) -mycross(vd{i}) mycorss2(wd{i}) + mycross(w{i}) * mycorss2(w{i})];
    
end

Y=zeros(number_links,number_links*10);
for i=number_links:-1:1
    Y(i,(i-1)*10+1:i*10)=Z*A{i};
    for j=i+1:number_links
        T_temp=eye(6);
        for k=i+1:j
            T_temp=T_temp*Tf{k};
        end
        Y(i,(j-1)*10+1:j*10)=Z*(T_temp*A{j});
    end
end
Y_viscous = diag(theta_d); 
% kk = 20;
Y_coulomb = diag(tanh(kk*theta_d));
%Y_coulomb = diag(sign(theta_d));
HG = [Y, Y_viscous, Y_coulomb]; 
end
function outmatrix = mycorss2(matrix)
% 定义点乘算子
outmatrix=[matrix(1) matrix(2) matrix(3) 0 0 0;
    0 matrix(1) 0 matrix(2) matrix(3) 0;
    0 0 matrix(1) 0 matrix(2) matrix(3)];
end

function outmatrix = mycross(matrix)
% 定义的叉乘算子
outmatrix=[0 -matrix(3) matrix(2);
    matrix(3) 0 -matrix(1);
    -matrix(2) matrix(1) 0];
end

