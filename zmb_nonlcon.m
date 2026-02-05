function [c csq]=zmb_nonlcon(opt_vars)
%% 非线性约束函数
% 系数重分配
% 按照论文经验采用五阶傅里叶函数，即每个关节存在2*5+1个变量
% 频率为0.1
w=0.1*2*pi;
N=6;
ab = reshape(opt_vars,[11,N]);
a = ab(1:5,:); % sin coeffs
b = ab(6:10,:); % cos coeffs
c = ab(11,:); % p0 coeffs

 t=0:0.05:10;
 
 for i=1:N
     [q(:,i),~] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
 end
 % 定义关节角度约束
 for i=1:N
     c(2*(i-1)+1)=max(q(:,i))-pi;
     c(2*i)=-min(q(:,i))-pi;
 end
 csq=[];
end