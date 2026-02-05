function out = condition_function(opt_vars,robot)
%% 算法优化目标函数
% 系数重分配
% 按照论文经验采用五阶傅里叶函数，即每个关节存在2*5+1个变量
% 频率为0.1
w=0.1*2*pi;
N=robot.n;
ab = reshape(opt_vars,[11,N]);
a = ab(1:5,:); % sin coeffs
b = ab(6:10,:); % cos coeffs
c = ab(11,:); % p0 coeffs

 t=0:0.1:10;
 
 for i=1:N
     [q(:,i),qd(:,i),q2d(:,i)] = fourier_series_traj(t,c(i),a(:,i),b(:,i),w,5);
 end

 load('rbt_baseQR.mat');
 E1 = rbt_baseQR.permutationMatrix(:,1:rbt_baseQR.numberOfBaseParameters);
 HG=[];
 for i=1:size(q,1)
    temp_HG=Y_observation(robot,q(i,:),qd(i,:),q2d(i,:))*E1;
    HG=vertcat(HG,temp_HG) ;
end

out=cond(HG);
end

