% 计算拉格朗日动力学参数Uij
% 在MDH_Dy中使用
function [ U ] = Uij( i,j )
    global T_cell;
%旋转矩阵对角度求导
   Q=[0, -1, 0, 0;
      1,  0, 0, 0;
      0,  0, 0, 0;
      0,  0, 0, 0];
   U=1;
   for kk=1:j
        U=U*T_cell{kk};
   end
    U=U*Q;
    for kk=j+1:i
        U=U*T_cell{kk};
    end
end

