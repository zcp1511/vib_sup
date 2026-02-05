% 计算拉格朗日动力学参数Uij
% 在MDH_Dy中使用
function [ U ] = Uijk(i,j,k )
   global T_cell;
   Q=[0, -1, 0, 0;
       1,  0, 0, 0;
       0,  0, 0, 0;
       0,  0, 0, 0];
   U=1;

   for p=1:j
        U=U*T_cell{p};
   end
    
   U=U*Q;

   for p=j+1:k
        U=U*T_cell{p};
   end
    
   U=U*Q;
    
   for p=k+1:i
        U=U*T_cell{p};
   end

end

