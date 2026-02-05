function outmatrix = mycross(matrix)
% 定义的叉乘算子
outmatrix=[0 -matrix(3) matrix(2);
    matrix(3) 0 -matrix(1);
    -matrix(2) matrix(1) 0];
end

