function outmatrix = mycorss2(matrix)
% 定义点乘算子
outmatrix=[matrix(1) matrix(2) matrix(3) 0 0 0;
    0 matrix(1) 0 matrix(2) matrix(3) 0;
    0 0 matrix(1) 0 matrix(2) matrix(3)];
end

