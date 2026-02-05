function res = computeResidual(pi, q, qd, qdd, TAU_meas, robot,E1)
    N = size(q, 1);
    tau_pred = zeros(N, 6);
    
    % 并行或循环计算每个时刻的预测力矩
    for k = 1:N
        % tau_pred(k, :) = nonlinearDynamics(robot, q(k,:), qd(k,:), qdd(k,:), pi);
        tau_pred(k,:)=Y_observation(robot,q(k,:), qd(k,:), qdd(k,:))*E1*pi;
    end
    
    % 残差向量（列向量，长度 6*N）
    res = (tau_pred - TAU_meas);
end