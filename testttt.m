% 生成测试信号：10Hz 正弦 + 200Hz 噪声
fs = 1000;
tt = 0:1/fs:1-1/fs;
x = sin(2*pi*10*tt) + 0.5*randn(size(tt));  % 有用信号 + 噪声

% 滤波参数
fc = 30;      % 截止频率
order = 4;
Wn = fc / (fs/2);
[b12, a12] = butter(order, Wn, 'low');

% 滤波
x_filt = filtfilt(b12, a12, x);

% 绘图
figure;
plot(tt, x, 'b', 'DisplayName', '原始信号');
hold on;
plot(tt, x_filt, 'r', 'LineWidth', 1.5, 'DisplayName', '滤波后');
xlabel('时间 (s)'); ylabel('幅值');
legend; grid on;
title('巴特沃斯低通滤波 (fc = 30 Hz)');

%% 激励轨迹优化
% 初始条件
A12 = []; b12 = []; %变量线性约束
Aeq12 = []; beq12 = [];%变量等式约束
lb12 = []; ub12 = [];%变量上下限
nvars12 = numb_link*(2*5+1);  %变量个数

% Choose optimization algorithm: 'patternsearch', 'ga','fmincon'
optmznAlgorithm = 'fmincon';
if strcmp(optmznAlgorithm, 'ga')
    optns_ga = optimoptions('ga');  %对遗传算法参数进行设置
    optns_ga.Display = 'iter';      %迭代过程可视化
    optns_ga.PlotFcn = 'gaplotbestf'; % {'gaplotbestf', 'gaplotscores'}
    optns_ga.MaxGenerations = 100;   %最大迭代数
    optns_ga.MaxStallGenerations = 5;   %迭代多少次未改善则终止
    optns_ga.PopulationSize = 1e+2; % in each generation.
    optns_ga.InitialPopulationRange = [-3; 3];
    optns_ga.SelectionFcn = 'selectionroulette';

    [x,fval,exitflag] = ga(@(x)condition_function(x,robot), nvars12,...
        A12, b12, Aeq12, beq12,lb12 ,ub12,...
        @(x)zmb_nonlcon(x),optns_ga);
elseif strcmp(optmznAlgorithm, 'fmincon')
    x0 = rand(nvars12,1);
    options = optimoptions('fmincon','Display','iter','PlotFcn','optimplotfval','Algorithm','sqp');
    [x,fval,exitflag] = fmincon(@(x)condition_function(x,robot),...
        x0,A12,b12,Aeq12,beq12,lb12,ub12,@(x)zmb_nonlcon(x),options);
elseif strcmp(optmznAlgorithm, 'patternsearch')  %不好用
    x0 = rand(nvars12,1);
    %     x0 = reshape([a b], [6*2*traj_par.N, 1]);
    optns_pttrnSrch = optimoptions('patternsearch');
    optns_pttrnSrch.Display = 'iter';
    optns_pttrnSrch.StepTolerance = 1e-1;
    optns_pttrnSrch.FunctionTolerance = 10;
    optns_pttrnSrch.ConstraintTolerance = 1e-6;
    optns_pttrnSrch.MaxTime = inf;
    optns_pttrnSrch.MaxFunctionEvaluations = 1e+6;

    [x,fval] = patternsearch(@(x)condition_function(x,robot), x0, ...
        A12, b12, Aeq12, beq12, lb12, ub12, ...
        @(x)zmb_nonlcon(x), optns_pttrnSrch);
end
% 轨迹生成
ab12 = reshape(x,[11,numb_link]);
a12 = ab12(1:5,:); % sin coeffs
b12 = ab12(6:10,:); % cos coeffs
c12 = ab12(11,:); % p0 coeffs

a12 = [1,-3.18,3.86,-2.11,0.43]; % sin coeffs
b12 = [0.0004,0.0016,0.0024,0.0016,0.0004]; % cos coeffs
c12 = [0.43,1.42,-0.01,1.94,-0.51,-0.05]; % p0 coeffs
tt=0:0.01:10;
w3=0.1*2*pi;
q_yz=[];
qd_yz=[];
qdd_yz=[];
for i=1:numb_link
    [q_yz(:,i),qd_yz(:,i),qdd_yz(:,i)] = fourier_series_traj(tt,c12(i),a12(:,i),b12(:,i),w3,5);
end
figure
subplot(3,1,1)
plot(tt,q_yz)
ylabel('$q$','interpreter','latex')
grid on
legend('q1','q2','q3','q4','q5','q6','q7')
subplot(3,1,2)
plot(tt,qd_yz)
ylabel('$\dot{q}$','interpreter','latex')
grid on
legend('qd1','qd2','qd3','qd4','qd5','qd6','qd7')
subplot(3,1,3)
plot(tt,qdd_yz)
ylabel('$\ddot{q}$','interpreter','latex')
grid on
legend('q2d1','q2d2','q2d3','q2d4','q2d5','q2d6','q2d7')
