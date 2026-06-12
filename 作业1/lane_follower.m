%% 第二问：轨迹跟踪

clear; clc; close all

% 车辆参数
lfr = 2.168 + 1.907; % 轴距 L
dt = 0.01;% 仿真步长
v = 15;
sim_steps = 2000;

% 参考轨迹 (正弦曲线)
X_ref = 0:0.1:200;
Y_ref = 10 * sin(X_ref / 15);

% 初始车辆状态
X = X_ref(1); Y = Y_ref(1) + 3; phi = 0;
X_vec = zeros(1, sim_steps); Y_vec = zeros(1, sim_steps);

% 纯跟踪 (Pure Pursuit) 参数
Ld = 10.0;           % 预瞄距离 [m]
sigma_max = 30*pi/180; % 前轮转角限幅 ±30°

for ii = 1:sim_steps
    X_vec(ii) = X; Y_vec(ii) = Y;

    % =================实现跟踪算法 =================
    % 采用纯跟踪 (Pure Pursuit) 算法

    % 寻找预瞄点：在参考轨迹上找与车辆当前位置距离约等于 Ld 的前方点
    distances = sqrt((X_ref - X).^2 + (Y_ref - Y).^2);
    [~, nearest_idx] = min(distances);

    % 从最近参考点向前搜索，找到第一个距离 >= Ld 的点
    lookahead_idx = nearest_idx;
    while lookahead_idx < length(X_ref) && distances(lookahead_idx) < Ld
        lookahead_idx = lookahead_idx + 1;
    end
    lookahead_idx = min(lookahead_idx, length(X_ref));

    % 预瞄点坐标
    X_d = X_ref(lookahead_idx);
    Y_d = Y_ref(lookahead_idx);

    % 计算航向偏差角 alpha(车辆航向与到预瞄点方向之间的夹角)
    alpha = atan2(Y_d - Y, X_d - X) - phi;
    % 归一化到 [-pi, pi]
    alpha = atan2(sin(alpha), cos(alpha));

    % Pure Pursuit 控制律：前轮转角
    sigma = atan(2 * lfr * sin(alpha) / Ld);

    % 前轮转角限幅（模拟车辆物理极限）
    sigma = max(min(sigma, sigma_max), -sigma_max);
    % ===============================================================

    % ================= 车辆状态更新 =================
    % 此处与自行车模型绘制运动轨迹作业中更新车辆位置坐标的方法相同。
    phi_dot = v * tan(sigma) / lfr;
    X = X + v * cos(phi) * dt;
    Y = Y + v * sin(phi) * dt;
    phi = phi + phi_dot * dt;
    % ===============================================================

    % 到达终点提前结束
    if X >= X_ref(end), break; end
end

% 绘图对比
figure; hold on; grid on;
plot(X_ref, Y_ref, 'k--', 'LineWidth', 2);
plot(X_vec(1:ii), Y_vec(1:ii), 'r-', 'LineWidth', 2);
legend('参考规划轨迹', '实际行驶轨迹');
title(['Pure Pursuit 跟踪 (Ld = ', num2str(Ld), 'm)']);
xlabel('X [m]'); ylabel('Y [m]'); axis equal;
