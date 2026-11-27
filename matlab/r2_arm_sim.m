% =========================================================================
%  R2_ARM  六自由度机械臂 — 运动学 / 逆解 / 轨迹 / 动力学 仿真
%  ---------------------------------------------------------------------
%  逆解求解器：pieper_ik.m（Pieper 球腕解耦，源自 pieper_DH.m 的推导，
%              参数/符号按固件 ik.cpp 定稿修正）
%  正运动学  ：与本脚本内 fk_mdh，DH 参数与 ik.cpp 的 DH[6][4] 严格一致。
%  不依赖 Robotics Toolbox。
%
%  运行方式（MATLAB R2020b 及以上）：
%      cd R2_ARM/matlab
%      r2_arm_sim
%
%  输出：../docs/images/*.png  （7 张 220 dpi 图片，用于 README 展示）
% =========================================================================
clear; close all; clc;

%% ---------------- 0. 模型参数（与固件一致，单位 mm / rad） ----------------
P.alpha = [      0, -pi/2,     0, -pi/2,  pi/2, -pi/2];   % 连杆扭角
P.a     = [      0,     0,   325,     0,     0,     0];   % 连杆长度
P.d     = [    129,     0,     0, 226.5,     0,   234];   % 连杆偏距（d6=234 含工具）
Lm      = P.d(6);                                         % 工具长度

D2R = pi/180;
q_min = [-180, -170, -50, -180, -15, -180] * D2R;         % 与 ik.cpp 的 q_min 一致
q_max = [ 180,   15,  50,  180,  90,  180] * D2R;

out_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'docs', 'images');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
addpath(fileparts(mfilename('fullpath')));       % pieper_ik.m 与本脚本同目录

set(groot, 'defaultAxesFontName', 'Microsoft YaHei');
set(groot, 'defaultTextFontName', 'Microsoft YaHei');
set(groot, 'defaultAxesFontSize', 10);
set(groot, 'defaultFigureColor', 'w');
C = lines(7);

fprintf('\n================ R2_ARM 仿真 ================\n');
fprintf('d1=%.1f  a2=%.1f  d4=%.1f  tool=%.1f  (mm)\n', P.d(1), P.a(3), P.d(4), Lm);

%% ---------------- 1. 模型自检 ------------------------------------------
q_test = [0.3, -0.5, 0.6, 0.4, 0.7, -0.2];
T_test = fk_mdh(q_test, P);
fprintf('自检位姿: p = [%.3f %.3f %.3f] mm, |det R - 1| = %.2e\n', ...
        T_test(1:3,4), abs(det(T_test(1:3,1:3)) - 1));

%% ---------------- 图 1：三维构型与关节坐标系 ---------------------------
q_show = [20, -45, 30, -25, 55, 0] * D2R;
fig1 = figure('Position', [80 80 980 780]);
ax1 = axes(fig1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
[O, Tch] = fk_chain(q_show, P);
rectangle_plate(ax1, 85);
plot3(ax1, O(1,:), O(2,:), O(3,:), '-', 'Color', [0.13 0.31 0.66], ...
      'LineWidth', 6, 'Marker', 'o', 'MarkerSize', 8, ...
      'MarkerFaceColor', [1 1 1], 'MarkerEdgeColor', [0.13 0.31 0.66]);
for k = 1:6
    if k == 1
        trplot_simple(ax1, eye(4), 30);        % 基坐标系（z0 即关节 1 轴线）
    else
        trplot_simple(ax1, Tch{k-1}, 30);      % 关节 k 的轴线为 z_{k-1}
    end
end
% 关节 2/3 同点正交、关节 5/6 同点正交，标签合并避免重叠
lbl = {1, 'J_1', [22 -6 8]; 2, 'J_2 / J_3', [20 6 -22]; ...
       4, 'J_4', [16 6 8];   5, 'J_5 / J_6', [18 6 6]};
for i = 1:size(lbl, 1)
    k = lbl{i,1}; p = O(:, k); off = lbl{i,3};
    text(ax1, p(1)+off(1), p(2)+off(2), p(3)+off(3), lbl{i,2}, ...
         'FontSize', 9, 'Color', [0.3 0.3 0.3], 'FontWeight', 'bold');
end
% 工具段（d6 = 234 mm）
plot3(ax1, [O(1,6) O(1,7)], [O(2,6) O(2,7)], [O(3,6) O(3,7)], '-', ...
      'Color', [0.72 0.13 0.13], 'LineWidth', 4);
plot3(ax1, O(1,7), O(2,7), O(3,7), 'o', 'MarkerSize', 7, ...
      'MarkerFaceColor', [0.72 0.13 0.13], 'MarkerEdgeColor', 'none');
text(ax1, O(1,7)-120, O(2,7)-20, O(3,7)-45, '工具末端 \leftarrow d_6 = 234 mm', ...
     'FontSize', 10, 'Color', [0.72 0.13 0.13], 'FontWeight', 'bold');
xlabel(ax1, 'X / mm'); ylabel(ax1, 'Y / mm'); zlabel(ax1, 'Z / mm');
title(ax1, {'R2\_ARM 六轴机械臂构型与关节坐标系（改进 D-H 约定）', ...
      sprintf('q = [%g %g %g %g %g %g] deg', round(q_show/D2R))}, 'FontWeight', 'bold');
cube_axis(ax1, O, 0.02, -95);
view(ax1, -32, 20);
save_fig(fig1, fullfile(out_dir, 'fig1_arm_structure.png'));

%% ---------------- 图 2：可达工作空间 -----------------------------------
N = 120000;
qs = rand(N, 6) .* (q_max - q_min) + q_min;
Pw = fk_positions(qs, P);
r  = sqrt(sum(Pw(:, 1:2).^2, 2));
fprintf('工作空间: X∈[%.0f,%.0f] Y∈[%.0f,%.0f] Z∈[%.0f,%.0f] mm, 最大半径 %.0f mm\n', ...
        min(Pw(:,1)), max(Pw(:,1)), min(Pw(:,2)), max(Pw(:,2)), ...
        min(Pw(:,3)), max(Pw(:,3)), max(vecnorm(Pw, 2, 2)));

fig2 = figure('Position', [40 60 1180 900]);
subplot(2, 2, [1 3]);
scatter3(Pw(:,1), Pw(:,2), Pw(:,3), 2.5, Pw(:,3), 'filled', 'MarkerFaceAlpha', 0.18);
colormap(gca, turbo);
grid on; box on; axis equal; view(30, 18);
xlabel('X / mm'); ylabel('Y / mm'); zlabel('Z / mm');   % 颜色沿 Z 轴渐变
title({'可达工作空间点云（12 万组关节采样）', ...
       sprintf('X∈[%.0f %.0f]  Y∈[%.0f %.0f]  Z∈[%.0f %.0f] mm，最大伸距 %.0f mm', ...
               min(Pw(:,1)), max(Pw(:,1)), min(Pw(:,2)), max(Pw(:,2)), ...
               min(Pw(:,3)), max(Pw(:,3)), max(vecnorm(Pw, 2, 2)))}, ...
      'FontWeight', 'bold', 'FontSize', 10);

subplot(2, 2, 2);
scatter(Pw(:,1), Pw(:,2), 2, r, 'filled', 'MarkerFaceAlpha', 0.15);
colormap(gca, parula); cb = colorbar; cb.Label.String = '水平半径 / mm';
grid on; box on; axis equal; xlabel('X / mm'); ylabel('Y / mm');
title('XY 平面投影（俯视）');

subplot(2, 2, 4);
scatter(Pw(:,1), Pw(:,3), 2, r, 'filled', 'MarkerFaceAlpha', 0.15);
colormap(gca, parula); cb = colorbar; cb.Label.String = '水平半径 / mm';
grid on; box on; axis equal; xlabel('X / mm'); zlabel('Z / mm');
title('XZ 平面投影（正视）');
save_fig(fig2, fullfile(out_dir, 'fig2_workspace.png'));

%% ---------------- 图 3：解析逆解闭环验证 --------------------------------
M = 600;
q_ref = rand(M, 6) .* (q_max - q_min) + q_min;
err_p = zeros(M, 1); err_r = zeros(M, 1); n_fail = 0;
for i = 1:M
    T_tgt = fk_mdh(q_ref(i, :), P);
    q_sol = pieper_ik(T_tgt, P, Lm, q_ref(i, :), q_min, q_max);
    if any(isnan(q_sol)), n_fail = n_fail + 1; err_p(i) = NaN; err_r(i) = NaN; continue; end
    T_sol = fk_mdh(q_sol, P);
    err_p(i) = norm(T_tgt(1:3,4) - T_sol(1:3,4));
    err_r(i) = rot_err(T_tgt(1:3,1:3), T_sol(1:3,1:3)) / D2R;
end
ok = abs(rad2deg(q_ref(:,5))) > 5;      % 非奇异子集（|q5| > 5°）
fprintf('逆解验证: %d 组, 非奇异 %d 组, 位置 max=%.2e mm / 全域 %.2f mm\n', ...
        M, sum(ok), max(err_p(ok)), max(err_p));

fig3 = figure('Position', [60 60 1040 740]);
absq5 = abs(rad2deg(q_ref(:,5)));
subplot(2, 2, 1);
loglog(absq5, max(err_p, 1e-16), 'o', 'MarkerSize', 4, ...
       'MarkerFaceColor', C(1,:), 'MarkerEdgeColor', 'none'); hold on;
grid on; box on; ylim([1e-17 1e1]);
xlabel('|q_5| / deg（距腕部奇异）'); ylabel('位置误差 / mm');
yline(1e-9, '--', 'float32 舍入量级');
title('位置闭环误差 vs 腕部奇异距离');

subplot(2, 2, 2);
loglog(absq5, max(err_r, 1e-16), 'o', 'MarkerSize', 4, ...
       'MarkerFaceColor', C(2,:), 'MarkerEdgeColor', 'none'); hold on;
grid on; box on; ylim([1e-17 1e1]);
xlabel('|q_5| / deg（距腕部奇异）'); ylabel('姿态误差 / deg');
yline(1e-7, '--', 'float32 舍入量级');
title('姿态闭环误差 vs 腕部奇异距离');

subplot(2, 2, 3);
histogram(max(err_p(ok), 1e-16), 28, 'FaceColor', C(3,:), 'EdgeColor', 'none');
set(gca, 'XScale', 'log'); grid on; box on;
xlim([1e-14 1e-11]);
xlabel('位置误差 / mm'); ylabel('样本数');
title(sprintf('非奇异样本（%d 组）位置误差：max = %.1e mm', sum(ok), max(err_p(ok))));

subplot(2, 2, 4);
axis off;
txt = {
  '解析逆解（Pieper 球腕解耦）闭环验证'
  ''
  sprintf('样本数：%d 组随机可达位姿（含关节限位）', M)
  sprintf('非奇异子集：位置 max %.1e mm', max(err_p(ok)))
  sprintf('              姿态 max %.1e deg', max(err_r(ok)))
  sprintf('全域最差：位置 %.2f mm（|q_5| < 1°）', max(err_p))
  ''
  '流程：q_{ref} → 正解 T → 解析逆解 q_{sol}'
  '      → 正解 T'' → 与 T 比较'
  ''
  '结论：远离腕部奇异时误差为浮点舍入量级；'
  '      奇异邻域固件沿用上一帧 q_4/q_6，'
  '      由腕部自由度简并引入 mm 级偏差。'
};
text(0.02, 0.95, txt, 'VerticalAlignment', 'top', 'FontSize', 10, 'Interpreter', 'none');
save_fig(fig3, fullfile(out_dir, 'fig3_ik_verify.png'));

%% ---------------- 图 4：笛卡尔直线插补 --------------------------------
q_mid = [0, -60, 20, 30, 40, 0] * D2R;
T_mid = fk_mdh(q_mid, P);
p_mid = T_mid(1:3, 4).'; R_fix = T_mid(1:3, 1:3);
p_a = p_mid + [0, -150, 95];        % 直线起点
p_b = p_mid + [0,  150, -95];       % 直线终点（姿态保持不变）
L_line = norm(p_b - p_a);

n_step = 400; T_total = 1.2;
tau = linspace(0, 1, n_step).';
s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;               % 五次多项式时间律
Pd = p_a + s .* (p_b - p_a);
Qd = zeros(n_step, 6); q_cur = q_mid;
for i = 1:n_step
    T_i = eye(4); T_i(1:3,1:3) = R_fix; T_i(1:3,4) = Pd(i,:);
    q_cur = pieper_ik(T_i, P, Lm, q_cur, q_min, q_max);
    Qd(i,:) = q_cur;
end
Pa = fk_positions(Qd, P);
track_err = vecnorm(Pa - Pd, 2, 2);
v_end = [0; vecnorm(diff(Pd), 2, 2)] / (T_total/(n_step-1));
fprintf('直线段: 长度 %.1f mm, 最大跟踪误差 %.2e mm\n', L_line, max(track_err));

fig4 = figure('Position', [40 40 1200 820]);
subplot(2, 2, [1 3]);
hold on; grid on; box on;
h_path = plot3(Pd(:,1), Pd(:,2), Pd(:,3), '-', 'Color', [0.15 0.15 0.15], 'LineWidth', 3);
idx = [1, round(n_step/2), n_step];
Oall = [];
for k = 1:numel(idx)
    Oq = fk_chain(Qd(idx(k), :), P);
    if k == 1
        h_pose = plot3(Oq(1,:), Oq(2,:), Oq(3,:), '-', ...
                       'Color', [0.55 0.65 0.82], 'LineWidth', 3, ...
                       'Marker', 'o', 'MarkerSize', 5, ...
                       'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.55 0.65 0.82]);
    else
        plot3(Oq(1,:), Oq(2,:), Oq(3,:), '-', ...
              'Color', [0.55 0.65 0.82], 'LineWidth', 3, ...
              'Marker', 'o', 'MarkerSize', 5, ...
              'MarkerFaceColor', 'w', 'MarkerEdgeColor', [0.55 0.65 0.82]);
    end
    Oall = [Oall, Oq]; %#ok<AGROW>
end
h_pt = plot3([p_a(1) p_b(1)], [p_a(2) p_b(2)], [p_a(3) p_b(3)], 'o', ...
             'MarkerSize', 10, 'LineWidth', 1.5, ...
             'MarkerFaceColor', C(2,:), 'MarkerEdgeColor', 'k');
text(p_a(1)+15, p_a(2)-10, p_a(3)+45, '起点', 'FontWeight', 'bold');
text(p_b(1)+15, p_b(2)-10, p_b(3)+45, '终点', 'FontWeight', 'bold');
legend([h_path h_pose h_pt], {'末端直线轨迹', '机械臂中间位形', '起 / 终点'}, ...
       'Location', 'northeast');
xlabel('X / mm'); ylabel('Y / mm'); zlabel('Z / mm');
axis equal; view(-30, 18);
cube_axis(gca, [Oall, Pd.'], 0.10, -100);
title(sprintf('笛卡尔直线插补：末端走 %0.0f mm 直线，姿态保持', L_line), ...
      'FontWeight', 'bold');

subplot(2, 2, 2);
plot(tau*T_total, Qd*180/pi, 'LineWidth', 1.2); hold on;
grid on; box on; xlabel('时间 t / s'); ylabel('关节角 / deg');
ylim([-190 190]);
for j = 1:6
    yline(q_max(j)*180/pi, ':', 'Color', [0.75 0.75 0.75]);
    yline(q_min(j)*180/pi, ':', 'Color', [0.75 0.75 0.75]);
end
legend(arrayfun(@(k) sprintf('q_%d', k), 1:6, 'UniformOutput', false), ...
       'Location', 'eastoutside', 'FontSize', 8);
title('逆解关节角序列（灰色虚线为关节限位）');

subplot(2, 2, 4);
yyaxis left;
plot(tau*T_total, v_end, 'LineWidth', 2, 'Color', C(4,:));
ylabel('末端线速度 / (mm/s)');
yyaxis right;
qdot_max = max([zeros(1,6); abs(diff(Qd))], [], 2) * 180/pi / (T_total/(n_step-1));
plot(tau*T_total, qdot_max, 'LineWidth', 1.2, 'Color', C(5,:));
ylabel('关节最大角速度 / (deg/s)');
grid on; box on; xlabel('时间 t / s');
title(sprintf('S 型速度规划：峰值 %.0f mm/s，跟踪误差 %.1e mm', ...
      max(v_end), max(track_err)));
save_fig(fig4, fullfile(out_dir, 'fig4_cartesian_line.png'));

%% ---------------- 图 5：关节空间五次多项式轨迹 -------------------------
q0 = [-20, -80,   0,  20, 30,   0] * D2R;
q1 = [ 40, -30, -25, -40, 70,  60] * D2R;
Tf = 1.2; n = 600; tt = linspace(0, Tf, n).';
ss = 10*(tt/Tf).^3 - 15*(tt/Tf).^4 + 6*(tt/Tf).^5;
dqdt = (30*(tt/Tf).^2 - 60*(tt/Tf).^3 + 30*(tt/Tf).^4) / Tf;
d2qdt2 = (60*(tt/Tf) - 180*(tt/Tf).^2 + 120*(tt/Tf).^3) / Tf^2;
Q  = q0 + (q1 - q0) .* ss;
dQ = (q1 - q0) .* dqdt;
ddQ = (q1 - q0) .* d2qdt2;

fig5 = figure('Position', [40 40 1180 820]);
names = {'关节角 q / deg', '关节速度 dq/dt / (deg/s)', '关节加速度 d²q/dt² / (deg/s²)'};
data = {Q*180/pi, dQ*180/pi, ddQ*180/pi};
for k = 1:3
    subplot(3, 1, k);
    plot(tt, data{k}, 'LineWidth', 1.4); grid on; box on;
    ylabel(names{k});
    if k == 3, xlabel('时间 t / s'); end
    if k == 1
        legend(arrayfun(@(j) sprintf('q_%d', j), 1:6, 'UniformOutput', false), ...
               'Location', 'eastoutside', 'FontSize', 8);
        title(sprintf('关节空间五次多项式插补（T_f = %.1f s，起止速度/加速度为零）', Tf), ...
              'FontWeight', 'bold');
    end
    if k == 2
        text(0.02, 0.9, sprintf('峰值角速度 %.0f deg/s', max(abs(data{k}(:)))), ...
             'Units', 'normalized', 'FontSize', 9, 'Color', [0.3 0.3 0.3]);
    end
end
save_fig(fig5, fullfile(out_dir, 'fig5_joint_traj.png'));

%% ---------------- 图 6：动力学前馈力矩 --------------------------------
% 固件 Dynamic.cpp 中的前馈模型（重力 + 科氏/离心 + 粘性项）
q2s = linspace(q_min(2), q_max(2), 80);
q3s = linspace(q_min(3), q_max(3), 80);
[T2, T3, T5] = deal(zeros(numel(q3s), numel(q2s)));
for i = 1:numel(q3s)
    for j = 1:numel(q2s)
        qv = zeros(1, 6); qv(2) = q2s(j); qv(3) = q3s(i);
        Tq = dynamic_ff(qv, zeros(1,6));
        T2(i, j) = Tq(2); T3(i, j) = Tq(3); T5(i, j) = Tq(5);
    end
end

fig6 = figure('Position', [40 40 1240 760]);
dat = {T2, T3, T5}; ttl = {'\tau_{ff,2}', '\tau_{ff,3}', '\tau_{ff,5}'};
for k = 1:3
    subplot(2, 3, k);
    contourf(q2s*180/pi, q3s*180/pi, dat{k}, 18, 'LineStyle', 'none');
    colormap(gca, parula); cb = colorbar; cb.Label.String = 'N·m';
    grid on; box on; xlabel('q_2 / deg'); ylabel('q_3 / deg');
    title(sprintf('%s 力矩分布（静止）', ttl{k}), 'FontWeight', 'bold');
end
for k = 1:3
    subplot(2, 3, k+3); hold on; grid on; box on;
    cols = {C(1,:), C(2,:), C(3,:)}; ls = {'-', '--', ':'};
    q3_list = [-40, 0, 40];
    for m = 1:3
        qv = zeros(1,6);
        Tq = zeros(numel(q2s), 1);
        for j = 1:numel(q2s)
            qv(2) = q2s(j); qv(3) = q3_list(m)*D2R;
            tmp = dynamic_ff(qv, zeros(1,6)); Tq(j) = tmp(k+1);
        end
        plot(q2s*180/pi, Tq, ls{m}, 'Color', cols{m}, 'LineWidth', 1.6);
    end
    xlabel('q_2 / deg'); ylabel([ttl{k} ' / N·m']);
    legend(arrayfun(@(v) sprintf('q_3 = %d°', v), q3_list, 'UniformOutput', false), ...
           'Location', 'northeast', 'FontSize', 8);
    title(sprintf('%s 随 q_2 变化', ttl{k}));
end
sgtitle({'重力/科氏力前馈力矩特性（模型来自 Dynamic.cpp，含各关节缩放系数）', ...
         '全部关节速度为零，仅保留重力项'}, 'FontWeight', 'bold');
save_fig(fig6, fullfile(out_dir, 'fig6_torque_ff.png'));

%% ---------------- 图 7：可操作度与奇异分布 ----------------------------
n2 = 70; n5 = 70;
q2g = linspace(q_min(2), q_max(2), n2);
q5g = linspace(q_min(5), q_max(5), n5);
Wm = zeros(n5, n2); Sm = zeros(n5, n2);
for i = 1:n5
    for j = 1:n2
        J = jacobian_num([0, q2g(j), 20*D2R, 0, q5g(i), 0], P);
        J(1:3, :) = J(1:3, :) / 1000;            % 统一到 m
        sJ = svd(J);
        Wm(i, j) = sqrt(max(prod(sJ), 0));       % sqrt(det(JJ^T))
        Sm(i, j) = min(sJ);                      % 最小奇异值
    end
end

fig7 = figure('Position', [40 40 1240 640]);
subplot(1, 2, 1);
imagesc(q2g*180/pi, q5g*180/pi, log10(Wm + 1e-6)); axis xy; hold on;
cb = colorbar; cb.Label.String = 'log_{10} \surd(det(JJ^T))';
contour(q2g*180/pi, q5g*180/pi, log10(Wm + 1e-6), 8, 'LineColor', [1 1 1]*0.85, 'LineWidth', 0.6);
plot([min(q2g) max(q2g)]*180/pi, [0 0], 'w--', 'LineWidth', 1.6);
text(mean(q2g)*180/pi, 5, '腕部奇异 q_5 = 0', 'Color', 'w', 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'center');
text(-132, 62, {'肩/肘伸展奇异', 'q_2 \approx -132°'}, 'Color', 'w', 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'center');
xlabel('q_2 / deg'); ylabel('q_5 / deg');
title('可操作度 w = \surd(det(JJ^T))', 'FontWeight', 'bold');

subplot(1, 2, 2);
imagesc(q2g*180/pi, q5g*180/pi, log10(Sm + 1e-6)); axis xy; hold on;
cb = colorbar; cb.Label.String = 'log_{10} \sigma_{min}';
plot([min(q2g) max(q2g)]*180/pi, [0 0], 'w--', 'LineWidth', 1.6);
text(mean(q2g)*180/pi, 5, '腕部奇异 q_5 = 0', 'Color', 'w', 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'center');
xlabel('q_2 / deg'); ylabel('q_5 / deg');
title('最小奇异值 \sigma_{min}', 'FontWeight', 'bold');
sgtitle({'雅可比奇异分析（q_3 = 20°，q_1 = q_4 = q_6 = 0，长度单位 m）', ...
         '两图均在 q_5 = 0 处退化，与固件 S5\_SAFE 奇异物判据一致'}, ...
        'FontWeight', 'bold');
save_fig(fig7, fullfile(out_dir, 'fig7_manipulability.png'));

fprintf('\n全部图片已输出到：%s\n', out_dir);
fprintf('==============================================\n\n');

%% ======================= 局部函数 =====================================
function T = fk_mdh(q, P)
% 改进 D-H（Craig）正运动学，与固件 math_matrix_DH 完全一致
T = eye(4);
for i = 1:6
    th = q(i); a = P.a(i); d = P.d(i); al = P.alpha(i);
    ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
    Ti = [ct,    -st,     0,     a;
          st*ca,  ct*ca, -sa,  -d*sa;
          st*sa,  ct*sa,  ca,   d*ca;
          0,      0,      0,     1];
    T = T * Ti;
end
end

function Pp = fk_positions(qs, P)
% 正运动学批量求解（N×6 关节角 → N×3 末端位置）
N = size(qs, 1);
T = repmat(eye(4), [1 1 N]);
for i = 1:6
    th = reshape(qs(:, i), 1, 1, N);
    a = P.a(i); d = P.d(i); al = P.alpha(i);
    ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
    Ti = zeros(4, 4, N);
    Ti(1,1,:) = ct;      Ti(1,2,:) = -st;     Ti(1,4,:) = a;
    Ti(2,1,:) = st*ca;   Ti(2,2,:) = ct*ca;   Ti(2,3,:) = -sa;   Ti(2,4,:) = -d*sa;
    Ti(3,1,:) = st*sa;   Ti(3,2,:) = ct*sa;   Ti(3,3,:) = ca;    Ti(3,4,:) = d*ca;
    Ti(4,4,:) = 1;
    T = pagemtimes(T, Ti);
end
Pp = reshape(T(1:3, 4, :), 3, N).';
end

function [O, Tch] = fk_chain(q, P)
% 返回 7 个关节原点（第 1 个为基座）与各连杆变换矩阵
Tch = cell(1, 6); O = zeros(3, 7); T = eye(4);
for i = 1:6
    th = q(i); a = P.a(i); d = P.d(i); al = P.alpha(i);
    ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
    Ti = [ct,    -st,     0,     a;
          st*ca,  ct*ca, -sa,  -d*sa;
          st*sa,  ct*sa,  ca,   d*ca;
          0,      0,      0,     1];
    T = T * Ti; Tch{i} = T; O(:, i+1) = T(1:3, 4);
end
end

function a = wrap_to_pi(a)
a = mod(a + pi, 2*pi) - pi;
end

function e = rot_err(R1, R2)
e = acos(max(-1, min(1, (trace(R1.' * R2) - 1) / 2)));
end

function trplot_simple(ax, T, L)
% 绘制单帧坐标轴
O = T(1:3, 4); R = T(1:3, 1:3);
cols = {[0.85 0.1 0.1], [0.1 0.6 0.1], [0.1 0.2 0.85]};
for k = 1:3
    quiver3(ax, O(1), O(2), O(3), R(1,k)*L, R(2,k)*L, R(3,k)*L, 0, ...
            'Color', cols{k}, 'LineWidth', 1.5, 'MaxHeadSize', 0.8);
end
end

function cube_axis(ax, O, pad_ratio, z_bottom)
% 以等比例立方体视角框住机械臂
lo = min(O, [], 2); hi = max(O, [], 2);
mid = (lo + hi) / 2;
half = max(hi - lo) / 2 * (1 + pad_ratio);
xlim(ax, mid(1) + [-half half]);
ylim(ax, mid(2) + [-half half]);
zlim(ax, [z_bottom, max(mid(3) + half, z_bottom + 100)]);
daspect(ax, [1 1 1]);
end

function rectangle_plate(ax, R)
th = linspace(0, 2*pi, 80);
fill3(ax, R*cos(th), R*sin(th), zeros(size(th)), [0.85 0.87 0.9], ...
      'EdgeColor', [0.45 0.5 0.55], 'FaceAlpha', 0.6);
end

function Tq = dynamic_ff(q, w)
% Dynamic.cpp 的逐项移植（关节角 rad、关节速度 rad/s）
Tq = zeros(1, 6);
q2=q(2); q3=q(3); q4=q(4); q5=q(5); q6=q(6);
w1=w(1); w2=w(2); w3=w(3); w4=w(4); w5=w(5); w6=w(6);

Tq(1) = 0.38697 * w1 * 1.0 * 0.5;

Tq(2) = 1.30680 * w2 ...
      - 0.00016 * cos(q2 + q3) ...
      - 0.84424 * sin(q2 + 1.57078) ...
      + 0.43505 * sin(q2 + q3) ...
      + 0.01812 * sin(q4 - q5) * cos(q2 + q3) ...
      - 0.01812 * cos(q2 + q3) * sin(q4 + q5) ...
      + 0.00001 * cos(q2 + q3) * cos(q3) ...
      + 0.03304 * cos(q2 + q3) * sin(q3) ...
      + 0.03625 * sin(q2 + q3) * cos(q4) ...
      - 0.00001 * sin(q2 + q3) * cos(q6) * sin(q4);
Tq(2) = Tq(2) * 1.0 * 2;

Tq(3) = 1.60710 * w3 ...
      - 0.00016 * cos(q2 + q3) ...
      + 0.43505 * sin(q2 + q3) ...
      + 0.01812 * sin(q4 - q5) * cos(q2 + q3) ...
      - 0.01812 * cos(q2 + q3) * sin(q4 + q5) ...
      + 0.00001 * cos(q2 + q3) * cos(q3) ...
      + 0.03304 * cos(q2 + q3) * sin(q3) ...
      + 0.03625 * sin(q2 + q3) * cos(q4) ...
      - 0.00001 * sin(q2 + q3) * cos(q6) * sin(q4);
Tq(3) = Tq(3) * 1.0 * 0.4;

Tq(4) = 0.01898 * w4 ...
      + 0.01812 * cos(q4 - q5) * sin(q2 + q3) ...
      - 0.01812 * cos(q4 + q5) * sin(q2 + q3) ...
      + 0.03304 * sin(q2 + q3) * cos(q3);
Tq(4) = Tq(4) * 1.0;

Tq(5) = 0.02783 * w5 ...
      - 0.01812 * cos(q4 - q5) * sin(q2 + q3) ...
      - 0.01812 * cos(q4 + q5) * sin(q2 + q3) ...
      + 0.03625 * cos(q2 + q3) * sin(q5) ...
      + 0.00001 * cos(q2 + q3) * cos(q6) * cos(q5);
Tq(5) = Tq(5) * 1.0 * -0.2;

Tq(6) = 0.02855 * w6 ...
      - 0.00001 * cos(q2 + q3) * sin(q5) * sin(q6);
Tq(6) = Tq(6) * 1.0;
end

function J = jacobian_num(q, P)
% 数值雅可比（6×6）：前三行为线速度（mm/rad），后三行为角速度
T0 = fk_mdh(q, P); p0 = T0(1:3,4); R0 = T0(1:3,1:3);
J = zeros(6, 6); h = 1e-6;
for i = 1:6
    dq = q; dq(i) = dq(i) + h;
    T1 = fk_mdh(dq, P);
    J(1:3, i) = (T1(1:3,4) - p0) / h;
    dR = R0.' * T1(1:3,1:3);
    J(4:6, i) = [dR(3,2) - dR(2,3); dR(1,3) - dR(3,1); dR(2,1) - dR(1,2)] / (2*h);
end
end

function save_fig(fig, path)
exportgraphics(fig, path, 'Resolution', 220, 'BackgroundColor', 'white');
fprintf('  -> %s\n', path);
close(fig);
end
