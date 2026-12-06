function res7 = exp7_feedback_sweep_prop1(cfg, fig_dir)
%EXP7_FEEDBACK_SWEEP_PROP1 Exp 7: Complete two-regime Proposition 1 verification
%   via receipt arrival delay sweep delta in [0, 10.5] ms in compiled Simulink.
%
%   Demonstrates the full piecewise envelope F_bar(h) = max{b_i, h + Lambda_fb - Ts}:
%     1) Horizontal online-dominated plateau (h < h*, flat at b_online ~ 8.05 ms)
%     2) Sharp knee transition at h* = Ts + b_online - Lambda_fb
%     3) Unit-slope feedback-dominated ramp (slope = 1.000 ms/ms)
%     4) Strict deadline breach at h_max = Ts + Du - Lambda_fb -> 0% on-time -> AMB crash.
%   Closes the empirical gap noted in the baseline hardware paper where all
%   measured points fell solely on the feedback-dominated ramp.

fprintf('\n=== [Exp 7] Proposition 1 Complete Two-Regime Feedback Delay Sweep ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; sc = cfg.scenario;
rep = protocol_analytics(p.nx, p.nm, p.nu, cfg.fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

delta_vec_ms = (0.0 : 0.5 : 12.0)';
n_pts = numel(delta_vec_ms);

h_vec_ms      = t.Delta * 1e3 + hw.receipt_delay_after_latch_ms + delta_vec_ms;
pred_lat_ms   = max(rep.b_online_preshift_ms, h_vec_ms + rep.Lambda_fb_to_O_next_ms - t.Ts * 1e3);
h_knee_ms     = t.Ts * 1e3 + rep.b_online_preshift_ms - rep.Lambda_fb_to_O_next_ms;
delta_knee_ms = h_knee_ms - (t.Delta * 1e3 + hw.receipt_delay_after_latch_ms);
h_max_ms      = t.Ts * 1e3 + t.Du * 1e3 - rep.Lambda_fb_to_O_next_ms;
delta_max_ms  = h_max_ms - (t.Delta * 1e3 + hw.receipt_delay_after_latch_ms);

sim_max_lat_ms = NaN(n_pts, 1);
sim_ontime_pct = zeros(n_pts, 1);
sim_crashed    = false(n_pts, 1);
sim_tail_rms   = NaN(n_pts, 1);

% Save three representative trajectories (plateau, ramp-feasible, ramp-breach)
traj_store = struct();
T_sw = 1.44; % 60 cycles per sweep point

for i = 1:n_pts
    d_ms = delta_vec_ms(i);
    rr = run_amb_simulink(cfg, rep, struct( ...
        'mode', 4, 'Tstop', T_sw, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
        'rcpt_delay_ms', hw.receipt_delay_after_latch_ms + d_ms, ...
        'noise_std', sc.noise_std_mm, 'noise_seed', 7001, ...
        'jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3, 'jitter_seed', 701));
    sim_max_lat_ms(i) = rr.max_lat_ms;
    sim_ontime_pct(i) = 100.0 * rr.ontime_rate;
    sim_crashed(i)    = rr.has_crashed;
    sim_tail_rms(i)   = rr.tail_rms_mm;

    if abs(d_ms - 2.0)  < 1e-6, traj_store.plateau = rr; end
    if abs(d_ms - 8.5)  < 1e-6, traj_store.ramp_ok = rr; end
    if abs(d_ms - 11.0) < 1e-6, traj_store.breach  = rr; end
end

% Prediction accuracy & slope check on ramp regime
pred_err_ms = abs(sim_max_lat_ms - pred_lat_ms);
max_pred_err_ms = max(pred_err_ms);
idx_plat = delta_vec_ms <= (delta_knee_ms - 0.5);
idx_ramp = delta_vec_ms >= (delta_knee_ms + 0.5);
plateau_span_ms = max(sim_max_lat_ms(idx_plat)) - min(sim_max_lat_ms(idx_plat));
poly_ramp = polyfit(delta_vec_ms(idx_ramp), sim_max_lat_ms(idx_ramp), 1);
ramp_slope = poly_ramp(1);

res7 = struct();
res7.b_online_ms = rep.b_online_preshift_ms;
res7.Lambda_fb_ms = rep.Lambda_fb_to_O_next_ms;
res7.delta_knee_ms = delta_knee_ms;
res7.h_knee_ms = h_knee_ms;
res7.delta_max_ms = delta_max_ms;
res7.h_max_ms = h_max_ms;
res7.max_pred_err_ms = max_pred_err_ms;
res7.plateau_span_ms = plateau_span_ms;
res7.ramp_slope = ramp_slope;
res7.n_feasible_pts = sum(~sim_crashed & sim_ontime_pct == 100);
res7.n_breach_crashed_pts = sum(sim_crashed);
res7.breach_first_delta_ms = delta_vec_ms(find(sim_crashed, 1, 'first'));

fprintf('  Proposition 1 knee: delta*=%.2f ms (h*=%.2f ms) | breach: delta_max=%.2f ms (h_max=%.2f ms)\n', ...
    delta_knee_ms, h_knee_ms, delta_max_ms, h_max_ms);
fprintf('  Plateau span = %.4f ms | Ramp slope = %.4f ms/ms | Max theory-Simulink diff = %.4f ms\n', ...
    plateau_span_ms, ramp_slope, max_pred_err_ms);
fprintf('  Feasible sweep points = %d/%d | First crash at delta = %.1f ms\n', ...
    res7.n_feasible_pts, n_pts, res7.breach_first_delta_ms);

%% Publication-Grade Figure 7 (2x2)
st = plot_style();
fig = figure('Visible', 'off', 'Position', [70, 60, 1180, 750], 'Color', 'w');
tl = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

% Panel (a): Two-Regime Piecewise Envelope (Theory vs Simulink)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [0, delta_knee_ms, delta_knee_ms, 0], [6.5, 6.5, 13.5, 13.5], ...
    st.c_blue, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'DisplayName', '在线主导平台段 (b_i 截平)');
patch(ax1, [delta_knee_ms, delta_max_ms, delta_max_ms, delta_knee_ms], [6.5, 6.5, 13.5, 13.5], ...
    st.c_orange, 'FaceAlpha', 0.10, 'EdgeColor', 'none', 'DisplayName', '反馈主导斜坡段 (斜率=1)');
patch(ax1, [delta_max_ms, 12.0, 12.0, delta_max_ms], [6.5, 6.5, 14.5, 14.5], ...
    st.c_red, 'FaceAlpha', 0.12, 'EdgeColor', 'none', 'DisplayName', '超期失稳撞壁区 (h \geq h_{max})');

plot(ax1, delta_vec_ms, pred_lat_ms, '-', 'Color', st.c_dark, 'LineWidth', 2.2, ...
    'DisplayName', '命题1解析界 max(b_i, h+\Lambda^{fb}-T_s)');
plot(ax1, delta_vec_ms(~sim_crashed), sim_max_lat_ms(~sim_crashed), 'o', ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', st.c_dark, 'MarkerSize', 6, ...
    'DisplayName', 'Simulink 实测最大延迟 (存活)');
plot(ax1, delta_vec_ms(sim_crashed), sim_max_lat_ms(sim_crashed), 's', ...
    'MarkerFaceColor', st.c_red, 'MarkerEdgeColor', st.c_dark, 'MarkerSize', 6, ...
    'DisplayName', 'Simulink 实测延迟 (超期撞壁)');
yline(ax1, t.Du * 1e3, '--', 'Color', st.c_red, 'LineWidth', 1.5, 'DisplayName', '严格截止 D_u = 11 ms');
xline(ax1, delta_knee_ms, ':', 'Color', st.c_purple, 'LineWidth', 1.4, 'HandleVisibility', 'off');
text(ax1, delta_knee_ms + 0.15, 7.1, sprintf('拐点 \\delta^*=%.2f ms', delta_knee_ms), ...
    'FontName', st.font_name, 'FontSize', 8.5, 'Color', st.c_purple, 'FontWeight', 'bold');
st.apply_axes(ax1);
xlim(ax1, [0, 12.0]); ylim(ax1, [6.8, 13.8]);
xlabel(ax1, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '下周期命令验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax1, '(a) 命题1完整两段折线验证 (平台\rightarrow拐点\rightarrow单位斜率爬坡)*', 'FontSize', st.font_size_title);
legend(ax1, 'Location', 'northwest', 'FontSize', 7.3);

% Panel (b): On-Time Delivery Rate & Deadline Margin
ax2 = nexttile(tl, 2); hold(ax2, 'on');
yyaxis(ax2, 'left');
bar(ax2, delta_vec_ms, sim_ontime_pct, 0.65, 'FaceColor', st.c_green, 'FaceAlpha', 0.45, ...
    'EdgeColor', st.c_green, 'DisplayName', '全周期按期交付率 (%)');
ylabel(ax2, '按期交付率 (%)', 'FontSize', st.font_size_label);
ax2.YColor = [0, 0.45, 0.30];
ylim(ax2, [0, 118]);

yyaxis(ax2, 'right');
margin_ms = t.Du * 1e3 - sim_max_lat_ms;
plot(ax2, delta_vec_ms, margin_ms, 'd-', 'Color', st.c_blue, 'LineWidth', 1.8, ...
    'MarkerFaceColor', st.c_blue, 'MarkerSize', 4.5, 'DisplayName', '最小交付余量 D_u - max t(O_k) (ms)');
yline(ax2, 0.0, '--', 'Color', st.c_red, 'LineWidth', 1.4, 'DisplayName', '零余量临界线 (0 ms)');
ylabel(ax2, '最小交付余量 (ms)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
ylim(ax2, [-2.5, 4.0]);

st.apply_axes(ax2);
xlim(ax2, [-0.4, 12.4]);
xlabel(ax2, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
title(ax2, sprintf('(b) 按期交付率断崖跌落与余量耗尽 (\\delta_{max}=%.2f ms)', delta_max_ms), 'FontSize', st.font_size_title);
legend(ax2, 'Location', 'southwest', 'FontSize', 7.8);

% Panel (c): Closed-Loop Steady-State Precision vs Crash Cliff
ax3 = nexttile(tl, 3); hold(ax3, 'on');
plot_rms = sim_tail_rms;
plot_rms(sim_crashed) = p.r_back; % Represent backup bearing crash at 2.5 mm
semilogy(ax3, delta_vec_ms(~sim_crashed), plot_rms(~sim_crashed), 'o-', 'Color', st.c_blue, ...
    'LineWidth', 1.8, 'MarkerFaceColor', st.c_blue, 'MarkerSize', 5.5, 'DisplayName', '闭环稳态尾段 RMS (稳定悬浮)');
semilogy(ax3, delta_vec_ms(sim_crashed), plot_rms(sim_crashed), 'x', 'Color', st.c_red, ...
    'LineWidth', 2.2, 'MarkerSize', 8.5, 'DisplayName', '触发超时中止 \rightarrow 2.5 mm 撞壁');
xline(ax3, delta_max_ms, '--', 'Color', st.c_red, 'LineWidth', 1.4, ...
    'DisplayName', sprintf('命题1可行边界 \\delta_{max}=%.2f ms', delta_max_ms));
st.apply_axes(ax3);
set(ax3, 'YScale', 'log');
xlim(ax3, [0, 12.0]); ylim(ax3, [2e-3, 5.0]);
xlabel(ax3, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
ylabel(ax3, '稳态位移 RMS / 撞壁边界 (mm)', 'FontSize', st.font_size_label);
title(ax3, '(c) 跨周期反馈超期向非线性物理崩溃的传导阶跃', 'FontSize', st.font_size_title);
legend(ax3, 'Location', 'northwest', 'FontSize', 7.8);

% Panel (d): Representative Time-Domain Trajectories Across Three Regimes
ax4 = nexttile(tl, 4); hold(ax4, 'on');
ds = 1:5:numel(traj_store.plateau.t);
plot(ax4, traj_store.plateau.t(ds), max(abs(traj_store.plateau.xp(ds, [1,3])), [], 2), '-', ...
    'Color', st.c_blue, 'LineWidth', 2.2, 'DisplayName', '\delta = 2.0 ms (平台段, 稳定悬浮)');
plot(ax4, traj_store.ramp_ok.t(ds), max(abs(traj_store.ramp_ok.xp(ds, [1,3])), [], 2), '--', ...
    'Color', st.c_green, 'LineWidth', 1.8, 'DisplayName', '\delta = 8.5 ms (斜坡可行段, 与平台段重合)');
plot(ax4, traj_store.breach.t(ds),  max(abs(traj_store.breach.xp(ds, [1,3])), [], 2), '-.', ...
    'Color', st.c_red, 'LineWidth', 2.0, 'DisplayName', '\delta = 11.0 ms (越界超期 \rightarrow 撞壁)');
yline(ax4, p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.2, 'DisplayName', '保护轴承边界 (2.5 mm)');
st.apply_axes(ax4);
xlim(ax4, [0, 1.0]); ylim(ax4, [0, 2.8]);
xlabel(ax4, '时间 t (s)', 'FontSize', st.font_size_label);
ylabel(ax4, '最大轴向偏移 max(|x|, |y|) (mm)', 'FontSize', st.font_size_label);
title(ax4, '(d) 三类反馈推迟典型工况的非线性时域响应', 'FontSize', st.font_size_title);
legend(ax4, 'Location', 'east', 'FontSize', 7.8);

sgtitle(tl, {'实验7：命题1跨周期反馈释放上界完整两段折线验证与超期崩溃传导', ...
    '(*注：调度路径耗时基于 STM32F103 实测单算子基元参数化模型，非新平台板级实测)'}, ...
    'FontName', st.font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

st.save_figure(fig, fig_dir, 'fig7_exp7_feedback_prop1_sweep');
close(fig);
end
