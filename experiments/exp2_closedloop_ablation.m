function res2 = exp2_closedloop_ablation(cfg, fig_dir)
%EXP2_CLOSEDLOOP_ABLATION Exp 2: Nonlinear 2-DOF AMB Simulink + Stateflow
%   closed-loop comparison across four protocol execution configurations:
%     1) Synchronous waiting (mode 1)
%     2) Prefix post-sample (mode 2)
%     3) Traditional full-period delay Delta = Ts (mode 3)
%     4) Proposed prefix pre-shift + half-period phasic actuation (mode 4)
%
%   Demonstrates the complete causal chain from serial-bus queuing & deadline
%   miss -> command drop / timeout abort -> nonlinear magnetic-bearing touchdown
%   crash, alongside 4-slot one-time material pool inventory verification.

fprintf('\n=== [Exp 2] Four-Configuration Nonlinear Simulink + Stateflow Closed-Loop Ablation ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; sc = cfg.scenario;
rep = protocol_analytics(p.nx, p.nm, p.nu, cfg.fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

Tstop = 3.84; % 160 sampling periods

% 1) Synchronous waiting
r_sync = run_amb_simulink(cfg, rep, struct( ...
    'mode', 1, 'Tstop', Tstop, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'Delta', t.Delta, 'Du', t.Du, 'noise_std', sc.noise_std_mm, 'noise_seed', 2001));

% 2) Prefix post-sample (Eq. preshift-necessary violated -> misses D_u -> abort -> crash)
r_post = run_amb_simulink(cfg, rep, struct( ...
    'mode', 2, 'Tstop', Tstop, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'Delta', t.Delta, 'Du', t.Du, 'noise_std', sc.noise_std_mm, 'noise_seed', 2001));

% 3) Traditional full-period delay (Delta = Ts = 24 ms, Du = 23 ms -> on-time but violent limit cycle)
r_full = run_amb_simulink(cfg, rep, struct( ...
    'mode', 3, 'Tstop', Tstop, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'Delta', t.Ts, 'Du', t.Ts - 1e-3, 'noise_std', sc.noise_std_mm, 'noise_seed', 2001));

% 4) Proposed prefix pre-shift + half-period phasic actuation (Delta = 12 ms, Du = 11 ms)
r_prop = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', Tstop, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'Delta', t.Delta, 'Du', t.Du, 'noise_std', sc.noise_std_mm, 'noise_seed', 2001));

rms_ratio_full_vs_prop = r_full.tail_rms_mm / r_prop.tail_rms_mm;

res2 = struct();
res2.post_lower_bound_ms = rep.post_lower_bound_ms;
res2.post_fails_causal_criterion = rep.post_fails_causal_criterion;
res2.sync_crashed = r_sync.has_crashed;
res2.sync_t_crash_s = r_sync.t_crash_s;
res2.sync_ontime_rate = r_sync.ontime_rate;
res2.sync_aborted = r_sync.has_aborted;

res2.post_crashed = r_post.has_crashed;
res2.post_t_crash_s = r_post.t_crash_s;
res2.post_ontime_rate = r_post.ontime_rate;
res2.post_aborted = r_post.has_aborted;
res2.post_first_lat_ms = r_post.cyc_lat_ms(1);

res2.full_crashed = r_full.has_crashed;
res2.full_ontime_rate = r_full.ontime_rate;
res2.full_tail_rms_mm = r_full.tail_rms_mm;
res2.full_peak_disp_mm = r_full.peak_disp_mm;

res2.prop_crashed = r_prop.has_crashed;
res2.prop_ontime_rate = r_prop.ontime_rate;
res2.prop_max_lat_ms = r_prop.max_lat_ms;
res2.prop_min_margin_ms = r_prop.min_margin_ms;
res2.prop_tail_rms_mm = r_prop.tail_rms_mm;
res2.prop_peak_disp_mm = r_prop.peak_disp_mm;
res2.prop_Kmin = r_prop.Kmin;
res2.prop_pool_underflow = r_prop.pool_underflow;
res2.rms_ratio_full_vs_prop = rms_ratio_full_vs_prop;

fprintf('  [Sync Wait]    ontime=%.1f%%, aborted=%d, crashed=%d (t=%.3f s)\n', ...
    100*r_sync.ontime_rate, r_sync.has_aborted, r_sync.has_crashed, r_sync.t_crash_s);
fprintf('  [Prefix Post]  ontime=%.1f%%, aborted=%d, crashed=%d (t=%.3f s), firstLat=%.2f ms (>= %.1f ms)\n', ...
    100*r_post.ontime_rate, r_post.has_aborted, r_post.has_crashed, r_post.t_crash_s, r_post.cyc_lat_ms(1), t.Du*1e3);
fprintf('  [Full Period]  ontime=%.1f%%, crashed=%d, tailRMS=%.4f mm (%.1fx proposed)\n', ...
    100*r_full.ontime_rate, r_full.has_crashed, r_full.tail_rms_mm, rms_ratio_full_vs_prop);
fprintf('  [Proposed]     ontime=%.1f%%, crashed=%d, tailRMS=%.4f mm, maxLat=%.2f ms (< %.1f ms), Kmin=[%g,%g,%g]\n', ...
    100*r_prop.ontime_rate, r_prop.has_crashed, r_prop.tail_rms_mm, r_prop.max_lat_ms, t.Du*1e3, ...
    r_prop.Kmin(1), r_prop.Kmin(2), r_prop.Kmin(3));

%% Publication-Grade Figure 2: 2x2 Closed-Loop Dynamics, Phase Portrait, Latency & 4-Slot Pool
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Max Axial Displacement max(|x|, |y|) directly showing 2.5 mm Touchdown Crash
ax1 = nexttile(tl, 1); hold(ax1, 'on');
ds = 1:6:numel(r_prop.t);
rad_sync = max(abs(r_sync.xp(ds, [1, 3])), [], 2);
rad_post = max(abs(r_post.xp(ds, [1, 3])), [], 2);
rad_full = max(abs(r_full.xp(ds, [1, 3])), [], 2);
rad_prop = max(abs(r_prop.xp(ds, [1, 3])), [], 2);
plot(ax1, r_sync.t(ds), rad_sync, ':',  'Color', st.c_purple, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('同步等待 (%.2f s 撞壁)', r_sync.t_crash_s));
plot(ax1, r_post.t(ds), rad_post, '-.', 'Color', st.c_red,    'LineWidth', 1.65, ...
    'DisplayName', sprintf('前缀后置 (%.2f s 撞壁)', r_post.t_crash_s));
plot(ax1, r_full.t(ds), rad_full, '-',  'Color', st.c_orange, 'LineWidth', 1.25, ...
    'DisplayName', sprintf('整拍延迟 (RMS=%.3f mm)', r_full.tail_rms_mm));
plot(ax1, r_prop.t(ds), rad_prop, '-',  'Color', st.c_blue,   'LineWidth', 1.8, ...
    'DisplayName', sprintf('前缀前移+半周期 (RMS=%.4f mm)', r_prop.tail_rms_mm));
yline(ax1, p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'DisplayName', '保护轴承碰摩边界 (2.5 mm)');
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 3.2]); ylim(ax1, [0, 2.82]);
xlabel(ax1, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax1, '最大轴向偏移 max(|{\it x}|, |{\it y}|) (mm)', 'FontSize', st.font_size_label);
title(ax1, '(a) 四类执行配置下轴向偏移与撞壁对比', 'FontSize', st.font_size_title);
st.style_legend(legend(ax1, 'Location', 'east'), 'framed');

% Panel (b): X-Y Rotor Orbit (Gyroscopic Coupled Plane)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
rectangle(ax2, 'Position', [-p.r_back, -p.r_back, 2*p.r_back, 2*p.r_back], ...
    'EdgeColor', st.c_gray, 'LineStyle', '--', 'LineWidth', 1.0);
plot(ax2, r_post.xp(ds, 1), r_post.xp(ds, 3), '-.', 'Color', st.c_red,    'LineWidth', 1.7, ...
    'DisplayName', '前缀后置 / 同步等待');
plot(ax2, r_full.xp(ds, 1), r_full.xp(ds, 3), '-',  'Color', st.c_orange, 'LineWidth', 1.05, ...
    'DisplayName', '整拍延迟（极限环）');
plot(ax2, r_prop.xp(ds, 1), r_prop.xp(ds, 3), '-',  'Color', st.c_blue,   'LineWidth', 1.75, ...
    'DisplayName', '前缀前移+半周期');
plot(ax2, sc.x0_nominal(1), sc.x0_nominal(3), 'o', 'MarkerEdgeColor', st.c_dark, 'MarkerFaceColor', 'w', ...
    'MarkerSize', 5.0, 'LineWidth', 1.1, 'DisplayName', '初始偏置 (0.4, -0.3) mm');
st.apply_axes(ax2, 'boxed');
axis(ax2, 'equal');
xlim(ax2, [-2.72, 2.72]); ylim(ax2, [-2.72, 2.72]);
xlabel(ax2, 'X 轴位移 {\it x} (mm)', 'FontSize', st.font_size_label);
ylabel(ax2, 'Y 轴位移 {\it y} (mm)', 'FontSize', st.font_size_label);
title(ax2, '(b) 陀螺耦合 X-Y 平面转子轴心轨迹', 'FontSize', st.font_size_title);
st.style_legend(legend(ax2, 'Location', 'northwest'), 'framed');

% Panel (c): Per-Cycle Command Acceptance Latency t(O_k) - s_k & Strict Deadline D_u
ax3 = nexttile(tl, 3); hold(ax3, 'on');
cyc_idx = 0:(r_prop.n_cycles - 1);
plot(ax3, cyc_idx(1:2), r_sync.cyc_lat_ms(1:2), '^:', 'Color', st.c_purple, 'LineWidth', 1.4, 'MarkerSize', 5.5, ...
    'MarkerFaceColor', st.c_purple, 'DisplayName', sprintf('同步等待 (%.1f ms, 中止)', r_sync.cyc_lat_ms(1)));
plot(ax3, cyc_idx(1:2), r_post.cyc_lat_ms(1:2), 's-.', 'Color', st.c_red,   'LineWidth', 1.4, 'MarkerSize', 5.5, ...
    'MarkerFaceColor', st.c_red, 'DisplayName', sprintf('前缀后置 (%.1f ms, 中止)', r_post.cyc_lat_ms(1)));
plot(ax3, cyc_idx, r_prop.cyc_lat_ms, '-', 'Color', st.c_blue, 'LineWidth', 1.6, ...
    'DisplayName', sprintf('前缀前移 (最大 %.2f ms, 100%%)', r_prop.max_lat_ms));
yline(ax3, t.Du * 1e3, '--', 'Color', st.c_red,   'LineWidth', 1.25, 'DisplayName', sprintf('严格截止 {\\it D}_u = %.0f ms', t.Du * 1e3));
yline(ax3, t.Delta * 1e3, ':', 'Color', st.c_green, 'LineWidth', 1.2, 'DisplayName', sprintf('定相锁存 \\Delta = %.0f ms', t.Delta * 1e3));
st.apply_axes(ax3, 'open');
xlim(ax3, [0, 80]); ylim(ax3, [0, 31.5]);
xlabel(ax3, '控制周期序号 {\it k}', 'FontSize', st.font_size_label);
ylabel(ax3, '命令验收延迟 {\it t}({\it O}_k) - {\it s}_k (ms)', 'FontSize', st.font_size_label);
title(ax3, '(c) 离散事件调度器逐周期验收延迟*', 'FontSize', st.font_size_title);
st.style_legend(legend(ax3, 'Location', 'northeast'), 'clean');

% Panel (d): Four-Slot One-Time Material Pool Event-by-Event Inventory (Proposed Mode)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
idx_zoom = r_prop.t <= 0.36;
t_ms_z = r_prop.t(idx_zoom) * 1e3;
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 1), '-',  'Color', st.c_blue,   'LineWidth', 1.5, ...
    'DisplayName', sprintf('协议节点 ({\\it K}^{min}=%d)', r_prop.Kmin(1)));
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 3), '--', 'Color', st.c_orange, 'LineWidth', 1.35, ...
    'DisplayName', sprintf('计算方二 ({\\it K}^{min}=%d)', r_prop.Kmin(3)));
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 2), ':',  'Color', st.c_green,  'LineWidth', 1.5, ...
    'DisplayName', sprintf('计算方一 ({\\it K}^{min}=%d)', r_prop.Kmin(2)));
yline(ax4, hw.pool_slots, '--', 'Color', st.c_red, 'LineWidth', 1.15, ...
    'DisplayName', sprintf('四槽容量上限 {\\it K}_j = %d', hw.pool_slots));
st.apply_axes(ax4, 'open');
xlim(ax4, [0, 360]); ylim(ax4, [-0.15, 4.9]);
yticks(ax4, 0:4);
xlabel(ax4, '时间 {\it t} (ms)', 'FontSize', st.font_size_label);
ylabel(ax4, '可用一次性材料库存 (槽)', 'FontSize', st.font_size_label);
title(ax4, '(d) 三节点四槽材料池周期检查点可用库存', 'FontSize', st.font_size_title);
st.style_legend(legend(ax4, 'Location', 'north', 'NumColumns', 2), 'clean');

st.save_figure(fig, fig_dir, 'fig2_exp2_closedloop_ablation');
close(fig);
end
