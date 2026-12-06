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
fig = figure('Visible', 'off', 'Position', [70, 60, 1180, 760], 'Color', 'w');
tl = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

% Panel (a): Max Axial Displacement max(|x|, |y|) directly showing 2.5 mm Touchdown Crash
ax1 = nexttile(tl, 1); hold(ax1, 'on');
ds = 1:6:numel(r_prop.t);
rad_sync = max(abs(r_sync.xp(ds, [1, 3])), [], 2);
rad_post = max(abs(r_post.xp(ds, [1, 3])), [], 2);
rad_full = max(abs(r_full.xp(ds, [1, 3])), [], 2);
rad_prop = max(abs(r_prop.xp(ds, [1, 3])), [], 2);
plot(ax1, r_sync.t(ds), rad_sync, ':',  'Color', st.c_purple, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('同步等待 (超时中止\\rightarrow%.2fs撞壁)', r_sync.t_crash_s));
plot(ax1, r_post.t(ds), rad_post, '-.', 'Color', st.c_red,    'LineWidth', 1.9, ...
    'DisplayName', sprintf('前缀后置 (超期丢命令\\rightarrow%.2fs撞壁)', r_post.t_crash_s));
plot(ax1, r_full.t(ds), rad_full, '-',  'Color', st.c_orange, 'LineWidth', 1.4, ...
    'DisplayName', sprintf('整拍延迟 (剧烈极限环 RMS=%.3f mm)', r_full.tail_rms_mm));
plot(ax1, r_prop.t(ds), rad_prop, '-',  'Color', st.c_blue,   'LineWidth', 2.1, ...
    'DisplayName', sprintf('本文前缀前移+半周期 (RMS=%.4f mm)', r_prop.tail_rms_mm));
yline(ax1,  p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.3, 'DisplayName', '保护轴承碰摩硬边界 (2.5 mm)');
st.apply_axes(ax1);
xlim(ax1, [0, 3.2]); ylim(ax1, [0, 2.85]);
xlabel(ax1, '时间 t (s)', 'FontSize', st.font_size_label);
ylabel(ax1, '最大轴向偏移 max(|x|, |y|) (mm)', 'FontSize', st.font_size_label);
title(ax1, '(a) 四类执行配置下非线性 2-DOF AMB 轴向偏移与撞壁对比', 'FontSize', st.font_size_title);
legend(ax1, 'Location', 'east', 'FontSize', 7.8);

% Panel (b): X-Y Rotor Orbit (Gyroscopic Coupled Plane)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
rectangle(ax2, 'Position', [-p.r_back, -p.r_back, 2*p.r_back, 2*p.r_back], ...
    'EdgeColor', st.c_dark, 'LineStyle', '--', 'LineWidth', 1.2);
plot(ax2, r_post.xp(ds, 1), r_post.xp(ds, 3), '-.', 'Color', st.c_red, 'LineWidth', 2.0, ...
    'DisplayName', '前缀后置 / 同步等待 (撞击保护轴承)');
plot(ax2, r_full.xp(ds, 1), r_full.xp(ds, 3), '-',  'Color', st.c_orange, 'LineWidth', 1.2, ...
    'DisplayName', '整拍延迟 (陀螺耦合剧烈极限环)');
plot(ax2, r_prop.xp(ds, 1), r_prop.xp(ds, 3), '-',  'Color', st.c_blue, 'LineWidth', 2.0, ...
    'DisplayName', '本文前缀前移+半周期 (收敛至原点)');
plot(ax2, sc.x0_nominal(1), sc.x0_nominal(3), 'ko', 'MarkerFaceColor', 'w', 'MarkerSize', 6, ...
    'DisplayName', '初始偏置 (0.4, -0.3) mm');
st.apply_axes(ax2);
axis(ax2, 'equal');
xlim(ax2, [-2.75, 2.75]); ylim(ax2, [-2.75, 2.75]);
xlabel(ax2, 'X 轴位移 x (mm)', 'FontSize', st.font_size_label);
ylabel(ax2, 'Y 轴位移 y (mm)', 'FontSize', st.font_size_label);
title(ax2, '(b) 陀螺耦合 X-Y 平面转子轴心轨迹对比', 'FontSize', st.font_size_title);
legend(ax2, 'Location', 'northwest', 'FontSize', 7.6);

% Panel (c): Per-Cycle Command Acceptance Latency t(O_k) - s_k & Strict Deadline D_u
ax3 = nexttile(tl, 3); hold(ax3, 'on');
cyc_idx = 0:(r_prop.n_cycles - 1);
plot(ax3, cyc_idx(1:2), r_sync.cyc_lat_ms(1:2), '^:', 'Color', st.c_purple, 'LineWidth', 1.7, 'MarkerSize', 6, ...
    'DisplayName', sprintf('同步等待 (%.1f ms, 连续超期中止)', r_sync.cyc_lat_ms(1)));
plot(ax3, cyc_idx(1:2), r_post.cyc_lat_ms(1:2), 's-.', 'Color', st.c_red, 'LineWidth', 1.7, 'MarkerSize', 6, ...
    'DisplayName', sprintf('前缀后置 (%.1f ms, 违背式(7)中止)', r_post.cyc_lat_ms(1)));
plot(ax3, cyc_idx, r_prop.cyc_lat_ms, '-', 'Color', st.c_blue, 'LineWidth', 1.7, ...
    'DisplayName', sprintf('本文前缀前移 (最大 %.2f ms, 100%%按期)', r_prop.max_lat_ms));
yline(ax3, t.Du * 1e3, '--', 'Color', st.c_red, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('严格命令验收期限 D_u = %.0f ms', t.Du * 1e3));
yline(ax3, t.Delta * 1e3, ':', 'Color', st.c_green, 'LineWidth', 1.4, ...
    'DisplayName', sprintf('半周期定相锁存点 \\Delta = %.0f ms', t.Delta * 1e3));
st.apply_axes(ax3);
xlim(ax3, [0, 80]); ylim(ax3, [0, 31]);
xlabel(ax3, '控制周期序号 k', 'FontSize', st.font_size_label);
ylabel(ax3, '命令验收延迟 t(O_k) - s_k (ms)', 'FontSize', st.font_size_label);
title(ax3, '(c) 离散事件调度器逐周期命令验收延迟与超期判决*', 'FontSize', st.font_size_title);
legend(ax3, 'Location', 'northeast', 'FontSize', 7.8);

% Panel (d): Four-Slot One-Time Material Pool Event-by-Event Inventory (Proposed Mode)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
idx_zoom = r_prop.t <= 0.36; % First 15 cycles clearly showing interleaved refill/consume
t_ms_z = r_prop.t(idx_zoom) * 1e3;
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 1), '-',  'Color', st.c_blue,   'LineWidth', 1.8, ...
    'DisplayName', sprintf('协议节点可用库存 (K^{min}=%d)', r_prop.Kmin(1)));
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 3), '--', 'Color', st.c_orange, 'LineWidth', 1.6, ...
    'DisplayName', sprintf('计算方二可用库存 (K^{min}=%d)', r_prop.Kmin(3)));
stairs(ax4, t_ms_z, r_prop.inv_vec(idx_zoom, 2), ':',  'Color', st.c_green,  'LineWidth', 1.8, ...
    'DisplayName', sprintf('计算方一可用库存 (K^{min}=%d)', r_prop.Kmin(2)));
yline(ax4, hw.pool_slots, '--', 'Color', st.c_red, 'LineWidth', 1.3, ...
    'DisplayName', sprintf('片上四槽容量上限 K_j = %d', hw.pool_slots));
st.apply_axes(ax4);
xlim(ax4, [0, 360]); ylim(ax4, [-0.2, 4.7]);
yticks(ax4, 0:4);
xlabel(ax4, '时间 t (ms)', 'FontSize', st.font_size_label);
ylabel(ax4, '可用一次性材料库存 (槽)', 'FontSize', st.font_size_label);
title(ax4, '(d) 本文前缀前移配置下三节点四槽材料池逐事件库存', 'FontSize', st.font_size_title);
legend(ax4, 'Location', 'northeast', 'FontSize', 7.8, 'NumColumns', 2);

sgtitle(tl, {'实验2：Simulink/Stateflow 离散事件调度与非线性 2-DOF AMB 闭环联合对照', ...
    '(*调度延迟由确定性串行链路传输与基于 STM32F103 单算子基元的参数化模型联立驱动)'}, ...
    'FontName', st.font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

st.save_figure(fig, fig_dir, 'fig2_exp2_closedloop_ablation');
close(fig);
end
