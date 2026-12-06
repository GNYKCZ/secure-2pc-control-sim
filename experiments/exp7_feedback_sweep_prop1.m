function res7 = exp7_feedback_sweep_prop1(cfg, fig_dir)
%EXP7_FEEDBACK_SWEEP_PROP1 Exp 7: Independent 9-resource event-driven scheduler
%   verification of Proposition 1 across dense receipt delay sweep delta in [0, 12] ms.
%
%   NON-CIRCULAR VALIDATION:
%   - Uses src/des_resource_scheduler.m (explicit non-preemptive event dispatcher
%     over 4 STM32F103 MCUs + 5 serial links, containing NO closed-form max(b_i, h+Lambda-Ts)).
%   - Densifies sampling (0.05 ms step) around both the predicted knee (~7.19 ms)
%     and the strict deadline boundary (~10.14 ms).
%   - Reports exact DES plateau, emergent knee, ramp slope, first deadline breach,
%     and the exact blocking task/resource at every sweep point, then drives the
%     nonlinear 2-DOF AMB plant with the DES event trace to verify crash cliff.

fprintf('\n=== [Exp 7] Independent Event-Driven Scheduler Verification of Proposition 1 ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; sc = cfg.scenario;
rep = protocol_analytics(p.nx, p.nm, p.nu, cfg.fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

% Dense sweep grid: coarse 0.5 ms + 0.05 ms dense bands around knee (7.19 ms) & deadline (10.14 ms)
d_coarse = (0.0 : 0.5 : 12.0)';
d_knee   = (6.80 : 0.05 : 7.60)';
d_dead   = (9.80 : 0.05 : 10.60)';
delta_vec_ms = unique(round([d_coarse; d_knee; d_dead], 4));
n_pts = numel(delta_vec_ms);

% Proposition 1 analytical bound from augmented DAG path weights (Eq. feedback-envelope)
h_vec_ms      = t.Delta * 1e3 + hw.receipt_delay_after_latch_ms + delta_vec_ms;
pred_lat_ms   = max(rep.b_online_preshift_ms, h_vec_ms + rep.Lambda_fb_to_O_next_ms - t.Ts * 1e3);
h_knee_ms     = t.Ts * 1e3 + rep.b_online_preshift_ms - rep.Lambda_fb_to_O_next_ms;
delta_knee_ms = h_knee_ms - (t.Delta * 1e3 + hw.receipt_delay_after_latch_ms);
h_max_ms      = t.Ts * 1e3 + t.Du * 1e3 - rep.Lambda_fb_to_O_next_ms;
delta_max_ms  = h_max_ms - (t.Delta * 1e3 + hw.receipt_delay_after_latch_ms);

N_cyc = 60; % 1.44 s per sweep point
jit_amp_ms = 0.5 * hw.jitter_range_us * 1e-3; % +/- 32.5 us (STM32F103 measured 65 us range)

des_det_lat_ms   = NaN(n_pts, 1);
des_jit_lat_ms   = NaN(n_pts, 1);
des_ontime_pct   = zeros(n_pts, 1);
des_crashed      = false(n_pts, 1);
des_tail_rms     = NaN(n_pts, 1);
des_blk_tasks    = cell(n_pts, 1);
des_blk_res      = cell(n_pts, 1);
des_root_trig    = cell(n_pts, 1);

for i = 1:n_pts
    d_ms = delta_vec_ms(i);
    % 1) Deterministic independent 9-resource event-driven run (pure structural check)
    d_det = des_resource_scheduler(cfg, cfg.fp.nw_nominal, d_ms, N_cyc, ...
        struct('jitter_amp_ms', 0.0, 'enable_mat_bg', true));
    % 2) Jittered independent 9-resource event-driven run (+/- 32.5 us Cortex-M3 jitter)
    d_jit = des_resource_scheduler(cfg, cfg.fp.nw_nominal, d_ms, N_cyc, ...
        struct('jitter_amp_ms', jit_amp_ms, 'jitter_seed', 701, 'enable_mat_bg', true));

    des_det_lat_ms(i) = d_det.max_lat_subseq_ms;
    des_jit_lat_ms(i) = d_jit.max_lat_subseq_ms;
    des_ontime_pct(i) = 100.0 * d_jit.ontime_rate;
    des_blk_tasks{i}  = d_det.worst_blocking_task;
    des_blk_res{i}    = d_det.worst_blocking_res;
    des_root_trig{i}  = d_det.worst_root_trigger;

    % Drive nonlinear 2-DOF AMB closed loop with actual DES per-cycle acceptance timestamps
    [crashed_i, tail_rms_i] = eval_amb_with_des_trace(cfg, d_jit.ontime_mask);
    des_crashed(i)  = crashed_i;
    des_tail_rms(i) = tail_rms_i;
end

% Cross-check 3 representative trajectories directly in compiled Simulink (Panel d)
traj_store = struct();
T_sw = 1.44;
traj_store.plateau = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_sw, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'rcpt_delay_ms', hw.receipt_delay_after_latch_ms + 2.0, ...
    'noise_std', sc.noise_std_mm, 'noise_seed', 7001, 'jitter_amp_ms', jit_amp_ms, 'jitter_seed', 701));
traj_store.ramp_ok = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_sw, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'rcpt_delay_ms', hw.receipt_delay_after_latch_ms + 8.5, ...
    'noise_std', sc.noise_std_mm, 'noise_seed', 7001, 'jitter_amp_ms', jit_amp_ms, 'jitter_seed', 701));
traj_store.breach  = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_sw, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'rcpt_delay_ms', hw.receipt_delay_after_latch_ms + 10.5, ...
    'noise_std', sc.noise_std_mm, 'noise_seed', 7001, 'jitter_amp_ms', jit_amp_ms, 'jitter_seed', 701));

% Extract independent DES metrics (plateau, emergent knee, slope, breach, blocking task)
idx_plat = delta_vec_ms <= (delta_knee_ms - 0.15);
idx_ramp = (delta_vec_ms >= (delta_knee_ms + 0.15)) & (delta_vec_ms <= 11.0);

des_plateau_ms      = median(des_det_lat_ms(idx_plat));
plateau_span_ms     = max(des_det_lat_ms(idx_plat)) - min(des_det_lat_ms(idx_plat));
idx_des_knee        = find(des_det_lat_ms > des_plateau_ms + 1e-3, 1, 'first');
des_knee_delta_ms   = delta_vec_ms(idx_des_knee);
knee_blocking_task  = des_blk_tasks{min(idx_des_knee + 1, n_pts)};
knee_exact_blocker  = des_blk_tasks{idx_des_knee};
plateau_blocking_task = des_blk_tasks{1};

poly_ramp = polyfit(delta_vec_ms(idx_ramp), des_det_lat_ms(idx_ramp), 1);
ramp_slope = poly_ramp(1);

% Compare Proposition 1 prediction vs independent DES across nominal DAG-valid regime (delta <= 11.0 ms)
idx_dag_valid = delta_vec_ms <= 11.0;
det_err_ms = abs(des_det_lat_ms(idx_dag_valid) - pred_lat_ms(idx_dag_valid));
jit_err_ms = abs(des_jit_lat_ms(idx_dag_valid) - pred_lat_ms(idx_dag_valid));
max_det_err_ms = max(det_err_ms);
max_jit_err_ms = max(jit_err_ms);

% First deadline breach in deterministic & jittered DES
idx_breach_det = find(des_det_lat_ms >= t.Du * 1e3, 1, 'first');
idx_breach_jit = find(des_crashed, 1, 'first');
breach_det_delta_ms = delta_vec_ms(idx_breach_det);
breach_jit_delta_ms = delta_vec_ms(idx_breach_jit);
breach_blocking_task = des_blk_tasks{idx_breach_det};
breach_blocking_res  = des_blk_res{idx_breach_det};

% Check if CPU_PROT contention occurs at extreme delta > 11.4 ms (beyond DAG non-collision window)
idx_extreme = find(delta_vec_ms >= 11.5, 1, 'first');
extreme_blk_task = des_blk_tasks{idx_extreme};

res7 = struct();
res7.n_sweep_pts = n_pts;
res7.b_online_ms = rep.b_online_preshift_ms;
res7.Lambda_fb_ms = rep.Lambda_fb_to_O_next_ms;
res7.delta_knee_ms = delta_knee_ms;
res7.des_knee_delta_ms = des_knee_delta_ms;
res7.h_knee_ms = h_knee_ms;
res7.delta_max_ms = delta_max_ms;
res7.h_max_ms = h_max_ms;
res7.des_plateau_ms = des_plateau_ms;
res7.plateau_span_ms = plateau_span_ms;
res7.ramp_slope = ramp_slope;
res7.max_det_pred_err_ms = max_det_err_ms;
res7.max_pred_err_ms = max_jit_err_ms;
res7.plateau_blocking_task = plateau_blocking_task;
res7.knee_exact_blocker = knee_exact_blocker;
res7.knee_blocking_task = knee_blocking_task;
res7.breach_blocking_task = breach_blocking_task;
res7.breach_blocking_res = breach_blocking_res;
res7.extreme_blocking_task = extreme_blk_task;
res7.des_first_breach_det_ms = breach_det_delta_ms;
res7.breach_first_delta_ms = breach_jit_delta_ms;
res7.n_feasible_pts = sum(~des_crashed & des_ontime_pct == 100);
res7.n_breach_crashed_pts = sum(des_crashed);
res7.is_independent_des = true;

fprintf('  Dense sweep points = %d (0.05 ms step around knee %.2f ms & deadline %.2f ms)\n', ...
    n_pts, delta_knee_ms, delta_max_ms);
fprintf('  DES Plateau = %.4f ms (span %.4f ms, blocker: %s)\n', ...
    des_plateau_ms, plateau_span_ms, plateau_blocking_task);
fprintf('  Emergent Knee: DES=%.2f ms vs Prop1=%.2f ms (blocker switches -> %s)\n', ...
    des_knee_delta_ms, delta_knee_ms, knee_blocking_task);
fprintf('  DES Ramp Slope = %.4f ms/ms | Max |DES_det - Prop1| = %.4f ms | Max |DES_jit - Prop1| = %.4f ms\n', ...
    ramp_slope, max_det_err_ms, max_jit_err_ms);
fprintf('  First Breach: DES_det=%.2f ms, DES_jit_crash=%.2f ms vs Prop1=%.2f ms (blocker: %s on %s)\n', ...
    breach_det_delta_ms, breach_jit_delta_ms, delta_max_ms, breach_blocking_task, breach_blocking_res);
fprintf('  Extreme delta>=11.5 ms blocker: %s\n', extreme_blk_task);

%% Publication-Grade Figure 7 (2x2, Noto Serif SC, independent DES vs Proposition 1)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Two-Regime Piecewise Envelope (Prop 1 Analytic vs Independent 9-Resource DES)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [0, delta_knee_ms, delta_knee_ms, 0], [6.5, 6.5, 14.8, 14.8], ...
    st.tint_blue, 'FaceAlpha', 0.42, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch(ax1, [delta_knee_ms, delta_max_ms, delta_max_ms, delta_knee_ms], [6.5, 6.5, 14.8, 14.8], ...
    st.tint_amber, 'FaceAlpha', 0.48, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch(ax1, [delta_max_ms, 12.0, 12.0, delta_max_ms], [6.5, 6.5, 14.8, 14.8], ...
    st.tint_red, 'FaceAlpha', 0.55, 'EdgeColor', 'none', 'HandleVisibility', 'off');

plot(ax1, delta_vec_ms, pred_lat_ms, '-', 'Color', st.c_dark, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '命题 3.1 解析界 max({\it b}_i, {\it h}+\Lambda^{fb}-{\it T}_s)');
% Subsample markers cleanly on coarse points + show dense knee/deadline points
idx_ok  = ~des_crashed;
idx_cr  = des_crashed;
plot(ax1, delta_vec_ms(idx_ok), des_jit_lat_ms(idx_ok), 'o', ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', 'w', 'LineWidth', 0.45, 'MarkerSize', 4.3, ...
    'DisplayName', '独立事件调度 DES (存活, 加密扫描)');
plot(ax1, delta_vec_ms(idx_cr), des_jit_lat_ms(idx_cr), 's', ...
    'MarkerFaceColor', st.c_red, 'MarkerEdgeColor', 'w', 'LineWidth', 0.45, 'MarkerSize', 4.3, ...
    'DisplayName', '独立事件调度 DES (超期撞壁)');
yline(ax1, t.Du * 1e3, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.2, ...
    'DisplayName', '严格截止 {\it D}_u = 11 ms');
xline(ax1, delta_knee_ms, ':', 'Color', st.c_purple, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, delta_knee_ms - 0.18, 7.22, sprintf('拐点 \\delta^* = %.2f ms', delta_knee_ms), ...
    'HorizontalAlignment', 'right', 'FontName', st.font_name, 'FontSize', st.font_size_annot, ...
    'Color', st.c_purple);
text(ax1, 3.5, 8.78, '在线主导 (阻塞: UART 测传)', 'HorizontalAlignment', 'center', ...
    'FontName', st.font_name, 'FontSize', 6.9, 'Color', st.c_blue);
text(ax1, 8.65, 13.75, '反馈斜坡', 'HorizontalAlignment', 'center', ...
    'FontName', st.font_name, 'FontSize', 7.0, 'Color', st.c_orange);
text(ax1, 11.1, 13.75, '超期区', 'HorizontalAlignment', 'center', ...
    'FontName', st.font_name, 'FontSize', 7.0, 'Color', st.c_red);
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 12.0]); ylim(ax1, [6.8, 14.3]);
xlabel(ax1, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '下周期命令验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax1, '(a) 独立事件调度 DES 对命题 3.1 两段折线验证*', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'northwest');
st.style_legend(lgd1, 'framed');

% Panel (b): On-Time Delivery Rate & Deadline Margin (showing dense transition)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
yyaxis(ax2, 'left');
% Plot coarse bars + dense step envelope for clean visual readability
[~, ia_c] = intersect(delta_vec_ms, d_coarse);
bar(ax2, delta_vec_ms(ia_c), des_ontime_pct(ia_c), 0.62, 'FaceColor', st.c_green, 'FaceAlpha', 0.35, ...
    'EdgeColor', 'none', 'DisplayName', '按期交付率 (%)');
stairs(ax2, delta_vec_ms, des_ontime_pct, '-', 'Color', [0.00, 0.48, 0.35], 'LineWidth', 1.2, ...
    'DisplayName', '加密扫描按期率阶跃');
ylabel(ax2, '按期交付率 (%)', 'FontSize', st.font_size_label);
ax2.YColor = [0.00, 0.45, 0.33];
ylim(ax2, [0, 118]);

yyaxis(ax2, 'right');
margin_ms = t.Du * 1e3 - des_jit_lat_ms;
plot(ax2, delta_vec_ms, margin_ms, '-', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'DisplayName', 'DES 余量 {\it D}_u - max {\it t}({\it O}_k)');
plot(ax2, delta_vec_ms(ia_c), margin_ms(ia_c), 'd', 'Color', st.c_blue, ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', 'w', 'MarkerSize', 4.3, 'HandleVisibility', 'off');
yline(ax2, 0.0, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.15, ...
    'DisplayName', '零余量临界线 (0 ms)');
ylabel(ax2, '最小交付余量 (ms)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
ylim(ax2, [-2.5, 4.0]);

st.apply_axes(ax2, 'boxed');
xlim(ax2, [-0.4, 12.4]);
xlabel(ax2, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
title(ax2, sprintf('(b) 按期率断崖与余量耗尽 (首超期 %.2f ms)', breach_det_delta_ms), ...
    'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'southwest');
st.style_legend(lgd2, 'framed');

% Panel (c): Closed-Loop Steady-State Precision vs Crash Cliff (Driven by DES Trace)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
plot_rms = des_tail_rms;
plot_rms(des_crashed) = p.r_back;
semilogy(ax3, delta_vec_ms(~des_crashed), plot_rms(~des_crashed), '-', 'Color', st.c_blue, ...
    'LineWidth', st.lw_main, 'HandleVisibility', 'off');
idx_ok_c = intersect(find(~des_crashed), ia_c);
idx_last_ok = find(~des_crashed, 1, 'last');
idx_mk_ok = unique([idx_ok_c; idx_last_ok]);
semilogy(ax3, delta_vec_ms(idx_mk_ok), plot_rms(idx_mk_ok), 'o', 'Color', st.c_blue, ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', 'w', 'MarkerSize', 4.6, ...
    'DisplayName', 'DES 闭环稳态 RMS (稳定悬浮)');
idx_cr_c = intersect(find(des_crashed), ia_c);
idx_first_cr = find(des_crashed, 1, 'first');
idx_mk_cr = unique([idx_first_cr; idx_cr_c]);
semilogy(ax3, delta_vec_ms(idx_mk_cr), plot_rms(idx_mk_cr), 'x', 'Color', st.c_red, ...
    'LineWidth', 1.8, 'MarkerSize', 7.0, 'DisplayName', '超期中止 \rightarrow 2.5 mm 撞壁');
xline(ax3, delta_max_ms, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.2, ...
    'DisplayName', sprintf('命题 3.1 边界 \\delta_{max} = %.2f ms', delta_max_ms));
st.apply_axes(ax3, 'open');
set(ax3, 'YScale', 'log');
xlim(ax3, [0, 12.0]); ylim(ax3, [2e-3, 5.0]);
xlabel(ax3, '回执附加推迟 \delta (ms)', 'FontSize', st.font_size_label);
ylabel(ax3, '稳态位移 RMS / 撞壁边界 (mm)', 'FontSize', st.font_size_label);
title(ax3, '(c) 反馈阻塞向非线性物理崩溃的阶跃传导', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'clean');

% Panel (d): Representative Time-Domain Trajectories Across Three Regimes
ax4 = nexttile(tl, 4); hold(ax4, 'on');
ds = 1:5:numel(traj_store.plateau.t);
plot(ax4, traj_store.plateau.t(ds), max(abs(traj_store.plateau.xp(ds, [1,3])), [], 2), '-', ...
    'Color', st.c_blue, 'LineWidth', st.lw_main + 0.2, 'DisplayName', '\delta = 2.0 ms (平台段, 稳定悬浮)');
plot(ax4, traj_store.ramp_ok.t(ds), max(abs(traj_store.ramp_ok.xp(ds, [1,3])), [], 2), '--', ...
    'Color', st.c_green, 'LineWidth', st.lw_main, 'DisplayName', '\delta = 8.5 ms (斜坡可行段, 重合)');
plot(ax4, traj_store.breach.t(ds),  max(abs(traj_store.breach.xp(ds, [1,3])), [], 2), '-.', ...
    'Color', st.c_red, 'LineWidth', st.lw_main, 'DisplayName', '\delta = 10.5 ms (越界超期 \rightarrow 撞壁)');
yline(ax4, p.r_back, ':', 'Color', st.c_dark, 'LineWidth', st.lw_ref, 'DisplayName', '保护轴承边界 (2.5 mm)');
st.apply_axes(ax4, 'open');
xlim(ax4, [0, 1.0]); ylim(ax4, [0, 2.85]);
xlabel(ax4, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax4, '最大轴向偏移 max(|{\it x}|, |{\it y}|) (mm)', 'FontSize', st.font_size_label);
title(ax4, '(d) 三类反馈推迟工况的非线性时域响应', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'east');
st.style_legend(lgd4, 'clean');

st.save_figure(fig, fig_dir, 'fig7_exp7_feedback_prop1_sweep');
close(fig);
end

function [has_crashed, tail_rms_mm] = eval_amb_with_des_trace(cfg, ontime_mask)
% Evaluate nonlinear 2-DOF AMB closed loop driven directly by the independent DES
% acceptance trace (drop command & hold a_{k-1} on miss; abort on 2 consecutive misses).
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; sc = cfg.scenario;
N = numel(ontime_mask);
rng(7001);
sc_fp = 2^cfg.fp.lf;
C_q  = round(c.C  * sc_fp) / sc_fp;
Dm_q = round(c.Dm * sc_fp) / sc_fp;
As_q = round(c.As * sc_fp) / sc_fp;
Bs_q = round(c.Bs * sc_fp) / sc_fp;

x = sc.x0_nominal;
X = zeros(p.nx, 1);
a_prev = zeros(p.nu, 1);
consec_miss = 0;
aborted = false;
has_crashed = false;
dt = 4e-4;
pos_hist = zeros(N, 2);

for k = 1:N
    pos_hist(k, :) = [x(1), x(3)];
    if max(abs(x([1, 3]))) >= p.r_back
        has_crashed = true;
        break;
    end
    m_k = round(([x(1); x(3)] + sc.noise_std_mm * randn(2, 1)) * sc_fp) / sc_fp;
    X_q = round(X * sc_fp) / sc_fp;
    u_k = C_q * X_q + Dm_q * m_k;
    W_k = round((As_q * X_q + Bs_q * m_k) * sc_fp) / sc_fp;

    if aborted
        a_k = [0; 0];
    elseif ontime_mask(k)
        consec_miss = 0;
        a_k = max(-p.i_max, min(p.i_max, u_k));
    else
        consec_miss = consec_miss + 1;
        if consec_miss >= t.max_consec_miss
            aborted = true;
            a_k = [0; 0];
        else
            a_k = a_prev;
        end
    end

    x = amb_nonlinear_step(x, a_prev, a_k, t.Ts, t.Delta, dt, p);
    if max(abs(x([1, 3]))) >= p.r_back
        has_crashed = true;
        break;
    end
    if ~aborted
        X = W_k + round((c.L * (a_k - u_k)) * sc_fp) / sc_fp;
    end
    a_prev = a_k;
end

if has_crashed
    tail_rms_mm = NaN;
else
    idx_tail = round(0.5 * N):N;
    tail_rms_mm = sqrt(mean(mean(pos_hist(idx_tail, :).^2, 2)));
end
end
