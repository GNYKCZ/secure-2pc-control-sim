function res1 = mcu_exp1_des_prop1_full_regime(cfg, fig_dir)
%MCU_EXP1_DES_PROP1_FULL_REGIME Exp 1: Independent 9-resource discrete-event
%   scheduler verification of Proposition 3.1 on the four-board STM32F103C8T6 +
%   IP570 architecture (T_s = 20 ms, D_u = 9 ms, n_w = 8), directly overlaid
%   with Chapter 4 real hardware measurements!
%
%   Why ONLY simulation can provide this evidence:
%   - In physical four-board STM32 hardware, nominal receipt release h_0 = 10.129 ms
%     already lies to the right of the analytical knee h* = 8.212 ms; hardware sweeps
%     can only add positive hold delay (delta >= 0) on the feedback ramp.
%   - The independent 9-resource DES sweeps h across [6.6, 11.4] ms, revealing the
%     physically unreachable left online plateau, exact blocker handoff knee h*,
%     unit-slope ramp, and deadline cliff, while aligning directly with the measured
%     first-cycle plateau (6.414-6.446 ms) and all 5 hardware sweep points.

fprintf('\n=== [MCU Exp 1] Independent 9-Resource DES Verification of Proposition 3.1 (STM32F103 + IP570) ===\n');
hw = cfg.hw;
t  = cfg.timing;
Du_ms = t.Du * 1e3;

% Dense sweep over receipt release phase h [ms]: coarse 0.2 ms + 0.02 ms around knee & deadline
h_coarse = (6.60 : 0.20 : 11.40)';
h_knee_b = (7.90 : 0.02 : 8.50)';
h_dead_b = (10.50 : 0.02 : 11.10)';
h_hw_pts = hw.meas_h0_ms + hw.meas_delta_us * 1e-3; % exact 5 hardware sweep phases
h_vec_ms = unique(round([h_coarse; h_knee_b; h_dead_b; h_hw_pts], 4));
n_pts    = numel(h_vec_ms);

N_cyc      = 60; % 1.20 s per sweep point
jit_amp_ms = 0.5 * hw.jitter_range_us * 1e-3; % +/- 32.35 us (measured 64.7 us range)

des_det_lat_ms   = NaN(n_pts, 1);
des_jit_lat_ms   = NaN(n_pts, 1);
des_ontime_pct   = zeros(n_pts, 1);
des_ontime_sub   = zeros(n_pts, 1);
des_blk_tasks    = cell(n_pts, 1);
des_blk_res      = cell(n_pts, 1);
des_root_trig    = cell(n_pts, 1);
pred_lat_ms      = NaN(n_pts, 1);

b_online_ref  = NaN;
Lambda_fb_ref = NaN;
h_knee_ref    = NaN;
h_max_ref     = NaN;

for i = 1:n_pts
    h_i = h_vec_ms(i);
    d_det = ip570_des_scheduler(cfg, h_i, N_cyc, struct('jitter_amp_ms', 0.0, 'enable_mat_bg', true));
    d_jit = ip570_des_scheduler(cfg, h_i, N_cyc, struct('jitter_amp_ms', jit_amp_ms, 'jitter_seed', 701, 'enable_mat_bg', true));

    if i == 1
        b_online_ref  = d_det.prop1_b_online_ms;
        Lambda_fb_ref = d_det.prop1_Lambda_fb_ms;
        h_knee_ref    = d_det.prop1_knee_h_ms;
        h_max_ref     = d_det.prop1_max_h_ms;
    end

    des_det_lat_ms(i) = d_det.max_lat_subseq_ms;
    des_jit_lat_ms(i) = d_jit.max_lat_subseq_ms;
    des_ontime_pct(i) = 100.0 * d_det.ontime_rate;
    des_ontime_sub(i) = 100.0 * d_det.ontime_rate_subseq;
    des_blk_tasks{i}  = d_det.worst_blocking_task;
    des_blk_res{i}    = d_det.worst_blocking_res;
    des_root_trig{i}  = d_det.worst_root_trigger;
    pred_lat_ms(i)    = d_det.prop1_pred_ms;
end

% Extract DES structural metrics
idx_plat = h_vec_ms <= (h_knee_ref - 0.10);
idx_ramp = (h_vec_ms >= (h_knee_ref + 0.10)) & (h_vec_ms <= 11.20);

des_plateau_ms  = median(des_det_lat_ms(idx_plat));
plateau_span_ms = max(des_det_lat_ms(idx_plat)) - min(des_det_lat_ms(idx_plat));
idx_des_knee    = find(des_det_lat_ms > des_plateau_ms + 1e-3, 1, 'first');
des_knee_h_ms   = h_vec_ms(idx_des_knee);

poly_ramp  = polyfit(h_vec_ms(idx_ramp), des_det_lat_ms(idx_ramp), 1);
ramp_slope = poly_ramp(1);

idx_valid      = h_vec_ms <= 11.20;
det_err_ms     = abs(des_det_lat_ms(idx_valid) - pred_lat_ms(idx_valid));
jit_err_ms     = abs(des_jit_lat_ms(idx_valid) - pred_lat_ms(idx_valid));
max_det_err_ms = max(det_err_ms);
max_jit_err_ms = max(jit_err_ms);

idx_breach       = find(des_det_lat_ms >= Du_ms, 1, 'first');
des_breach_h_ms  = h_vec_ms(idx_breach);

% Compare DES deterministic predictions directly against the 5 real STM32 hardware points
des_at_hw_ms = interp1(h_vec_ms, des_det_lat_ms, h_hw_pts, 'linear');
hw_vs_des_err_us = abs(hw.meas_max_lat_ms - des_at_hw_ms) * 1e3; % [us]
max_hw_des_err_us = max(hw_vs_des_err_us);

res1 = struct();
res1.n_sweep_pts           = n_pts;
res1.b_online_ms           = b_online_ref;
res1.Lambda_fb_ms          = Lambda_fb_ref;
res1.h_knee_analytic_ms    = h_knee_ref;
res1.h_knee_des_ms         = des_knee_h_ms;
res1.h_max_analytic_ms     = h_max_ref;
res1.h_breach_des_ms       = des_breach_h_ms;
res1.des_plateau_ms        = des_plateau_ms;
res1.plateau_span_ms       = plateau_span_ms;
res1.ramp_slope            = ramp_slope;
res1.max_det_pred_err_ms   = max_det_err_ms;
res1.max_jit_pred_err_ms   = max_jit_err_ms;
res1.plateau_blocker       = des_blk_tasks{1};
res1.ramp_blocker          = des_blk_tasks{idx_breach};
res1.hw_h_pts_ms           = h_hw_pts;
res1.hw_meas_lat_ms        = hw.meas_max_lat_ms;
res1.des_at_hw_ms          = des_at_hw_ms;
res1.max_hw_des_err_us     = max_hw_des_err_us;
res1.hw_first_cycle_band_ms = [hw.meas_first_cycle_min_ms, hw.meas_first_cycle_max_ms];
res1.is_independent_des    = true;

fprintf('  Sweep points = %d across h in [%.2f, %.2f] ms\n', n_pts, h_vec_ms(1), h_vec_ms(end));
fprintf('  DES Plateau = %.4f ms (span %.4f ms, HW 1st-cycle = %.3f-%.3f ms, blocker: %s)\n', ...
    des_plateau_ms, plateau_span_ms, hw.meas_first_cycle_min_ms, hw.meas_first_cycle_max_ms, res1.plateau_blocker);
fprintf('  Knee: DES = %.3f ms vs Prop 3.1 = %.3f ms | Ramp slope = %.5f ms/ms\n', ...
    des_knee_h_ms, h_knee_ref, ramp_slope);
fprintf('  First breach: DES = %.3f ms vs Prop 3.1 = %.3f ms (blocker: %s)\n', ...
    des_breach_h_ms, h_max_ref, res1.ramp_blocker);
fprintf('  Max |DES_det - Prop3.1| = %.4f ms | Max |HW_5pts - DES| = %.1f us\n', ...
    max_det_err_ms, max_hw_des_err_us);

%% Publication-Grade Figure 1 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Full Two-Regime Piecewise Envelope + Real STM32 Hardware Overlay
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [6.5, h_knee_ref, h_knee_ref, 6.5], [5.8, 5.8, 10.2, 10.2], ...
    st.tint_blue, 'FaceAlpha', 0.40, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch(ax1, [h_knee_ref, h_max_ref, h_max_ref, h_knee_ref], [5.8, 5.8, 10.2, 10.2], ...
    st.tint_amber, 'FaceAlpha', 0.45, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch(ax1, [h_max_ref, 11.5, 11.5, h_max_ref], [5.8, 5.8, 10.2, 10.2], ...
    st.tint_red, 'FaceAlpha', 0.50, 'EdgeColor', 'none', 'HandleVisibility', 'off');

plot(ax1, h_vec_ms, pred_lat_ms, '-', 'Color', st.c_dark, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '命题 3.1 解析界');
idx_ok = des_det_lat_ms < Du_ms;
plot(ax1, h_vec_ms(idx_ok),  des_det_lat_ms(idx_ok),  'o', 'MarkerFaceColor', st.c_blue, ...
    'MarkerEdgeColor', 'w', 'LineWidth', 0.4, 'MarkerSize', 3.6, 'DisplayName', '独立 9 资源 DES (按期)');
plot(ax1, h_vec_ms(~idx_ok), des_det_lat_ms(~idx_ok), 's', 'MarkerFaceColor', st.c_red, ...
    'MarkerEdgeColor', 'w', 'LineWidth', 0.4, 'MarkerSize', 3.6, 'DisplayName', '独立 9 资源 DES (超期)');

% Overlay real hardware first-cycle calibration anchor (6.414-6.446 ms) and 5 ramp points
plot(ax1, [6.8, 7.8], [0.5*(hw.meas_first_cycle_min_ms+hw.meas_first_cycle_max_ms), ...
    0.5*(hw.meas_first_cycle_min_ms+hw.meas_first_cycle_max_ms)], '-', 'Color', st.c_green, ...
    'LineWidth', 2.4, 'DisplayName', '首拍标定锚点区间 (6.41–6.45 ms)');
plot(ax1, h_hw_pts, hw.meas_max_lat_ms, 'p', 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'LineWidth', 0.8, 'MarkerSize', 8.5, ...
    'DisplayName', '第 4 章四板实机 5 档推迟点');

yline(ax1, Du_ms, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.15, ...
    'DisplayName', '严格截止 {\it D}_u = 9 ms');
xline(ax1, h_knee_ref, ':', 'Color', st.c_purple, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, h_knee_ref - 0.08, 6.08, sprintf('拐点 {\\it h}^* = %.2f ms', h_knee_ref), ...
    'HorizontalAlignment', 'right', 'FontName', st.font_name, 'FontSize', 7.0, 'Color', st.c_purple);
text(ax1, 7.35, 7.10, '在线平台段', 'HorizontalAlignment', 'center', ...
    'FontName', st.font_name, 'FontSize', 7.1, 'Color', st.c_blue);
text(ax1, 9.85, 7.10, '反馈主导斜坡', 'HorizontalAlignment', 'center', ...
    'FontName', st.font_name, 'FontSize', 7.1, 'Color', st.c_orange);
st.apply_axes(ax1, 'open');
xlim(ax1, [6.5, 11.5]); ylim(ax1, [5.8, 10.1]);
xlabel(ax1, '回执释放相位 {\it h} (ms，相对采样 {\it s}_k)', 'FontSize', st.font_size_label);
ylabel(ax1, '下周期命令验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax1, '(a) 独立 9 资源 DES 全区间相变与四板实机对照', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'northwest');
st.style_legend(lgd1, 'framed');
lgd1.FontSize = 6.3;

% Panel (b): On-Time Rate Cliff & Minimum Delivery Margin
ax2 = nexttile(tl, 2); hold(ax2, 'on');
yyaxis(ax2, 'left');
stairs(ax2, h_vec_ms, des_ontime_pct, '-', 'Color', st.c_green, 'LineWidth', st.lw_main, ...
    'DisplayName', 'DES 全 60 拍按期率 (%)');
stairs(ax2, h_vec_ms, des_ontime_sub, ':', 'Color', [0.00, 0.42, 0.30], 'LineWidth', 1.3, ...
    'DisplayName', 'DES 后续反馈周期按期率 (%)');
plot(ax2, h_hw_pts, 100.0 - hw.meas_miss_pct, 'p', 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'MarkerSize', 7.5, 'DisplayName', '实机 5 档按期率 (%)');
ylabel(ax2, '按期交付率 (%)', 'FontSize', st.font_size_label);
ax2.YColor = [0.00, 0.45, 0.33];
ylim(ax2, [0, 116]);

yyaxis(ax2, 'right');
margin_ms = Du_ms - des_det_lat_ms;
plot(ax2, h_vec_ms, margin_ms, '-', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'DisplayName', '交付余量 {\it D}_u - max {\it t}({\it O}_k)');
yline(ax2, 0.0, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.15, ...
    'DisplayName', '零余量临界线 (0 ms)');
ylabel(ax2, '最小交付余量 (ms)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
ylim(ax2, [-1.2, 3.2]);

st.apply_axes(ax2, 'boxed');
xlim(ax2, [6.5, 11.5]);
xlabel(ax2, '回执释放相位 {\it h} (ms)', 'FontSize', st.font_size_label);
title(ax2, sprintf('(b) 按期率断崖与余量耗尽 (首超期 %.2f ms)', des_breach_h_ms), ...
    'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'southwest');
st.style_legend(lgd2, 'framed');
lgd2.FontSize = 6.4;

% Panel (c): Zoomed Hardware-Ramp Overlay (h in [10.0, 11.3] ms)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
idx_zoom = (h_vec_ms >= 9.90) & (h_vec_ms <= 11.35);
plot(ax3, h_vec_ms(idx_zoom), pred_lat_ms(idx_zoom), '-', 'Color', st.c_dark, ...
    'LineWidth', st.lw_main, 'DisplayName', '命题 3.1 斜坡 (斜率 1.000)');
plot(ax3, h_vec_ms(idx_zoom), des_det_lat_ms(idx_zoom), '--', 'Color', st.c_blue, ...
    'LineWidth', st.lw_main, 'DisplayName', '独立 9 资源 DES 轨迹');
fill(ax3, [h_vec_ms(idx_zoom); flipud(h_vec_ms(idx_zoom))], ...
    [des_det_lat_ms(idx_zoom) - jit_amp_ms; flipud(des_det_lat_ms(idx_zoom) + jit_amp_ms)], ...
    st.c_blue, 'FaceAlpha', 0.16, 'EdgeColor', 'none', 'DisplayName', '\pm32.3 \mus 算术抖动带');
plot(ax3, h_hw_pts, hw.meas_max_lat_ms, 'p', 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'LineWidth', 0.85, 'MarkerSize', 9.0, ...
    'DisplayName', sprintf('四板实机 5 档最大延迟 (偏差\\leq%.0f \\mus)', max_hw_des_err_us));
yline(ax3, Du_ms, '--', 'Color', st.c_red, 'LineWidth', 1.15, 'DisplayName', '严格截止 {\it D}_u = 9 ms');
xline(ax3, h_max_ref, ':', 'Color', st.c_red, 'LineWidth', 1.1, 'HandleVisibility', 'off');
text(ax3, h_max_ref + 0.02, 8.28, sprintf('{\\it h}_{max}=%.3f ms\n(\\delta<653 \\mus)', h_max_ref), ...
    'FontName', st.font_name, 'FontSize', 6.9, 'Color', st.c_red);
st.apply_axes(ax3, 'open');
xlim(ax3, [9.95, 11.30]); ylim(ax3, [8.15, 9.55]);
xlabel(ax3, '回执释放相位 {\it h} = {\it h}_0 + \delta (ms)', 'FontSize', st.font_size_label);
ylabel(ax3, '下周期命令验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax3, '(c) 硬件反馈扫描段局部放大与残差校验', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.4;

% Panel (d): Residual Deviation & Critical Blocker Handoff Across Regimes
ax4 = nexttile(tl, 4); hold(ax4, 'on');
plot(ax4, h_vec_ms(idx_valid), (des_det_lat_ms(idx_valid) - pred_lat_ms(idx_valid)) * 1e3, '-', ...
    'Color', st.c_blue, 'LineWidth', st.lw_main, 'DisplayName', '确定性残差 DES - 命题 3.1 (\mus)');
plot(ax4, h_vec_ms(idx_valid), (des_jit_lat_ms(idx_valid) - pred_lat_ms(idx_valid)) * 1e3, '--', ...
    'Color', st.c_orange, 'LineWidth', st.lw_sub, 'DisplayName', '含 \pm32.3 \mus 抖动残差 (\mus)');
plot(ax4, h_hw_pts, (hw.meas_max_lat_ms - des_at_hw_ms) * 1e3, 'p', ...
    'MarkerFaceColor', st.c_amber, 'MarkerEdgeColor', st.c_dark, 'MarkerSize', 8.0, ...
    'DisplayName', '实机最大值 - DES (\mus)');
yline(ax4, 0.0, ':', 'Color', st.c_dark, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(ax4, h_knee_ref, ':', 'Color', st.c_purple, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax4, 7.35, 19, {'阻塞源: UART_MEAS_P1', '(在线测量发送)'}, 'HorizontalAlignment', 'center', ...
    'Interpreter', 'none', 'FontName', st.font_name, 'FontSize', 6.8, 'Color', st.c_blue, ...
    'BackgroundColor', [1, 1, 1], 'EdgeColor', st.c_light_gray, 'Margin', 2.0);
text(ax4, 9.80, 44, {'阻塞源: PREF_CONFIRM_UART', '(跨周期前缀确认回传)'}, 'HorizontalAlignment', 'center', ...
    'Interpreter', 'none', 'FontName', st.font_name, 'FontSize', 6.8, 'Color', st.c_orange, ...
    'BackgroundColor', [1, 1, 1], 'EdgeColor', st.c_light_gray, 'Margin', 2.0);
st.apply_axes(ax4, 'open');
xlim(ax4, [6.5, 11.2]); ylim(ax4, [-42, 58]);
xlabel(ax4, '回执释放相位 {\it h} (ms)', 'FontSize', st.font_size_label);
ylabel(ax4, '模型与实测残差 (\mus)', 'FontSize', st.font_size_label);
title(ax4, '(d) 全区间残差分布与关键阻塞源切换归因', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'south');
st.style_legend(lgd4, 'framed');
lgd4.FontSize = 6.3;

st.save_figure(fig, fig_dir, 'fig_mcu1_des_prop1_full_regime');
close(fig);
end
