function res3 = exp3_feedback_and_mc(cfg, fig_dir)
%EXP3_FEEDBACK_AND_MC Exp 3: Quantifying the decisive role of feedback
%   correction L*(a_k - u_k) under large-offset saturation and single-axis
%   actuator bias fault, plus 40-run Monte Carlo under combined non-idealities
%   (sensor noise + Y-channel sampling skew + +/-32.5 us / 65 us p-p compute jitter).

fprintf('\n=== [Exp 3] Feedback Correction ON/OFF & Non-Idealities Monte Carlo ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; sc = cfg.scenario;
rep = protocol_analytics(p.nx, p.nm, p.nu, cfg.fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

%% Part A: Large Initial Condition Saturation (x0 = 1.8 mm, y0 = 0.9 mm)
T_sat = 2.0;
r_sat_on = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_sat, 'x0', sc.x0_saturation, 'X0', sc.x0_saturation, ...
    'fb_enable', 1, 'fault_enable', 0, 'noise_std', 0.0, 'jitter_amp_ms', 0.0));

r_sat_off = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_sat, 'x0', sc.x0_saturation, 'X0', sc.x0_saturation, ...
    'fb_enable', 0, 'fault_enable', 0, 'noise_std', 0.0, 'jitter_amp_ms', 0.0));

%% Part B: Single-Axis 4-Step X-Axis Bias Fault (-2.5 A at k = 20..23)
T_flt = 2.4;
r_flt_on = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_flt, 'x0', sc.x0_fault, 'X0', sc.x0_fault, ...
    'fb_enable', 1, 'fault_enable', 1, 'noise_std', 0.0, 'jitter_amp_ms', 0.0));

r_flt_off = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_flt, 'x0', sc.x0_fault, 'X0', sc.x0_fault, ...
    'fb_enable', 0, 'fault_enable', 1, 'noise_std', 0.0, 'jitter_amp_ms', 0.0));

flt_onset_s = sc.fault_k_start * t.Ts;
flt_crash_after_onset_ms = (r_flt_off.t_crash_s - flt_onset_s) * 1e3;

%% Part C: 40-Run Monte Carlo under Combined Non-Idealities
% Sensor noise (5 um) + Y-channel sampling skew (0.65 ms) + +/-32.5 us (65 us p-p) compute jitter
n_mc = sc.mc_runs;
T_mc = 2.4;
mc_survived = false(n_mc, 1);
mc_ontime_all = false(n_mc, 1);
mc_tail_rms = NaN(n_mc, 1);
mc_max_lat  = NaN(n_mc, 1);
mc_peak_mm  = NaN(n_mc, 1);

% Also test zero-jitter reference (same noise + skew) to prove phasic latch isolates jitter identically!
r_mc_nojit = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_mc, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'fb_enable', 1, 'fault_enable', 1, ...
    'noise_std', sc.noise_std_mm, 'noise_seed', 5001, ...
    'skew_y_s', sc.skew_y_ms * 1e-3, 'jitter_amp_ms', 0.0, 'jitter_seed', 1));

r_mc_withjit = run_amb_simulink(cfg, rep, struct( ...
    'mode', 4, 'Tstop', T_mc, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
    'fb_enable', 1, 'fault_enable', 1, ...
    'noise_std', sc.noise_std_mm, 'noise_seed', 5001, ...
    'skew_y_s', sc.skew_y_ms * 1e-3, 'jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3, 'jitter_seed', 77));

jitter_isolation_max_diff_mm = max(max(abs(r_mc_withjit.xp(:, [1,3]) - r_mc_nojit.xp(:, [1,3]))));

% Store envelope trajectories across MC runs for clean ribbon plot
t_mc_ref = r_mc_withjit.t;
mc_x_all = zeros(numel(t_mc_ref), n_mc);
mc_y_all = zeros(numel(t_mc_ref), n_mc);

for r_i = 1:n_mc
    rr = run_amb_simulink(cfg, rep, struct( ...
        'mode', 4, 'Tstop', T_mc, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
        'fb_enable', 1, 'fault_enable', 1, ...
        'noise_std', sc.noise_std_mm, 'noise_seed', 6000 + 17 * r_i, ...
        'skew_y_s', sc.skew_y_ms * 1e-3, ...
        'jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3, 'jitter_seed', 900 + 31 * r_i));
    mc_survived(r_i)   = ~rr.has_crashed;
    mc_ontime_all(r_i) = (rr.ontime_rate == 1.0);
    mc_tail_rms(r_i)   = rr.tail_rms_mm;
    mc_max_lat(r_i)    = rr.max_lat_ms;
    mc_peak_mm(r_i)    = rr.peak_disp_mm;
    mc_x_all(:, r_i)   = rr.xp(:, 1);
    mc_y_all(:, r_i)   = rr.xp(:, 3);
end

res3 = struct();
res3.sat_on_crashed = r_sat_on.has_crashed;
res3.sat_on_final_rms_mm = r_sat_on.tail_rms_mm;
res3.sat_off_crashed = r_sat_off.has_crashed;
res3.sat_off_t_crash_ms = r_sat_off.t_crash_s * 1e3;

res3.flt_on_crashed = r_flt_on.has_crashed;
res3.flt_on_final_rms_mm = r_flt_on.tail_rms_mm;
res3.flt_off_crashed = r_flt_off.has_crashed;
res3.flt_off_t_crash_after_onset_ms = flt_crash_after_onset_ms;
res3.flt_off_peak_y_mm = max(abs(r_flt_off.xp(:, 3)));

res3.mc_runs = n_mc;
res3.mc_survival_rate = mean(mc_survived);
res3.mc_ontime_all_rate = mean(mc_ontime_all);
res3.mc_tail_rms_mean_mm = mean(mc_tail_rms);
res3.mc_tail_rms_std_mm  = std(mc_tail_rms);
res3.mc_max_lat_overall_ms = max(mc_max_lat);
res3.jitter_isolation_max_diff_mm = jitter_isolation_max_diff_mm;

fprintf('  [Saturation x0=(1.8,0.9)] FB ON crashed=%d (tailRMS=%.4f mm) | FB OFF crashed=%d at %.1f ms\n', ...
    res3.sat_on_crashed, res3.sat_on_final_rms_mm, res3.sat_off_crashed, res3.sat_off_t_crash_ms);
fprintf('  [X-Fault -2.5A x4]        FB ON crashed=%d (tailRMS=%.4f mm) | FB OFF crashed=%d at %.1f ms after onset (peak|y|=%.2f mm)\n', ...
    res3.flt_on_crashed, res3.flt_on_final_rms_mm, res3.flt_off_crashed, res3.flt_off_t_crash_after_onset_ms, res3.flt_off_peak_y_mm);
fprintf('  [Monte Carlo N=%d]        survival=%.1f%%, 100%%-ontime=%.1f%%, tailRMS=%.4f+/-%.4f mm, maxLat=%.3f ms\n', ...
    n_mc, 100*res3.mc_survival_rate, 100*res3.mc_ontime_all_rate, res3.mc_tail_rms_mean_mm, res3.mc_tail_rms_std_mm, res3.mc_max_lat_overall_ms);
fprintf('  [Phasic Jitter Isolation] max|pos(jit) - pos(no-jit)| = %.3e mm\n', jitter_isolation_max_diff_mm);

%% Publication-Grade Figure 3 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Large Initial Condition Saturation (FB ON vs OFF)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
ds_s = 1:5:numel(r_sat_on.t);
plot(ax1, r_sat_on.t(ds_s) * 1e3,  r_sat_on.xp(ds_s, 1),  '-',  'Color', st.c_blue,   'LineWidth', 1.75, 'DisplayName', '开启反馈校正 {\it x}({\it t})');
plot(ax1, r_sat_on.t(ds_s) * 1e3,  r_sat_on.xp(ds_s, 3),  '--', 'Color', st.c_green,  'LineWidth', 1.45, 'DisplayName', '开启反馈校正 {\it y}({\it t})');
plot(ax1, r_sat_off.t(ds_s) * 1e3, r_sat_off.xp(ds_s, 1), '-',  'Color', st.c_red,    'LineWidth', 1.75, ...
    'DisplayName', sprintf('关闭反馈 {\\it x} (%.0f ms 撞壁)', res3.sat_off_t_crash_ms));
plot(ax1, r_sat_off.t(ds_s) * 1e3, r_sat_off.xp(ds_s, 3), ':',  'Color', st.c_orange, 'LineWidth', 1.6, 'DisplayName', '关闭反馈校正 {\it y}({\it t})');
yline(ax1,  p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'DisplayName', '碰摩边界 (\pm2.5 mm)');
yline(ax1, -p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'HandleVisibility', 'off');
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 800]); ylim(ax1, [-1.45, 2.82]);
xlabel(ax1, '时间 {\it t} (ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '转子位移 (mm)', 'FontSize', st.font_size_label);
title(ax1, '(a) 大初值饱和 ({\it x}_0=1.8, {\it y}_0=0.9 mm) 反馈校正对照', 'FontSize', st.font_size_title);
st.style_legend(legend(ax1, 'Location', 'southeast'), 'framed');

% Panel (b): Single-Axis 4-Step X-Bias Fault (Cross-Axis Gyroscopic Collapse when FB OFF)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
ds_f = 1:5:numel(r_flt_on.t);
patch(ax2, [sc.fault_k_start*t.Ts, (sc.fault_k_end+1)*t.Ts, (sc.fault_k_end+1)*t.Ts, sc.fault_k_start*t.Ts]*1e3, ...
    [-2.85, -2.85, 2.85, 2.85], st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.72, ...
    'DisplayName', 'X 轴偏置故障 (-2.5 A, 4 拍)');
plot(ax2, r_flt_on.t(ds_f) * 1e3,  r_flt_on.xp(ds_f, 1),  '-',  'Color', st.c_blue,   'LineWidth', 1.75, 'DisplayName', '开启反馈 {\it x}({\it t})（恢复）');
plot(ax2, r_flt_on.t(ds_f) * 1e3,  r_flt_on.xp(ds_f, 3),  '--', 'Color', st.c_green,  'LineWidth', 1.45, 'DisplayName', '开启反馈 {\it y}({\it t})（抑制）');
plot(ax2, r_flt_off.t(ds_f) * 1e3, r_flt_off.xp(ds_f, 1), '-',  'Color', st.c_red,    'LineWidth', 1.75, ...
    'DisplayName', sprintf('关闭反馈 {\\it x} (%.0f ms 撞壁)', res3.flt_off_t_crash_after_onset_ms));
plot(ax2, r_flt_off.t(ds_f) * 1e3, r_flt_off.xp(ds_f, 3), '-.', 'Color', st.c_orange, 'LineWidth', 1.55, 'DisplayName', '关闭反馈 {\it y}（耦合发散）');
yline(ax2,  p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax2, -p.r_back, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'DisplayName', '碰摩边界 (\pm2.5 mm)');
st.apply_axes(ax2, 'open');
xlim(ax2, [350, 1400]); ylim(ax2, [-2.85, 2.85]);
xlabel(ax2, '时间 {\it t} (ms)', 'FontSize', st.font_size_label);
ylabel(ax2, '转子位移 (mm)', 'FontSize', st.font_size_label);
title(ax2, '(b) X 轴偏置故障下反馈校正对跨轴崩溃的阻断', 'FontSize', st.font_size_title);
st.style_legend(legend(ax2, 'Location', 'northeast'), 'framed');

% Panel (c): 40-Run Monte Carlo Envelope under Noise + Skew + Compute Jitter
ax3 = nexttile(tl, 3); hold(ax3, 'on');
ds = 1:10:numel(t_mc_ref);
t_ds = t_mc_ref(ds);
x_min = min(mc_x_all(ds, :), [], 2); x_max = max(mc_x_all(ds, :), [], 2); x_mean = mean(mc_x_all(ds, :), 2);
y_min = min(mc_y_all(ds, :), [], 2); y_max = max(mc_y_all(ds, :), [], 2); y_mean = mean(mc_y_all(ds, :), 2);

patch(ax3, [sc.fault_k_start*t.Ts, (sc.fault_k_end+1)*t.Ts, (sc.fault_k_end+1)*t.Ts, sc.fault_k_start*t.Ts], ...
    [-0.75, -0.75, 0.75, 0.75], st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.65, ...
    'DisplayName', 'X 轴故障窗');
fill(ax3, [t_ds; flipud(t_ds)], [x_min; flipud(x_max)], st.c_blue,   'FaceAlpha', 0.22, 'EdgeColor', 'none', ...
    'DisplayName', sprintf('X 轴 %d 轮极值包络', n_mc));
fill(ax3, [t_ds; flipud(t_ds)], [y_min; flipud(y_max)], st.c_orange, 'FaceAlpha', 0.22, 'EdgeColor', 'none', ...
    'DisplayName', sprintf('Y 轴 %d 轮极值包络', n_mc));
plot(ax3, t_ds, x_mean, '-', 'Color', st.c_blue,   'LineWidth', 1.65, 'DisplayName', 'X 轴 40 轮均值');
plot(ax3, t_ds, y_mean, '-', 'Color', st.c_orange, 'LineWidth', 1.45, 'DisplayName', 'Y 轴 40 轮均值');
st.apply_axes(ax3, 'open');
xlim(ax3, [0, 2.0]); ylim(ax3, [-0.65, 0.62]);
xlabel(ax3, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax3, '转子位移 (mm)', 'FontSize', st.font_size_label);
title(ax3, sprintf('(c) 噪声+0.65 ms 偏斜+\\pm32.5 \\mus 抖动 %d 轮蒙特卡洛', n_mc), 'FontSize', st.font_size_title);
st.style_legend(legend(ax3, 'Location', 'northeast', 'NumColumns', 2), 'clean');

% Panel (d): Monte Carlo Latency Margin & Tail RMS Distribution
ax4 = nexttile(tl, 4); hold(ax4, 'on');
yyaxis(ax4, 'left');
bar(ax4, 1:n_mc, mc_tail_rms * 1e3, 0.62, 'FaceColor', st.c_blue, 'FaceAlpha', 0.68, 'EdgeColor', 'none', ...
    'DisplayName', '末段位移 RMS (\mum)');
ylabel(ax4, '末段稳态位移 RMS (\mum)', 'FontSize', st.font_size_label);
ax4.YColor = st.c_blue;
ylim(ax4, [0, max(mc_tail_rms*1e3) * 1.80]);

yyaxis(ax4, 'right');
plot(ax4, 1:n_mc, mc_max_lat, 'o-', 'Color', st.c_red, 'LineWidth', 1.2, 'MarkerSize', 3.0, ...
    'MarkerFaceColor', st.c_red, 'DisplayName', '最大验收延迟 (ms)');
yline(ax4, t.Du * 1e3, '--', 'Color', st.c_dark, 'LineWidth', 1.15, ...
    'DisplayName', sprintf('严格期限 {\\it D}_u = %.0f ms', t.Du * 1e3));
ylabel(ax4, '最大命令验收延迟 (ms)', 'FontSize', st.font_size_label);
ax4.YColor = st.c_red;
ylim(ax4, [6.5, 14.5]);

st.apply_axes(ax4, 'boxed');
xlim(ax4, [0.4, n_mc + 0.6]);
xlabel(ax4, '蒙特卡洛试次序号', 'FontSize', st.font_size_label);
if jitter_isolation_max_diff_mm == 0
    title(ax4, sprintf('(d) %d 轮统计稳健性 (定相抖动隔离残差 = 0)', n_mc), 'FontSize', st.font_size_title);
else
    title(ax4, sprintf('(d) %d 轮统计稳健性 (抖动残差 %.1e mm)', n_mc, jitter_isolation_max_diff_mm), ...
        'FontSize', st.font_size_title);
end
st.style_legend(legend(ax4, 'Location', 'north', 'NumColumns', 2), 'clean');

st.save_figure(fig, fig_dir, 'fig3_exp3_feedback_and_mc');
close(fig);
end
