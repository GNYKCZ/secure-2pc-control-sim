function res8 = exp8_roa_and_fault_envelope(cfg, fig_dir)
%EXP8_ROA_AND_FAULT_ENVELOPE Exp 8: Long-Horizon (5.0 s) 2D Region of Attraction
%   (ROA: both non-crash survival AND strict equilibrium-neighborhood recovery)
%   under current saturation, plus 2D Single-Axis Bias Fault Tolerance Envelope
%   comparing Feedback Correction ON vs OFF.
%
%   Equilibrium recovery criterion (pre-specified):
%     Never touches backup bearing (max(|x|,|y|) < 2.5 mm over [0, 5.0] s) AND
%     enters & continuously holds max(|x|,|y|) <= 0.05 mm and max(|vx|,|vy|) <= 0.50 mm/s
%     across the entire final 1.0 s window t in [4.0, 5.0] s.

fprintf('\n=== [Exp 8] Long-Horizon (5.0 s) 2D ROA Recovery & Fault Tolerance Envelope ===\n');
p = cfg.plant; t = cfg.timing; fp = cfg.fp; sc = cfg.scenario;
rep = protocol_analytics(p.nx, p.nm, p.nu, fp.nw_nominal, cfg.hw, t.Ts, t.Delta, t.Du);

%% Part A: 5.0 s Long-Horizon 2D Initial Displacement ROA Scan (25 x 25 = 625 pts)
n_g = 25;
x_lin = linspace(-2.4, 2.4, n_g);
[XG, YG] = meshgrid(x_lin, x_lin);
X0_grid = [XG(:)'; zeros(1, n_g^2); YG(:)'; zeros(1, n_g^2)];

N_cyc_roa   = 209;    % 209 * 24 ms = 5.016 s (> 5.0 s long horizon)
t_hold_start = 4.0;   % Final 1.0 s continuous hold check [4.0, 5.0] s
pos_tol_mm  = 0.05;   % Position equilibrium band [mm]
vel_tol_mms = 0.50;   % Velocity equilibrium band [mm/s]

[surv_on,  ~,       ~, recov_on]  = sim_amb_batch(X0_grid, true,  false, 0, 0, cfg, N_cyc_roa, t_hold_start, pos_tol_mm, vel_tol_mms);
[surv_off, tcr_off, ~, recov_off] = sim_amb_batch(X0_grid, false, false, 0, 0, cfg, N_cyc_roa, t_hold_start, pos_tol_mm, vel_tol_mms);

ROA_on        = reshape(surv_on,   n_g, n_g);
ROA_off       = reshape(surv_off,  n_g, n_g);
ROA_recov_on  = reshape(recov_on,  n_g, n_g);
ROA_recov_off = reshape(recov_off, n_g, n_g);
TCR_off       = reshape(tcr_off * 1e3, n_g, n_g);

roa_on_pct          = 100.0 * mean(surv_on);
roa_off_pct         = 100.0 * mean(surv_off);
roa_expansion_ratio = roa_on_pct / max(roa_off_pct, 1e-6);

roa_recov_on_pct          = 100.0 * mean(recov_on);
roa_recov_off_pct         = 100.0 * mean(recov_off);
roa_recov_expansion_ratio = roa_recov_on_pct / max(roa_recov_off_pct, 1e-6);

% Cross-check key saturation point (1.8, 0.9) mm directly in compiled Simulink over 5.0 s
chk_on  = run_amb_simulink(cfg, rep, struct('mode', 4, 'Tstop', 5.0, 'x0', sc.x0_saturation, 'X0', sc.x0_saturation, 'fb_enable', 1, 'noise_std', 0, 'jitter_amp_ms', 0));
chk_off = run_amb_simulink(cfg, rep, struct('mode', 4, 'Tstop', 5.0, 'x0', sc.x0_saturation, 'X0', sc.x0_saturation, 'fb_enable', 0, 'noise_std', 0, 'jitter_amp_ms', 0));
[b_on,  ~, ~, br_on]  = sim_amb_batch(sc.x0_saturation, true,  false, 0, 0, cfg, N_cyc_roa, t_hold_start, pos_tol_mm, vel_tol_mms);
[b_off, ~, ~, br_off] = sim_amb_batch(sc.x0_saturation, false, false, 0, 0, cfg, N_cyc_roa, t_hold_start, pos_tol_mm, vel_tol_mms);
idx_hold_sim = chk_on.t >= t_hold_start;
sim_recov_on = (~chk_on.has_crashed) && ...
    all(max(abs(chk_on.xp(idx_hold_sim, [1, 3])), [], 2) <= pos_tol_mm) && ...
    all(max(abs(chk_on.xp(idx_hold_sim, [2, 4])), [], 2) <= vel_tol_mms);
simulink_roa_match = ((~chk_on.has_crashed) == b_on) && ((~chk_off.has_crashed) == b_off) && ...
    (sim_recov_on == br_on) && (~chk_off.has_crashed == br_off);

%% Part B: 2D Single-Axis X-Bias Fault Tolerance Envelope (13 biases x 10 durations = 130 pts)
bias_vec = linspace(0.5, 3.5, 13);   % Fault magnitude |bias_x| [A]
dur_vec  = 1:10;                     % Fault duration [cycles]
[BG, DG] = meshgrid(bias_vec, dur_vec);
n_f = numel(BG);
surv_f_on  = false(n_f, 1);
surv_f_off = false(n_f, 1);
peaky_on   = zeros(n_f, 1);
peaky_off  = zeros(n_f, 1);

for d_idx = 1:numel(dur_vec)
    dur_k = dur_vec(d_idx);
    X0_f = repmat(sc.x0_fault, 1, numel(bias_vec));
    [s1, ~, py1, ~] = sim_amb_batch(X0_f, true,  true, -bias_vec, dur_k, cfg, 90, 1.5, pos_tol_mm, vel_tol_mms);
    [s0, ~, py0, ~] = sim_amb_batch(X0_f, false, true, -bias_vec, dur_k, cfg, 90, 1.5, pos_tol_mm, vel_tol_mms);
    row_inds = sub2ind(size(BG), repmat(d_idx, 1, numel(bias_vec)), 1:numel(bias_vec));
    surv_f_on(row_inds)  = s1;
    surv_f_off(row_inds) = s0;
    peaky_on(row_inds)   = py1;
    peaky_off(row_inds)  = py0;
end

F_on  = reshape(surv_f_on,  size(BG));
F_off = reshape(surv_f_off, size(BG));
PY_off = reshape(peaky_off, size(BG));

fault_on_pct  = 100.0 * mean(surv_f_on);
fault_off_pct = 100.0 * mean(surv_f_off);
fault_expansion_ratio = fault_on_pct / max(fault_off_pct, 1e-6);

res8 = struct();
res8.roa_grid_size = n_g;
res8.roa_horizon_s = N_cyc_roa * t.Ts;
res8.recov_pos_tol_mm = pos_tol_mm;
res8.recov_vel_tol_mm_s = vel_tol_mms;
res8.recov_hold_window_s = 1.0;
res8.roa_on_pct = roa_on_pct;
res8.roa_off_pct = roa_off_pct;
res8.roa_expansion_ratio = roa_expansion_ratio;
res8.roa_recov_on_pct = roa_recov_on_pct;
res8.roa_recov_off_pct = roa_recov_off_pct;
res8.roa_recov_expansion_ratio = roa_recov_expansion_ratio;
res8.fb_on_surv_not_recov_cnt = sum(surv_on & ~recov_on);
res8.fb_off_surv_not_recov_cnt = sum(surv_off & ~recov_off);
res8.simulink_spotcheck_match = simulink_roa_match;
res8.fault_on_pct = fault_on_pct;
res8.fault_off_pct = fault_off_pct;
res8.fault_expansion_ratio = fault_expansion_ratio;

fprintf('  5.0 s 2D ROA Non-Crash (25x25):  FB ON = %.1f%% vs FB OFF = %.1f%% (%.2fx area)\n', ...
    roa_on_pct, roa_off_pct, roa_expansion_ratio);
fprintf('  5.0 s 2D Equilibrium Recovery:   FB ON = %.1f%% vs FB OFF = %.1f%% (%.2fx area; non-conv: ON=%d, OFF=%d)\n', ...
    roa_recov_on_pct, roa_recov_off_pct, roa_recov_expansion_ratio, ...
    res8.fb_on_surv_not_recov_cnt, res8.fb_off_surv_not_recov_cnt);
fprintf('  2D X-Fault Envelope (0.5-3.5 A x 1-10 cyc): FB ON = %.1f%% vs FB OFF = %.1f%% (%.2fx area)\n', ...
    fault_on_pct, fault_off_pct, fault_expansion_ratio);
fprintf('  5.0 s Simulink spot-check agreement = %d\n', simulink_roa_match);

%% Publication-Grade Figure 8 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): 5.0 s 2D ROA Comparison (Non-Crash Survival + Equilibrium Recovery)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
if all(ROA_on(:))
    patch(ax1, [-2.4, 2.4, 2.4, -2.4], [-2.4, -2.4, 2.4, 2.4], st.c_blue, ...
        'FaceAlpha', 0.20, 'EdgeColor', st.c_blue, 'LineWidth', st.lw_main, ...
        'DisplayName', sprintf('开启反馈: 未撞壁 %.1f%% / 恢复 %.1f%%', roa_on_pct, roa_recov_on_pct));
else
    contourf(ax1, XG, YG, double(ROA_on), [0.5, 1.5], 'LineColor', st.c_blue, 'LineWidth', st.lw_main, ...
        'FaceColor', st.c_blue, 'FaceAlpha', 0.20, ...
        'DisplayName', sprintf('开启反馈: 未撞壁 %.1f%% / 恢复 %.1f%%', roa_on_pct, roa_recov_on_pct));
end
if ~isequal(ROA_on, ROA_recov_on) && ~all(ROA_recov_on(:)) && any(ROA_recov_on(:))
    contour(ax1, XG, YG, double(ROA_recov_on), [0.5, 0.5], 'LineColor', st.c_green, 'LineStyle', ':', 'LineWidth', 1.6, ...
        'DisplayName', '开启反馈 5 s 平衡恢复边界');
end
contourf(ax1, XG, YG, double(ROA_off), [0.5, 1.5], 'LineColor', st.c_red, 'LineStyle', '--', 'LineWidth', st.lw_main, ...
    'FaceColor', st.c_red, 'FaceAlpha', 0.24, ...
    'DisplayName', sprintf('关闭反馈: 未撞壁 %.1f%% / 恢复 %.1f%%', roa_off_pct, roa_recov_off_pct));
if ~isequal(ROA_off, ROA_recov_off) && any(ROA_recov_off(:))
    contour(ax1, XG, YG, double(ROA_recov_off), [0.5, 0.5], 'LineColor', st.c_dark, 'LineStyle', '-.', 'LineWidth', 1.4, ...
        'DisplayName', '关闭反馈 5 s 平衡恢复边界');
end
rectangle(ax1, 'Position', [-2.5, -2.5, 5.0, 5.0], 'EdgeColor', st.c_dark, 'LineStyle', ':', 'LineWidth', st.lw_ref);
plot(ax1, 1.8, 0.9, 'p', 'MarkerSize', 9.5, 'MarkerFaceColor', st.c_amber, 'MarkerEdgeColor', st.c_dark, ...
    'LineWidth', 0.7, 'DisplayName', '实验 3 饱和点 (1.8, 0.9) mm');
st.apply_axes(ax1, 'boxed');
axis(ax1, 'equal'); xlim(ax1, [-2.58, 2.58]); ylim(ax1, [-2.58, 2.58]);
xlabel(ax1, '初始 X 偏移 {\it x}_0 (mm)', 'FontSize', st.font_size_label);
ylabel(ax1, '初始 Y 偏移 {\it y}_0 (mm)', 'FontSize', st.font_size_label);
title(ax1, sprintf('(a) 零初速二维截面 (5 s 窗) 恢复率对比 (%.2f 倍)', roa_recov_expansion_ratio), ...
    'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'southwest');
st.style_legend(lgd1, 'framed');
lgd1.FontSize = 6.6;

% Panel (b): FB OFF Crash Time Heatmap across 2D Initial Offset Grid
ax2 = nexttile(tl, 2); hold(ax2, 'on');
TCR_plot = TCR_off;
TCR_plot(ROA_off) = NaN;
h_im = imagesc(ax2, x_lin, x_lin, TCR_plot);
set(ax2, 'YDir', 'normal');
set(h_im, 'AlphaData', ~isnan(TCR_plot));
colormap(ax2, flipud(st.cmap_crest()));
cb = colorbar(ax2);
st.style_colorbar(cb, '关闭反馈撞壁时间 (ms)');
contour(ax2, XG, YG, double(ROA_off), [0.5, 0.5], 'LineColor', st.c_dark, 'LineWidth', 1.5);
if ~all(ROA_on(:))
    contour(ax2, XG, YG, double(ROA_on), [0.5, 0.5], 'LineColor', st.c_red, 'LineStyle', '--', 'LineWidth', 1.7);
end
text(ax2, 0, 0, {'FB OFF', '收敛区'}, 'HorizontalAlignment', 'center', 'FontName', st.font_name, ...
    'FontSize', st.font_size_annot, 'Color', st.c_dark);
st.apply_axes(ax2, 'boxed');
ax2.XGrid = 'off'; ax2.YGrid = 'off';
axis(ax2, 'equal'); xlim(ax2, [-2.45, 2.45]); ylim(ax2, [-2.45, 2.45]);
xlabel(ax2, '初始 X 偏移 {\it x}_0 (mm)', 'FontSize', st.font_size_label);
ylabel(ax2, '初始 Y 偏移 {\it y}_0 (mm)', 'FontSize', st.font_size_label);
title(ax2, '(b) 关闭反馈撞壁时间 (红虚线为开启边界)', 'FontSize', st.font_size_title);

% Panel (c): 2D X-Axis Fault Tolerance Envelope (Magnitude x Duration)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
if all(F_on(:))
    patch(ax3, [0.5, 3.5, 3.5, 0.5], [1, 1, 10, 10], st.c_blue, ...
        'FaceAlpha', 0.22, 'EdgeColor', st.c_blue, 'LineWidth', st.lw_main, ...
        'DisplayName', sprintf('开启反馈校正安全恢复区 (%.1f%%)', fault_on_pct));
else
    contourf(ax3, BG, DG, double(F_on), [0.5, 1.5], 'LineColor', st.c_blue, 'LineWidth', st.lw_main, ...
        'FaceColor', st.c_blue, 'FaceAlpha', 0.22, 'DisplayName', sprintf('开启反馈校正安全恢复区 (%.1f%%)', fault_on_pct));
end
contourf(ax3, BG, DG, double(F_off), [0.5, 1.5], 'LineColor', st.c_red, 'LineStyle', '--', 'LineWidth', st.lw_main, ...
    'FaceColor', st.c_red, 'FaceAlpha', 0.28, 'DisplayName', sprintf('关闭反馈校正安全恢复区 (%.1f%%)', fault_off_pct));
plot(ax3, 2.5, 4, 'p', 'MarkerSize', 9.5, 'MarkerFaceColor', st.c_amber, 'MarkerEdgeColor', st.c_dark, ...
    'LineWidth', 0.7, 'DisplayName', '实验 3 故障点 (2.5 A, 4 拍)');
st.apply_axes(ax3, 'boxed');
xlim(ax3, [0.5, 3.5]); ylim(ax3, [1, 10]);
yticks(ax3, [1, 2, 4, 6, 8, 10]);
xlabel(ax3, 'X 轴偏置故障幅值 |{\it i}_{fault}| (A)', 'FontSize', st.font_size_label);
ylabel(ax3, '故障持续周期数 {\it N}_{fault} (拍)', 'FontSize', st.font_size_label);
title(ax3, sprintf('(c) X 轴单通道故障容忍相图 (覆盖率提升 %.2f 倍)', fault_expansion_ratio), ...
    'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northeast');
st.style_legend(lgd3, 'framed');

% Panel (d): Cross-Axis Peak Y-Displacement Under X-Fault when FB OFF
ax4 = nexttile(tl, 4); hold(ax4, 'on');
imagesc(ax4, bias_vec, dur_vec, PY_off);
set(ax4, 'YDir', 'normal');
colormap(ax4, st.cmap_rocket_r());
cb2 = colorbar(ax4);
st.style_colorbar(cb2, '关闭反馈跨轴峰值 max|{\it y}| (mm)');
clim(ax4, [0, 2.5]);
contour(ax4, BG, DG, double(F_off), [0.5, 0.5], 'LineColor', st.c_dark, 'LineWidth', 1.7);
if ~all(F_on(:))
    contour(ax4, BG, DG, double(F_on), [0.5, 0.5], 'LineColor', 'w', 'LineStyle', '--', 'LineWidth', 1.8);
end
text(ax4, 1.05, 2.3, {'FB OFF', '安全区'}, 'HorizontalAlignment', 'center', 'FontName', st.font_name, ...
    'FontSize', st.font_size_annot, 'Color', st.c_dark);
text(ax4, 2.78, 7.6, {'跨轴陀螺耦合', '发散撞壁区'}, 'HorizontalAlignment', 'center', 'FontName', st.font_name, ...
    'FontSize', st.font_size_annot, 'Color', 'w');
st.apply_axes(ax4, 'boxed');
ax4.XGrid = 'off'; ax4.YGrid = 'off';
xlim(ax4, [0.5, 3.5]); ylim(ax4, [1, 10]);
yticks(ax4, [1, 2, 4, 6, 8, 10]);
xlabel(ax4, 'X 轴偏置故障幅值 |{\it i}_{fault}| (A)', 'FontSize', st.font_size_label);
ylabel(ax4, '故障持续周期数 {\it N}_{fault} (拍)', 'FontSize', st.font_size_label);
title(ax4, '(d) 关闭反馈下 X 故障跨轴传播热图', 'FontSize', st.font_size_title);

st.save_figure(fig, fig_dir, 'fig8_exp8_roa_and_fault_envelope');
close(fig);
end

function [survived, t_crash, peak_y, recovered] = sim_amb_batch(X0_mat, fb_on, do_fault, bias_row, dur_cycles, cfg, N_cyc, t_hold_start, pos_tol, vel_tol)
% Vectorized high-accuracy RK4 batch simulator with exact Q25 staged controller
% and continuous equilibrium-band recovery check over [t_hold_start, N_cyc*Ts].
p = cfg.plant; t = cfg.timing; c = cfg.ctrl;
sc_fp = 2^cfg.fp.lf;
C_q  = round(c.C  * sc_fp) / sc_fp;
Dm_q = round(c.Dm * sc_fp) / sc_fp;
As_q = round(c.As * sc_fp) / sc_fp;
Bs_q = round(c.Bs * sc_fp) / sc_fp;
L_q  = c.L;

M = size(X0_mat, 2);
x = X0_mat;
X = X0_mat;
a_prev = zeros(2, M);
survived     = true(1, M);
in_band_hold = true(1, M);
t_crash      = NaN(1, M);
peak_y       = abs(x(3, :));

dt = 4e-4;
n1 = round(t.Delta / dt);
n2 = round((t.Ts - t.Delta) / dt);
k_f1 = 10;
k_f2 = k_f1 + dur_cycles - 1;

for k = 0:(N_cyc - 1)
    if ~any(survived), break; end
    m_k = round([x(1, :); x(3, :)] * sc_fp) / sc_fp;
    X_q = round(X * sc_fp) / sc_fp;
    u_k = C_q * X_q + Dm_q * m_k;
    W_k = round((As_q * X_q + Bs_q * m_k) * sc_fp) / sc_fp;

    a_cmd = u_k;
    if do_fault && k >= k_f1 && k <= k_f2
        a_cmd(1, :) = a_cmd(1, :) + bias_row;
    end
    a_k = max(-p.i_max, min(p.i_max, a_cmd));

    for s = 1:n1
        t_now = k * t.Ts + s * dt;
        x = rk4_vec(x, a_prev, dt, p, survived);
        peak_y = max(peak_y, abs(x(3, :)));
        newly_hit = survived & (max(abs(x([1, 3], :)), [], 1) >= p.r_back);
        if any(newly_hit)
            survived(newly_hit) = false;
            t_crash(newly_hit)  = t_now;
        end
        if t_now >= t_hold_start
            in_band_hold = in_band_hold & ...
                (max(abs(x([1, 3], :)), [], 1) <= pos_tol) & ...
                (max(abs(x([2, 4], :)), [], 1) <= vel_tol);
        end
    end
    for s = 1:n2
        t_now = k * t.Ts + t.Delta + s * dt;
        x = rk4_vec(x, a_k, dt, p, survived);
        peak_y = max(peak_y, abs(x(3, :)));
        newly_hit = survived & (max(abs(x([1, 3], :)), [], 1) >= p.r_back);
        if any(newly_hit)
            survived(newly_hit) = false;
            t_crash(newly_hit)  = t_now;
        end
        if t_now >= t_hold_start
            in_band_hold = in_band_hold & ...
                (max(abs(x([1, 3], :)), [], 1) <= pos_tol) & ...
                (max(abs(x([2, 4], :)), [], 1) <= vel_tol);
        end
    end

    if fb_on
        X = W_k + round((L_q * (a_k - u_k)) * sc_fp) / sc_fp;
    else
        X = W_k;
    end
    a_prev = a_k;
end
peak_y = min(peak_y, p.r_back);
recovered = survived & in_band_hold;
end

function xn = rk4_vec(x, a, dt, p, active)
xn = x;
if ~any(active), return; end
xa = x(:, active); aa = a(:, active);
k1 = amb_ode_vec(xa, aa, p);
k2 = amb_ode_vec(xa + 0.5*dt*k1, aa, p);
k3 = amb_ode_vec(xa + 0.5*dt*k2, aa, p);
k4 = amb_ode_vec(xa + dt*k3, aa, p);
xn(:, active) = xa + (dt/6.0) * (k1 + 2*k2 + 2*k3 + k4);
end

function dx = amb_ode_vec(x, a, p)
px = x(1, :); vx = x(2, :); py = x(3, :); vy = x(4, :);
ix = a(1, :); iy = a(2, :);
gxp = max(0.1, p.g0 - px); gxm = max(0.1, p.g0 + px);
gyp = max(0.1, p.g0 - py); gym = max(0.1, p.g0 + py);
ax = p.Kem_over_m .* ((p.I0 + ix).^2 ./ (gxp.^2) - (p.I0 - ix).^2 ./ (gxm.^2)) - p.d0 .* vx + p.Omega_g .* vy;
ay = p.Kem_over_m .* ((p.I0 + iy).^2 ./ (gyp.^2) - (p.I0 - iy).^2 ./ (gym.^2)) - p.d0 .* vy - p.Omega_g .* vx;
dx = [vx; ax; vy; ay];
end
