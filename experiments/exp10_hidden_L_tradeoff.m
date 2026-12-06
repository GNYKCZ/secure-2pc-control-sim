function res10 = exp10_hidden_L_tradeoff(cfg, fig_dir)
%EXP10_HIDDEN_L_TRADEOFF Exp 10: Quantitative privacy vs real-time trade-off
%   between Variant 1 (Client-held feedback gain L, 6x6 main matrix, Eq. staged-state)
%   and Variant 2 (Fully hidden L via receipt-absorbing prefix, 6x8 main matrix,
%   paper Sec. 3.1 lines 58-65).
%
%   Verifies exact 0-LSB F_{2^191-19} (Q25) 2PC algebraic equivalence for Variant 2,
%   closed-loop tracking agreement under saturation & X-axis bias fault, zero online
%   suffix latency penalty, and Proposition 1 feedback boundary shift.

import java.math.BigInteger;

fprintf('\n=== [Exp 10] Privacy vs Real-Time Trade-Off: Client-Held L (6x6) vs Hidden-L Absorbed Prefix (6x8) ===\n');
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; fp = cfg.fp; hw = cfg.hw; sc = cfg.scenario;
nx = p.nx; nm = p.nm; nu = p.nu; nr = p.nr;
lf = fp.lf;
scale_u = 2^(2 * lf);
scale_x = 2^lf;

%% 1. Construct Variant 2 (Fully Hidden L via Receipt-Absorbing Prefix, Sec. 3.1)
%   [u_k; X'_{k+1}] = [C, C*L; A, A*L] * [X'_k; a_{k-1}] + [D_m; B_m] * m_k
%   where X_k = X'_k + L*a_{k-1}, X'_0 = X_0, a_{-1} = 0.
Mx_v2 = [c.C, c.C * c.L; c.A, c.A * c.L]; % 6 x 6 state-prefix column block (nx_ext = nx + nu = 6)
Mm_v2 = [c.Dm; c.Bm];                     % 6 x 2 measurement-suffix block (UNCHANGED!)
nx_ext = nx + nu;

By_bits_v1 = fp.ell_c + 27 + ceil(log2(p.nd));
ell_c_v2   = ceil(log2(max(abs([Mx_v2(:); Mm_v2(:)])) * 2^lf));
By_bits_v2 = ell_c_v2 + 27 + ceil(log2(nx_ext + nm));
core1 = secure_2pc_core(fp.b_nominal, fp.c_nominal, lf, fp.kappa, 202610, By_bits_v1);
core2 = secure_2pc_core(fp.b_nominal, fp.c_nominal, lf, fp.kappa, 202611, By_bits_v2);

% Encode & secret-share Variant 1 and Variant 2 matrices
Mx1_fp = core1.encode_double_mat(c.Mx);   Mm1_fp = core1.encode_double_mat(c.Mm);
[Mx1_s1, Mx1_s2] = core1.share_mat(Mx1_fp); [Mm1_s1, Mm1_s2] = core1.share_mat(Mm1_fp);

Mx2_fp = core2.encode_double_mat(Mx_v2);  Mm2_fp = core2.encode_double_mat(Mm_v2);
Mx2_int = core2.decode_signed_mat(Mx2_fp); Mm2_int = core2.decode_signed_mat(Mm2_fp);
[Mx2_s1, Mx2_s2] = core2.share_mat(Mx2_fp); [Mm2_s1, Mm2_s2] = core2.share_mat(Mm2_fp);

%% 2. Run 80 Closed-Loop Cycles (with X-axis fault at k=20..23 so a_k ~= u_k!)
N = 80;
dt_rk4 = 2e-4;
x_v1 = sc.x0_nominal; x_v2 = sc.x0_nominal; x_dbl = sc.x0_nominal;
X_dbl = zeros(nx, 1);

% Variant 1 initial state shares (nx = 4)
X1_int = cell(nx, 1);
for j = 1:nx, X1_int{j, 1} = BigInteger.ZERO; end
[X1_s1, X1_s2] = core1.share_mat(core1.encode_int_mat(X1_int));

% Variant 2 initial augmented prefix input shares [X'_0; a_{-1}] (nx_ext = 6)
Xp_int_pl = cell(nx, 1);
for j = 1:nx, Xp_int_pl{j, 1} = BigInteger.ZERO; end
[Xp_s1, Xp_s2] = core2.share_mat(core2.encode_int_mat(Xp_int_pl));

a_prev_v1 = zeros(nu, 1); a_prev_v2 = zeros(nu, 1); a_prev_dbl = zeros(nu, 1);
a_prev_int_v2 = cell(nu, 1);
for j = 1:nu, a_prev_int_v2{j, 1} = BigInteger.ZERO; end
[ap_s1, ap_s2] = core2.share_mat(core2.encode_int_mat(a_prev_int_v2));

t_vec = (0:N-1)' * t.Ts;
pos_v1 = zeros(N, 2); pos_v2 = zeros(N, 2);
u_diff_v2_v1 = zeros(N, 1);
v2_int_err_plain = zeros(N, 1);
v2_all_nowrap = true;
v2_max_premod_ratio = 0.0;
v2_min_margin_bits = inf;

for k = 0:(N - 1)
    pos_v1(k+1, :) = [x_v1(1), x_v1(3)];
    pos_v2(k+1, :) = [x_v2(1), x_v2(3)];

    % Variant 1 step
    m1_fp = core1.encode_double_mat([x_v1(1); x_v1(3)]);
    [m1_s1, m1_s2] = core1.share_mat(m1_fp);
    mat1 = core1.gen_material(nr, nx, nm);
    o1 = core1.step_staged_2pc(Mx1_s1, Mx1_s2, Mm1_s1, Mm1_s2, X1_s1, X1_s2, m1_s1, m1_s2, mat1, nu, nx);
    u_v1 = zeros(nu, 1);
    for j = 1:nu, u_v1(j) = o1.u_int{j, 1}.doubleValue() / scale_u; end

    % Variant 2 step (prefix vector = [X'_k; a_{k-1}] of dim 6; truncation STILL only 4 rows!)
    m2_fp = core2.encode_double_mat([x_v2(1); x_v2(3)]);
    m2_int = core2.decode_signed_mat(m2_fp);
    [m2_s1, m2_s2] = core2.share_mat(m2_fp);
    mat2 = core2.gen_material(nr, nx_ext, nm);
    % Note: protocol2_truncate truncates rows nu+1..nu+nx (still nx = 4 rows!). Pass exact unreduced Wt_raw:
    aug_s1 = [Xp_s1; ap_s1]; aug_s2 = [Xp_s2; ap_s2];
    aug_int_pl = [Xp_int_pl; a_prev_int_v2];
    [u2_pl, Xp_pl, Wt2_raw_int] = step_hidden_L_plain(Mx2_int, Mm2_int, aug_int_pl, m2_int, mat2, nu, nx, core2.scale_bi, core2.scale_half_bi);
    o2 = step_hidden_L_2pc(core2, Mx2_s1, Mx2_s2, Mm2_s1, Mm2_s2, aug_s1, aug_s2, m2_s1, m2_s2, mat2, nu, nx, Wt2_raw_int);
    v2_all_nowrap = v2_all_nowrap && o2.trunc_meta.no_wrap;
    v2_max_premod_ratio = max(v2_max_premod_ratio, o2.trunc_meta.premod_ratio_to_phalf);
    v2_min_margin_bits = min(v2_min_margin_bits, o2.trunc_meta.premod_margin_bits);

    % Check exact 0-LSB algebraic equivalence for Variant 2
    err_i = 0;
    for j = 1:nu, err_i = max(err_i, double(o2.u_int{j,1}.subtract(u2_pl{j,1}).abs().doubleValue())); end
    for j = 1:nx, err_i = max(err_i, double(o2.W_int{j,1}.subtract(Xp_pl{j,1}).abs().doubleValue())); end
    v2_int_err_plain(k+1) = err_i;

    u_v2 = zeros(nu, 1);
    for j = 1:nu, u_v2(j) = o2.u_int{j, 1}.doubleValue() / scale_u; end
    u_diff_v2_v1(k+1) = max(abs(u_v2 - u_v1));

    % Double reference
    u_dbl = c.C * X_dbl + c.Dm * [x_dbl(1); x_dbl(3)];
    W_dbl = c.As * X_dbl + c.Bs * [x_dbl(1); x_dbl(3)];

    % Actuator fault (k=20..23) & saturation +/- 3 A
    ac1 = u_v1; ac2 = u_v2; acd = u_dbl;
    if k >= sc.fault_k_start && k <= sc.fault_k_end
        ac1(1) = ac1(1) + sc.fault_bias_ix;
        ac2(1) = ac2(1) + sc.fault_bias_ix;
        acd(1) = acd(1) + sc.fault_bias_ix;
    end
    a_v1 = max(-p.i_max, min(p.i_max, ac1));
    a_v2 = max(-p.i_max, min(p.i_max, ac2));
    a_dbl = max(-p.i_max, min(p.i_max, acd));

    % Advance nonlinear 2-DOF AMB plants
    x_v1  = amb_nonlinear_step(x_v1,  a_prev_v1,  a_v1,  t.Ts, t.Delta, dt_rk4, p);
    x_v2  = amb_nonlinear_step(x_v2,  a_prev_v2,  a_v2,  t.Ts, t.Delta, dt_rk4, p);
    x_dbl = amb_nonlinear_step(x_dbl, a_prev_dbl, a_dbl, t.Ts, t.Delta, dt_rk4, p);

    % Variant 1 feedback update (client computes L*(a - u))
    fb1 = c.L * (a_v1 - u_v1);
    fb1_int = cell(nx, 1);
    for j = 1:nx, fb1_int{j, 1} = BigInteger.valueOf(int64(round(fb1(j) * scale_x))); end
    [X1_s1, X1_s2] = core1.add_feedback_shares(o1.W1, o1.W2, fb1_int, mat1);

    % Variant 2 state commit: X'_{k+1} is already o2.W1/o2.W2! Client ONLY shares raw receipt a_k!
    Xp_s1 = o2.W1; Xp_s2 = o2.W2;
    Xp_int_pl = Xp_pl;
    a2_fp = core2.encode_double_mat(a_v2);
    a_prev_int_v2 = core2.decode_signed_mat(a2_fp);
    [ap_s1, ap_s2] = core2.share_mat(a2_fp);

    X_dbl = W_dbl + c.L * (a_dbl - u_dbl);
    a_prev_v1 = a_v1; a_prev_v2 = a_v2; a_prev_dbl = a_dbl;
end

%% 3. Deterministic Byte, Arithmetic & Feasibility Comparison (Variant 1 vs Variant 2)
rep_v1 = protocol_analytics(nx, nm, nu, fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

% Exact analytical metrics for Variant 2 (nr=6, nx_prefix=6, nm=2, nd=8, trunc_rows=4!)
be = 4 * fp.nw_nominal; % 24 B
v2_pref_elems = nr * (nx_ext + nm) + nx_ext; % 6*8 + 6 = 54 elems
v2_bytes_pref = hw.hdr_std_bytes + v2_pref_elems * be; % 1307 B
v2_bytes_suff = rep_v1.bytes_suffix_dir;               % 59 B (UNCHANGED!)
v2_bytes_trunc = rep_v1.bytes_trunc_p2_to_p1;          % 107 B (UNCHANGED!)
v2_peer_logic_total = 2 * v2_bytes_pref + 2 * v2_bytes_suff + v2_bytes_trunc + 2 * hw.hdr_std_bytes;
v2_prefix_logic_frac = (2 * v2_bytes_pref) / v2_peer_logic_total;

% Online latency b_online is IDENTICAL! Prefix stage grows due to 6x6 vs 6x4 prefix block.
v2_b_online_ms = rep_v1.b_online_preshift_ms;
scale_mul = (fp.nw_nominal / hw.nw_ref)^2; scale_red = (fp.nw_nominal / hw.nw_ref);
c_mul = hw.cycles_mul_ref8 * scale_mul; c_red = hw.cycles_red_ref8 * scale_red;
cyc_to_ms = 1e3 / hw.f_cpu_hz;
v2_p1_mul_pref = 3 * nr * nx_ext; % 108 vs 72
v2_p1_red_pref = nr * ceil((3 * nx_ext) / hw.wide_acc_cap_M);
v2_t_pref_arith_ms = (v2_p1_mul_pref * c_mul + v2_p1_red_pref * c_red) * cyc_to_ms;
v2_t_pref_spi_ms   = v2_bytes_pref * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
% Feedback frame shrinks from nx=4 elements to nu=2 elements (raw receipt a_k share)
v2_bytes_fb_spi    = hw.hdr_fb_bytes + nu * be;
v2_t_fb_stage_ms   = 0.35 + v2_bytes_fb_spi * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
v2_t_pref_stage_ms = v2_t_pref_spi_ms + v2_t_pref_arith_ms + hw.prefix_framing_ms + rep_v1.t_confirm_uart_ms;
v2_pref_done_ms    = rep_v1.h_nominal_ms + v2_t_fb_stage_ms + v2_t_pref_stage_ms;
v2_nominal_feasible = (v2_b_online_ms < t.Du * 1e3) && (v2_pref_done_ms <= t.Ts * 1e3);

% Compare Boundary 2 (pre-sample prefix readiness upper bound Delta_max/Ts) across Ts in [14, 34] ms
Ts_scan = linspace(14, 34, 41);
dr_fb_v1 = 1.0 - (hw.receipt_delay_after_latch_ms + rep_v1.t_fb_stage_ms + rep_v1.t_prefix_stage_ms) ./ Ts_scan;
dr_fb_v2 = 1.0 - (hw.receipt_delay_after_latch_ms + v2_t_fb_stage_ms + v2_t_pref_stage_ms) ./ Ts_scan;
dr_on_both = (rep_v1.b_online_preshift_ms + 1.0) ./ Ts_scan;

res10 = struct();
res10.v2_max_int_err_plain = max(v2_int_err_plain);
res10.v2_all_trunc_no_wrap = v2_all_nowrap;
res10.v2_max_premod_ratio_to_phalf = v2_max_premod_ratio;
res10.v2_min_premod_margin_bits = v2_min_margin_bits;
res10.max_u_diff_v2_vs_v1_A = max(u_diff_v2_v1);
res10.max_pos_diff_v2_vs_v1_mm = max(max(abs(pos_v2 - pos_v1)));
res10.v1_prefix_bytes = rep_v1.bytes_prefix_dir;
res10.v2_prefix_bytes = v2_bytes_pref;
res10.prefix_bytes_increase_pct = 100 * (v2_bytes_pref - rep_v1.bytes_prefix_dir) / rep_v1.bytes_prefix_dir;
res10.v1_prefix_logic_frac = rep_v1.prefix_logic_fraction;
res10.v2_prefix_logic_frac = v2_prefix_logic_frac;
res10.v1_b_online_ms = rep_v1.b_online_preshift_ms;
res10.v2_b_online_ms = v2_b_online_ms;
res10.v1_pref_done_ms = rep_v1.h_nominal_ms + rep_v1.t_fb_stage_ms + rep_v1.t_prefix_stage_ms;
res10.v2_pref_done_ms = v2_pref_done_ms;
res10.v2_nominal_feasible = v2_nominal_feasible;

fprintf('  Variant 2 (Hidden L, 6x8) F_{2^191-19} vs plaintext max int err = %g LSB (pre-mod no_wrap=%d, ratio=%.3f, margin=+%.2fb)\n', ...
    res10.v2_max_int_err_plain, v2_all_nowrap, v2_max_premod_ratio, v2_min_margin_bits);
fprintf('  Closed-loop agreement (V2 vs V1): max|du|=%.2e A, max|dx|=%.2e mm\n', ...
    res10.max_u_diff_v2_vs_v1_A, res10.max_pos_diff_v2_vs_v1_mm);
fprintf('  Prefix bytes: %d B -> %d B (+%.1f%%) | Online latency: %.2f ms -> %.2f ms (0%% penalty!)\n', ...
    rep_v1.bytes_prefix_dir, v2_bytes_pref, res10.prefix_bytes_increase_pct, rep_v1.b_online_preshift_ms, v2_b_online_ms);
fprintf('  Pre-sample prefix completion @ Ts=24ms: V1=%.2f ms, V2=%.2f ms (feasible=%d)\n', ...
    res10.v1_pref_done_ms, res10.v2_pref_done_ms, v2_nominal_feasible);

%% Publication-Grade Figure 10 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Closed-Loop Equivalence Under X-Axis Fault (V1 vs V2)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [sc.fault_k_start*t.Ts, (sc.fault_k_end+1)*t.Ts, (sc.fault_k_end+1)*t.Ts, sc.fault_k_start*t.Ts], ...
    [-0.7, -0.7, 0.7, 0.7], st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.65, ...
    'DisplayName', 'X 轴故障窗 (-2.5 A)');
plot(ax1, t_vec, pos_v1(:, 1), '-',  'Color', st.c_dark,   'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '变体 1 持 {\it L} (6\times6) {\it x}');
plot(ax1, t_vec, pos_v2(:, 1), '--', 'Color', st.c_blue,   'LineWidth', st.lw_main, ...
    'DisplayName', '变体 2 藏 {\it L} (6\times8) {\it x}');
plot(ax1, t_vec, pos_v1(:, 2), '-',  'Color', st.c_gray,   'LineWidth', st.lw_main, ...
    'DisplayName', '变体 1 持 {\it L} {\it y}');
plot(ax1, t_vec, pos_v2(:, 2), ':',  'Color', st.c_orange, 'LineWidth', st.lw_main + 0.1, ...
    'DisplayName', '变体 2 藏 {\it L} {\it y}');
st.apply_axes(ax1, 'open');
xlim(ax1, [0, t_vec(end)]); ylim(ax1, [-0.65, 0.58]);
xlabel(ax1, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax1, '转子位移 (mm)', 'FontSize', st.font_size_label);
title(ax1, sprintf('(a) {\\it F}_{2^{191}-19} 双变体故障闭环重合 (偏差 %.1e mm)', ...
    res10.max_pos_diff_v2_vs_v1_mm), 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'northeast', 'NumColumns', 2);
st.style_legend(lgd1, 'clean');

% Panel (b): Zero-LSB Verification & Request Deviation Between Variants
ax2 = nexttile(tl, 2); hold(ax2, 'on');
semilogy(ax2, t_vec, max(u_diff_v2_v1, 1e-12), '-', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'DisplayName', '双变体控制请求差 |{\it u}_{V2} - {\it u}_{V1}| (A)');
yline(ax2, 2^(-lf), '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.15, ...
    'DisplayName', 'Q25 分辨率 2^{-25}');
st.apply_axes(ax2, 'open');
set(ax2, 'YScale', 'log');
xlim(ax2, [0, t_vec(end)]); ylim(ax2, [1e-10, 1e-4]);
xlabel(ax2, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax2, '双变体请求偏差 (A, 对数)', 'FontSize', st.font_size_label);
title(ax2, '(b) 回执吸收全隐藏 {\it L} (0 LSB) 数值一致性', 'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'southeast');
st.style_legend(lgd2, 'clean');

% Panel (c): Byte & Stage Timing Comparison (Zero Online Suffix Penalty!)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
v1_raw = [rep_v1.bytes_suffix_dir, rep_v1.bytes_prefix_dir, rep_v1.b_online_preshift_ms, res10.v1_pref_done_ms];
v2_raw = [v2_bytes_suff,           v2_bytes_pref,           v2_b_online_ms,              res10.v2_pref_done_ms];
bh = bar(ax3, 1:4, [100*ones(1,4); 100*(v2_raw./v1_raw)]', 'grouped', 'BarWidth', 0.62);
bh(1).FaceColor = st.c_blue;   bh(1).EdgeColor = 'none'; bh(1).DisplayName = '变体 1: 持 {\it L} (6\times6)';
bh(2).FaceColor = st.c_purple; bh(2).EdgeColor = 'none'; bh(2).DisplayName = '变体 2: 藏 {\it L} (6\times8)';
for idx_b = 1:4
    pct_chg = 100 * (v2_raw(idx_b)/v1_raw(idx_b) - 1);
    y_bar = 100 * (v2_raw(idx_b)/v1_raw(idx_b));
    if idx_b <= 2
        lbl2 = sprintf('(%d\\rightarrow%d B)', round(v1_raw(idx_b)), round(v2_raw(idx_b)));
    else
        lbl2 = sprintf('(%.1f\\rightarrow%.1f ms)', v1_raw(idx_b), v2_raw(idx_b));
    end
    text(ax3, idx_b + 0.16, y_bar + 17.5, sprintf('%+.1f%%', pct_chg), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 7.3, 'Color', st.c_purple);
    text(ax3, idx_b + 0.16, y_bar + 4.0, lbl2, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.6, 'Color', st.c_dark);
end
st.apply_axes(ax3, 'open');
xticks(ax3, 1:4);
xticklabels(ax3, {'在线后缀', '状态前缀', '在线延迟*', '前缀完成*'});
ylim(ax3, [0, 212]);
ylabel(ax3, '相对变体 1 基准 (%)', 'FontSize', st.font_size_label);
title(ax3, '(c) 隐藏 {\it L} 的代价隔离在采样前前缀 (在线零惩罚)', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'north', 'Orientation', 'horizontal');
st.style_legend(lgd3, 'clean');

% Panel (d): Proposition 1 Feedback Boundary Shift (V1 vs V2)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
plot(ax4, Ts_scan, dr_on_both, '-',  'Color', st.c_blue,   'LineWidth', st.lw_main, ...
    'DisplayName', '下界①: 在线截止 {\it D}_u (重合)');
plot(ax4, Ts_scan, dr_fb_v1,   '-',  'Color', st.c_green,  'LineWidth', st.lw_main, ...
    'DisplayName', '上界②: 变体 1 (持 {\it L})');
plot(ax4, Ts_scan, dr_fb_v2,   '--', 'Color', st.c_purple, 'LineWidth', st.lw_main, ...
    'DisplayName', '上界②: 变体 2 (全隐藏 {\it L})');
plot(ax4, 24.0, 0.50, 'p', 'MarkerSize', 9.5, 'MarkerFaceColor', st.c_amber, 'MarkerEdgeColor', st.c_dark, ...
    'LineWidth', 0.7, 'DisplayName', '工作点 (24 ms, 0.50) 均可行');
st.apply_axes(ax4, 'open');
xlim(ax4, [15, 34]); ylim(ax4, [0.22, 0.98]);
xlabel(ax4, '采样周期 {\it T}_s (ms)', 'FontSize', st.font_size_label);
ylabel(ax4, '归一化施加相位 \Delta / {\it T}_s', 'FontSize', st.font_size_label);
title(ax4, '(d) 全隐藏 {\it L} 对跨周期反馈上界的影响*', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'northwest');
st.style_legend(lgd4, 'clean');

st.save_figure(fig, fig_dir, 'fig10_exp10_hidden_L_tradeoff');
close(fig);
end

function out = step_hidden_L_2pc(core, Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx_trunc, Wt_raw_int)
% Same Protocol 2 staged evaluation with augmented prefix dimension (nx_ext = 6) and unchanged truncation rows (nx_trunc = 4)
mat_tr = mat;
mat_tr.r1 = mat.r1(1:nx_trunc, 1); mat_tr.r2 = mat.r2(1:nx_trunc, 1);
mat_tr.rp1 = mat.rp1(1:nx_trunc, 1); mat_tr.rp2 = mat.rp2(1:nx_trunc, 1);
mat_tr.r_signed = mat.r_signed(1:nx_trunc, 1); mat_tr.rp_signed = mat.rp_signed(1:nx_trunc, 1);
out = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_tr, nu, nx_trunc, Wt_raw_int);
end

function [u_int, W_int, Wt_raw_int] = step_hidden_L_plain(Mx_int, Mm_int, aug_int, m_int, mat, nu, nx_trunc, scale_bi, scale_half_bi)
import java.math.BigInteger;
nr = nu + nx_trunc;
yt = cell(nr, 1);
for i = 1:nr
    acc = BigInteger.ZERO;
    for j = 1:numel(aug_int), acc = acc.add(Mx_int{i, j}.multiply(aug_int{j, 1})); end
    for j = 1:numel(m_int),   acc = acc.add(Mm_int{i, j}.multiply(m_int{j, 1})); end
    yt{i, 1} = acc;
end
u_int = yt(1:nu, 1);
Wt_raw_int = yt(nu+1:nu+nx_trunc, 1);
W_int = cell(nx_trunc, 1);
for j = 1:nx_trunc
    val = yt{nu + j, 1}.add(mat.rp_signed{j, 1});
    rem_pos = val.mod(scale_bi);
    if rem_pos.compareTo(scale_half_bi) >= 0, ej = rem_pos.subtract(scale_bi); else, ej = rem_pos; end
    W_int{j, 1} = val.subtract(ej).divide(scale_bi);
end
end
