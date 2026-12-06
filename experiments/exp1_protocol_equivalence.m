function res1 = exp1_protocol_equivalence(cfg, fig_dir)
%EXP1_PROTOCOL_EQUIVALENCE Exp 1: True F_p (p = 2^191 - 19, Q25) staged two-party
%   secret-sharing protocol equivalence & quantization accuracy verification.
%
%   Verifies Lemma 1 (column-block prefix/suffix split equivalence), Beaver
%   triple correlation, Protocol 2 statistical masking truncation bound (< 2^-lf),
%   zero integer error vs plaintext Protocol-2 reference, and bounded error vs
%   double-precision floating-point reference across a 120-cycle nonlinear 2-DOF
%   AMB closed-loop trajectory (including saturation & X-axis bias fault).

import java.math.BigInteger;

fprintf('\n=== [Exp 1] True F_p Staged 2PC Protocol & Numerical Equivalence ===\n');
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; fp = cfg.fp; sc = cfg.scenario;
nx = p.nx; nm = p.nm; nu = p.nu; nr = p.nr;
lf = fp.lf;
scale_u = 2^(2 * lf);
scale_x = 2^lf;

% Instantiate genuine F_p 2PC engine over 6-word pseudo-Mersenne prime p = 2^191 - 19
% Using exact protocol mask range R_c in [-2^kappa * B_y, 2^kappa * B_y - 1] with
% B_y = 2^(ell_c + ell_v + ceil(log2 n_d)) = 2^(30 + 27 + 3) = 2^60 at half-period.
By_bits_nom = fp.ell_c + 27 + ceil(log2(p.nd));
core = secure_2pc_core(fp.b_nominal, fp.c_nominal, lf, fp.kappa, 202601, By_bits_nom);

% Deliberate-overflow negative unit test: verify pre-mod no-wrap check fails on true overflow
ovf_test = core.test_overflow_detection();

% Encode and secret-share fixed controller column blocks M_x (6x4), M_m (6x2)
Mx_fp = core.encode_double_mat(c.Mx);
Mm_fp = core.encode_double_mat(c.Mm);
Mx_int = core.decode_signed_mat(Mx_fp);
Mm_int = core.decode_signed_mat(Mm_fp);
[Mx1, Mx2] = core.share_mat(Mx_fp);
[Mm1, Mm2] = core.share_mat(Mm_fp);

% Run 120 closed-loop cycles (2.88 s), exercising initial transient + X-axis fault at k=20..23
N = 120;
rng(202601);
dt_rk4 = 2e-4;

% State initializations (identical initial conditions)
x_2pc = sc.x0_nominal;
x_dbl = sc.x0_nominal;
X_dbl = zeros(nx, 1);
X_int_plain = cell(nx, 1);
for j = 1:nx, X_int_plain{j, 1} = BigInteger.ZERO; end
[X1, X2] = core.share_mat(core.encode_int_mat(X_int_plain));
[X1_un, X2_un] = deal(X1, X2);

a_prev_2pc = zeros(nu, 1);
a_prev_dbl = zeros(nu, 1);

% Logs
t_vec = (0:N-1)' * t.Ts;
pos_2pc = zeros(N, 2);
pos_dbl = zeros(N, 2);
u_2pc_hist = zeros(N, nu);
u_dbl_hist = zeros(N, nu);
u_err_dbl = zeros(N, 1);
X_err_dbl = zeros(N, 1);
int_err_unsplit = zeros(N, 1);
int_err_plain = zeros(N, 1);
trunc_err_lsb = zeros(N, 1);
all_beaver_ok = true;
all_nowrap_ok = true;
max_premod_bits = 0.0;
min_premod_margin_bits = inf;
max_premod_ratio = 0.0;

for k = 0:(N - 1)
    noise_k = sc.noise_std_mm * randn(nm, 1);
    m_2pc = [x_2pc(1); x_2pc(3)] + noise_k;
    m_dbl = [x_dbl(1); x_dbl(3)] + noise_k;

    pos_2pc(k+1, :) = [x_2pc(1), x_2pc(3)];
    pos_dbl(k+1, :) = [x_dbl(1), x_dbl(3)];

    % Generate one-time bound material for cycle k
    mat_k = core.gen_material(nr, nx, nm);
    all_beaver_ok = all_beaver_ok && mat_k.beaver_correlated;

    % Encode and secret-share measurement m_k
    m_fp = core.encode_double_mat(m_2pc);
    m_int = core.decode_signed_mat(m_fp);
    [m1, m2] = core.share_mat(m_fp);

    % Compute exact unreduced BigInteger inner product (for non-tautological pre-mod wrap check)
    [~, Wt_raw_int] = core.compute_raw_inner_prod(Mx_int, Mm_int, X_int_plain, m_int, nu, nx);

    % 1) Staged column-split 2PC evaluation (Prefix + Suffix + Protocol 2 Truncation)
    out_st = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_k, nu, nx, Wt_raw_int);
    all_nowrap_ok = all_nowrap_ok && out_st.trunc_meta.no_wrap;
    max_premod_bits = max(max_premod_bits, out_st.trunc_meta.max_premod_bits);
    min_premod_margin_bits = min(min_premod_margin_bits, out_st.trunc_meta.premod_margin_bits);
    max_premod_ratio = max(max_premod_ratio, out_st.trunc_meta.premod_ratio_to_phalf);

    % 2) Un-split single-block 2PC evaluation (same material -> Lemma 1(1) check)
    out_un = core.step_unsplit_2pc(Mx1, Mx2, Mm1, Mm2, X1_un, X2_un, m1, m2, mat_k, nu, nx, Wt_raw_int);

    % 3) Exact plaintext Protocol-2 integer reference
    [u_int_pl, W_int_pl] = core.step_plaintext_ref(Mx_int, Mm_int, X_int_plain, m_int, mat_k, nu, nx);

    % Check exact 0-LSB integer equivalence
    max_diff_un = 0;
    max_diff_pl = 0;
    for j = 1:nu
        max_diff_un = max(max_diff_un, double(out_st.u_int{j,1}.subtract(out_un.u_int{j,1}).abs().doubleValue()));
        max_diff_pl = max(max_diff_pl, double(out_st.u_int{j,1}.subtract(u_int_pl{j,1}).abs().doubleValue()));
    end
    for j = 1:nx
        max_diff_un = max(max_diff_un, double(out_st.W_int{j,1}.subtract(out_un.W_int{j,1}).abs().doubleValue()));
        max_diff_pl = max(max_diff_pl, double(out_st.W_int{j,1}.subtract(W_int_pl{j,1}).abs().doubleValue()));
    end
    int_err_unsplit(k+1) = max_diff_un;
    int_err_plain(k+1)   = max_diff_pl;

    % Check single-step Protocol 2 truncation error < 1 LSB (= 2^-lf)
    % Exact untruncated W_tilde_j / 2^lf vs W_int_j: error = |r'_j - e_j| / 2^lf
    max_tr_lsb = 0;
    for j = 1:nx
        diff_re = mat_k.rp_signed{j,1}.subtract(out_st.trunc_meta.e_list{j,1}).abs().doubleValue();
        max_tr_lsb = max(max_tr_lsb, diff_re / scale_x);
    end
    trunc_err_lsb(k+1) = max_tr_lsb;

    % Client reconstructs double control request u_k from Q(2*lf)
    u_2pc = zeros(nu, 1);
    W_2pc = zeros(nx, 1);
    for j = 1:nu, u_2pc(j) = out_st.u_int{j,1}.doubleValue() / scale_u; end
    for j = 1:nx, W_2pc(j) = out_st.W_int{j,1}.doubleValue() / scale_x; end

    % Double-precision floating-point reference
    u_dbl = c.C * X_dbl + c.Dm * m_dbl;
    W_dbl = c.As * X_dbl + c.Bs * m_dbl;

    u_2pc_hist(k+1, :) = u_2pc';
    u_dbl_hist(k+1, :) = u_dbl';
    u_err_dbl(k+1) = max(abs(u_2pc - u_dbl));

    % Apply actuator fault (cycles 20..23) & saturation +/- 3 A
    a_cmd_2pc = u_2pc;
    a_cmd_dbl = u_dbl;
    if k >= sc.fault_k_start && k <= sc.fault_k_end
        a_cmd_2pc(1) = a_cmd_2pc(1) + sc.fault_bias_ix;
        a_cmd_dbl(1) = a_cmd_dbl(1) + sc.fault_bias_ix;
    end
    a_2pc = max(-p.i_max, min(p.i_max, a_cmd_2pc));
    a_dbl = max(-p.i_max, min(p.i_max, a_cmd_dbl));

    % Advance nonlinear 2-DOF AMB plant over [0, Ts] with half-period phasic latch
    x_2pc = amb_nonlinear_step(x_2pc, a_prev_2pc, a_2pc, t.Ts, t.Delta, dt_rk4, p);
    x_dbl = amb_nonlinear_step(x_dbl, a_prev_dbl, a_dbl, t.Ts, t.Delta, dt_rk4, p);

    % Client computes Q30->Q25 feedback correction L*(a_k - u_k), splits via independent mask
    fb_real = c.L * (a_2pc - u_2pc);
    fb_int = cell(nx, 1);
    for j = 1:nx
        fb_int{j, 1} = BigInteger.valueOf(int64(round(fb_real(j) * scale_x)));
    end
    [X1, X2] = core.add_feedback_shares(out_st.W1, out_st.W2, fb_int, mat_k);
    [X1_un, X2_un] = core.add_feedback_shares(out_un.W1, out_un.W2, fb_int, mat_k);
    for j = 1:nx
        X_int_plain{j, 1} = W_int_pl{j, 1}.add(fb_int{j, 1});
    end

    % Reconstruct committed X_{k+1} to compare against double precision
    X_rec_int = core.decode_signed_mat(core.reconstruct_mat(X1, X2));
    X_2pc_next = zeros(nx, 1);
    for j = 1:nx
        X_2pc_next(j) = X_rec_int{j, 1}.doubleValue() / scale_x;
    end
    X_dbl = W_dbl + c.L * (a_dbl - u_dbl);
    X_err_dbl(k+1) = max(abs(X_2pc_next - X_dbl));

    a_prev_2pc = a_2pc;
    a_prev_dbl = a_dbl;
end

% Protocol deterministic analytics for Panel (d)
rep6 = protocol_analytics(p.nx, p.nm, p.nu, fp.nw_nominal, cfg.hw, t.Ts, t.Delta, t.Du);

res1 = struct();
res1.n_cycles = N;
res1.prime_label = sprintf('2^%d - %d', fp.b_nominal, fp.c_nominal);
res1.all_beaver_correlated = all_beaver_ok;
res1.all_trunc_no_wrap = all_nowrap_ok;
res1.max_premod_bits = max_premod_bits;
res1.min_premod_margin_bits = min_premod_margin_bits;
res1.max_premod_ratio_to_phalf = max_premod_ratio;
res1.overflow_neg_test_passed = ovf_test.negative_test_passed;
res1.overflow_pos_detected = ovf_test.pos_overflow_detected;
res1.overflow_neg_detected = ovf_test.neg_overflow_detected;
res1.overflow_output_corrupted = ovf_test.pos_output_corrupted;
res1.max_int_err_vs_unsplit = max(int_err_unsplit);
res1.max_int_err_vs_plaintext = max(int_err_plain);
res1.max_trunc_err_lsb = max(trunc_err_lsb);
res1.max_u_err_vs_double = max(u_err_dbl);
res1.max_X_err_vs_double = max(X_err_dbl);
res1.max_pos_diff_vs_double_mm = max(max(abs(pos_2pc - pos_dbl)));
res1.prefix_logic_fraction = rep6.prefix_logic_fraction;
res1.prefix_bytes_dir = rep6.bytes_prefix_dir;
res1.peer_logic_total_bytes = rep6.peer_logic_total_bytes;

fprintf('  Prime F_p = %s (Q%d, By_bits=%d, r_bits=%d), cycles = %d\n', ...
    res1.prime_label, lf, By_bits_nom, core.r_bits, N);
fprintf('  Pre-mod max |Wt + R_c|            = 2^%.2f (%.3f of (p-1)/2, margin %.2f bit, no_wrap=%d)\n', ...
    max_premod_bits, max_premod_ratio, min_premod_margin_bits, all_nowrap_ok);
fprintf('  Deliberate overflow neg-test      = %d (pos_det=%d, neg_det=%d, corrupted=%d)\n', ...
    ovf_test.negative_test_passed, ovf_test.pos_overflow_detected, ...
    ovf_test.neg_overflow_detected, ovf_test.pos_output_corrupted);
fprintf('  Max int err (staged vs unsplit)   = %g LSB\n', res1.max_int_err_vs_unsplit);
fprintf('  Max int err (staged vs plaintext) = %g LSB\n', res1.max_int_err_vs_plaintext);
fprintf('  Max Protocol 2 trunc err          = %.4f LSB (< 1.0)\n', res1.max_trunc_err_lsb);
fprintf('  Max |u_2PC - u_dbl|               = %.3e A\n', res1.max_u_err_vs_double);
fprintf('  Max |pos_2PC - pos_dbl|           = %.3e mm\n', res1.max_pos_diff_vs_double_mm);
fprintf('  Prefix peer logical traffic share = %.2f%% (%d B / %d B)\n', ...
    100 * rep6.prefix_logic_fraction, rep6.peer_logic_prefix_bytes, rep6.peer_logic_total_bytes);

%% Publication-Grade Figure 1 (Noto Serif SC, despined academic style)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Closed-loop trajectories (2PC vs Double Precision)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [sc.fault_k_start*t.Ts, (sc.fault_k_end+1)*t.Ts, (sc.fault_k_end+1)*t.Ts, sc.fault_k_start*t.Ts], ...
    [-0.75, -0.75, 0.75, 0.75], st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.70, ...
    'DisplayName', 'X 轴偏置扰动窗 (-2.5 A)');
plot(ax1, t_vec, pos_dbl(:, 1), '-',  'Color', st.c_dark,   'LineWidth', 1.9, 'DisplayName', '双精度参考 {\it x}({\it t})');
plot(ax1, t_vec, pos_2pc(:, 1), '--', 'Color', st.c_blue,   'LineWidth', 1.4, 'DisplayName', 'F_{\it p} 分阶段 2PC {\it x}({\it t})');
plot(ax1, t_vec, pos_dbl(:, 2), '-',  'Color', st.c_gray,   'LineWidth', 1.7, 'DisplayName', '双精度参考 {\it y}({\it t})');
plot(ax1, t_vec, pos_2pc(:, 2), ':',  'Color', st.c_orange, 'LineWidth', 1.6, 'DisplayName', 'F_{\it p} 分阶段 2PC {\it y}({\it t})');
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 2.0]); ylim(ax1, [-0.62, 0.58]);
xlabel(ax1, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax1, '转子位移 (mm)', 'FontSize', st.font_size_label);
title(ax1, '(a) F_{2^{191}-19} (Q25) 分阶段 2PC 与双精度轨迹重合', 'FontSize', st.font_size_title);
st.style_legend(legend(ax1, 'Location', 'northeast', 'NumColumns', 2), 'clean');

% Panel (b): Zero-LSB Exact Equivalence (Lemma 1) & Protocol 2 Truncation Error
ax2 = nexttile(tl, 2); hold(ax2, 'on');
plot(ax2, 0:N-1, int_err_unsplit, 'o-', 'Color', st.c_blue,   'LineWidth', 1.2, 'MarkerSize', 2.8, ...
    'DisplayName', '分阶段 vs 未切分 (0 LSB)');
plot(ax2, 0:N-1, int_err_plain,   's--', 'Color', st.c_green, 'LineWidth', 1.1, 'MarkerSize', 2.6, ...
    'DisplayName', '分阶段 vs 明文 (0 LSB)');
plot(ax2, 0:N-1, trunc_err_lsb,   '-',  'Color', st.c_orange, 'LineWidth', 1.15, ...
    'DisplayName', '协议 2 截断误差 |{\it r}''_j-{\it e}_j|/2^{25}');
yline(ax2, 1.0, '--', 'Color', st.c_red, 'LineWidth', 1.1, 'DisplayName', '理论单步截断界 (1 LSB)');
st.apply_axes(ax2, 'open');
xlim(ax2, [0, N-1]); ylim(ax2, [-0.08, 1.48]);
xlabel(ax2, '控制周期 {\it k}', 'FontSize', st.font_size_label);
ylabel(ax2, '误差幅值 (LSB)', 'FontSize', st.font_size_label);
title(ax2, '(b) 引理 3.1 零误差等价性与协议 2 截断界核验', 'FontSize', st.font_size_title);
st.style_legend(legend(ax2, 'Location', 'north', 'NumColumns', 2), 'clean');

% Panel (c): Quantization Deviation vs Double Precision (log scale)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
semilogy(ax3, t_vec, max(u_err_dbl, 1e-12), '-', 'Color', st.c_blue,   'LineWidth', 1.35, ...
    'DisplayName', '请求误差 |{\it u}_{2PC} - {\it u}_{dbl}| (A)');
semilogy(ax3, t_vec, max(X_err_dbl, 1e-12), '-', 'Color', st.c_purple, 'LineWidth', 1.35, ...
    'DisplayName', '状态误差 ||{\it X}_{2PC} - {\it X}_{dbl}||_\infty');
yline(ax3, 2^(-lf), '--', 'Color', st.c_red, 'LineWidth', 1.1, 'DisplayName', 'Q25 分辨率 2^{-25}');
st.apply_axes(ax3, 'open');
set(ax3, 'YScale', 'log');
xlim(ax3, [0, t_vec(end)]); ylim(ax3, [1e-10, 1e-4]);
xlabel(ax3, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax3, '相对双精度偏差', 'FontSize', st.font_size_label);
title(ax3, '(c) Q25 定点 2PC 相对双精度数值偏差', 'FontSize', st.font_size_title);
st.style_legend(legend(ax3, 'Location', 'southeast'), 'framed');

% Panel (d): Deterministic Protocol Traffic & Field Multiplication Breakdown
ax4 = nexttile(tl, 4); hold(ax4, 'on');
pref_vals = [rep6.peer_logic_prefix_bytes, rep6.bytes_prefix_dir, rep6.p1_mul_prefix, rep6.p2_mul_prefix];
post_vals = [rep6.peer_logic_total_bytes - rep6.peer_logic_prefix_bytes, ...
             rep6.peer_phys_total_bytes - rep6.bytes_prefix_dir, ...
             rep6.p1_mul_suffix, rep6.p2_mul_suffix];
pct_pref = 100 * pref_vals ./ (pref_vals + post_vals);
b_h = bar(ax4, 1:4, [pct_pref; 100 - pct_pref]', 'stacked', 'BarWidth', 0.50, 'EdgeColor', 'none');
b_h(1).FaceColor = st.c_blue;   b_h(1).DisplayName = '状态前缀 (可前移)';
b_h(2).FaceColor = st.c_orange; b_h(2).DisplayName = '采样后在线 (后缀+截断)';
for idx_b = 1:4
    text(ax4, idx_b, pct_pref(idx_b) * 0.54, sprintf('%.1f%%', pct_pref(idx_b)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
        'Color', 'w', 'FontName', st.font_name, 'FontSize', 7.8);
    text(ax4, idx_b, pct_pref(idx_b) * 0.38, sprintf('(%d)', pref_vals(idx_b)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
        'Color', 'w', 'FontName', st.font_name, 'FontSize', 7.2);
    text(ax4, idx_b, pct_pref(idx_b) + (100 - pct_pref(idx_b)) * 0.5, sprintf('%.1f%%', 100 - pct_pref(idx_b)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
        'Color', 'w', 'FontName', st.font_name, 'FontSize', 7.3);
end
st.apply_axes(ax4, 'open');
xticks(ax4, 1:4);
xticklabels(ax4, {'对等逻辑 (B)', '物理 SPI (B)', 'P1 域乘', 'P2 域乘'});
ylim(ax4, [0, 122]); yticks(ax4, 0:25:100);
ylabel(ax4, '阶段占比 (%)', 'FontSize', st.font_size_label);
title(ax4, '(d) 2-DOF AMB (6\times6, {\it n}_w = 6) 确定性载荷分解', 'FontSize', st.font_size_title);
st.style_legend(legend(ax4, 'Location', 'north', 'Orientation', 'horizontal'), 'clean');

st.save_figure(fig, fig_dir, 'fig1_exp1_protocol_equivalence');
close(fig);
end
