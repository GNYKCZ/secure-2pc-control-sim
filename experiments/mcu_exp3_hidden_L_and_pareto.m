function res3 = mcu_exp3_hidden_L_and_pareto(cfg, fig_dir)
%MCU_EXP3_HIDDEN_L_AND_PARETO Exp 3: Full-Hidden-L Variant 2 (4x6 vs 4x5)
%   privacy-realtime-SRAM trade-off + (l_f, kappa) Pareto optimization on the
%   authentic STM32F103C8T6 + IP570 architecture.
%
%   Why ONLY simulation can provide this evidence:
%   - Hardware prototype implements only client-held L (Variant 1, Q16, n_w=8).
%   - Here we verify Chapter 3 Eq. (3.4) receipt-absorbing full-hidden-L
%     (Variant 2, 4x6) in java.math.BigInteger F_p under the exact Chapter 4
%     Sec. 4.5.3 -5 V / 40 ms voltage bias injection, quantify its exact 0% online
%     latency penalty and +640 B (+480 B @ 6w) 4-slot SRAM impact against Party 2's
%     real 20480 B STM32F103 ceiling (Table tab:resource-budget), and sweep the
%     full (l_f, kappa) Pareto plane (Q12..Q24 x kappa in {40, 80, 128}).

import java.math.BigInteger;

fprintf('\n=== [MCU Exp 3] IP570 Full-Hidden-L Variant 2 (4x6) & (l_f, kappa) Pareto Trade-Off ===\n');
p  = cfg.plant;
t  = cfg.timing;
c  = cfg.ctrl;
fp = cfg.fp;
hw = cfg.hw;
sc = cfg.scenario;

nx = p.nx; nm = p.nm; nu = p.nu; nr = p.nr;
nx_ext = nx + nu; % 4 (Variant 2 absorbs a_{k-1} - u_{k-1} into prefix columns!)

%% Part A: Variant 1 (4x5) vs Variant 2 (4x6, Eq. 3.4) in BigInteger F_{2^255-19} (Q16, hardware-matched!)
lf_v = fp.lf_hw; % Q16 matching STM32F103 hardware
scale_u = 2^(2 * lf_v);
scale_x = 2^lf_v;

By_v1 = fp.ell_c_q16 + 21 + ceil(log2(p.nd));         % 27+21+3 = 51
ell_c_v2 = ceil(log2(max(abs(c.M_main_v2(:))) * 2^lf_v)); % 27 (unchanged!)
By_v2 = ell_c_v2 + 21 + ceil(log2(nx_ext + nm));      % 27+21+3 = 51 (ceil(log2 6) == 3!)

core1 = secure_2pc_core(255, 19, lf_v, fp.kappa, 202631, By_v1);
core2 = secure_2pc_core(255, 19, lf_v, fp.kappa, 202632, By_v2);

Mx1_fp = core1.encode_double_mat(c.Mx);    Mm1_fp = core1.encode_double_mat(c.Mm);
[Mx1_s1, Mx1_s2] = core1.share_mat(Mx1_fp); [Mm1_s1, Mm1_s2] = core1.share_mat(Mm1_fp);

Mx2_fp = core2.encode_double_mat(c.Mx_v2); Mm2_fp = core2.encode_double_mat(c.Mm_v2);
Mx2_int = core2.decode_signed_mat(Mx2_fp); Mm2_int = core2.decode_signed_mat(Mm2_fp);
[Mx2_s1, Mx2_s2] = core2.share_mat(Mx2_fp); [Mm2_s1, Mm2_s2] = core2.share_mat(Mm2_fp);

pd_nom = ip570_phasic_analysis(cfg, t.Ts, t.Delta, lf_v, 0.0);

N = 100; % 2.0 s horizon covering 40 ms -5 V bias injection at k = 25..26
x_v1 = sc.x0_nominal; x_v2 = sc.x0_nominal; x_nf = sc.x0_nominal;
z0 = [sc.x0_nominal([2, 4]) - c.J * sc.x0_nominal([1, 3]); 0.0];

X1_fp0 = core1.encode_double_mat(z0);
[X1_s1, X1_s2] = core1.share_mat(X1_fp0);

W2_fp0 = core2.encode_double_mat(z0);
W2_int_pl = core2.decode_signed_mat(W2_fp0);
[W2_s1, W2_s2] = core2.share_mat(W2_fp0);

% Feedback-OFF ablation (L(a_k - u_k) == 0, same Q16 Variant 1 controller)
sf_q16 = 2^lf_v;
C_q16  = round(c.C  * sf_q16) / sf_q16; Dm_q16 = round(c.Dm * sf_q16) / sf_q16;
As_q16 = round(c.As * sf_q16) / sf_q16; Bs_q16 = round(c.Bs * sf_q16) / sf_q16;
X_nf = round(z0 * sf_q16) / sf_q16;

diff_prev_int = {BigInteger.ZERO};
[dp_s1, dp_s2] = core2.share_mat(core2.encode_int_mat(diff_prev_int));

a_prev_v1 = 0.0; a_prev_v2 = 0.0; a_prev_nf = 0.0;
t_vec = (0:N-1)' * t.Ts;
ang_v1_deg = zeros(N, 1); ang_v2_deg = zeros(N, 1); ang_nf_deg = zeros(N, 1);
pos_v1_mm  = zeros(N, 1); pos_nf_mm  = zeros(N, 1);
u_diff_v   = zeros(N, 1);
v2_err_pl  = zeros(N, 1);
v2_all_nowrap = true;
v2_min_margin_bits = inf;

for k = 0:(N - 1)
    ang_v1_deg(k+1) = rad2deg(x_v1(3));
    ang_v2_deg(k+1) = rad2deg(x_v2(3));
    ang_nf_deg(k+1) = rad2deg(x_nf(3));
    pos_v1_mm(k+1)  = x_v1(1) * 1e3;
    pos_nf_mm(k+1)  = x_nf(1) * 1e3;

    % Variant 1 step (4x5, with feedback correction L(a_k - u_k))
    m1_fp = core1.encode_double_mat(p.Cp * x_v1);
    [m1_s1, m1_s2] = core1.share_mat(m1_fp);
    mat1 = core1.gen_material(nr, nx, nm);
    o1 = core1.step_staged_2pc(Mx1_s1, Mx1_s2, Mm1_s1, Mm1_s2, X1_s1, X1_s2, m1_s1, m1_s2, mat1, nu, nx);
    u_v1 = o1.u_int{1, 1}.doubleValue() / scale_u;

    % Variant 2 step (4x6, Eq. 3.4: input prefix = [W_{k-1}; a_{k-1} - u_{k-1}], trunc still nx=3 rows!)
    m2_fp = core2.encode_double_mat(p.Cp * x_v2);
    m2_int = core2.decode_signed_mat(m2_fp);
    [m2_s1, m2_s2] = core2.share_mat(m2_fp);
    mat2 = core2.gen_material(nr, nx_ext, nm);
    aug_s1 = [W2_s1; dp_s1]; aug_s2 = [W2_s2; dp_s2];
    aug_int_pl = [W2_int_pl; diff_prev_int];
    [u2_pl, W2_pl, Wt2_raw] = step_v2_plain(Mx2_int, Mm2_int, aug_int_pl, m2_int, mat2, nu, nx, core2.scale_bi, core2.scale_half_bi);
    o2 = step_v2_2pc(core2, Mx2_s1, Mx2_s2, Mm2_s1, Mm2_s2, aug_s1, aug_s2, m2_s1, m2_s2, mat2, nu, nx, Wt2_raw);

    v2_all_nowrap      = v2_all_nowrap && o2.trunc_meta.no_wrap;
    v2_min_margin_bits = min(v2_min_margin_bits, o2.trunc_meta.premod_margin_bits);

    err_i = double(o2.u_int{1,1}.subtract(u2_pl{1,1}).abs().doubleValue());
    for j = 1:nx
        err_i = max(err_i, double(o2.W_int{j,1}.subtract(W2_pl{j,1}).abs().doubleValue()));
    end
    v2_err_pl(k+1) = err_i;

    u_v2 = o2.u_int{1, 1}.doubleValue() / scale_u;
    u_diff_v(k+1) = abs(u_v2 - u_v1);

    % Feedback-OFF ablation step (same Q16 matrices, L(a_k - u_k) === 0!)
    m_nf = round((p.Cp * x_nf) * sf_q16) / sf_q16;
    u_nf = C_q16 * X_nf + Dm_q16 * m_nf;
    W_nf = round((As_q16 * X_nf + Bs_q16 * m_nf) * sf_q16) / sf_q16;

    % Apply identical -5 V, 40 ms bias injection (k = 25, 26) & +/- 12 V saturation
    bias_k = 0.0;
    if k >= sc.dist_k_start && k <= sc.dist_k_end
        bias_k = sc.dist_bias_v;
    end
    a_v1 = max(-p.u_max, min(p.u_max, u_v1 + bias_k));
    a_v2 = max(-p.u_max, min(p.u_max, u_v2 + bias_k));
    a_nf = max(-p.u_max, min(p.u_max, u_nf + bias_k));

    x_v1 = pd_nom.Phi_p * x_v1 + pd_nom.Gamma_o * a_prev_v1 + pd_nom.Gamma_n * a_v1;
    x_v2 = pd_nom.Phi_p * x_v2 + pd_nom.Gamma_o * a_prev_v2 + pd_nom.Gamma_n * a_v2;
    x_nf = pd_nom.Phi_p * x_nf + pd_nom.Gamma_o * a_prev_nf + pd_nom.Gamma_n * a_nf;

    % Variant 1 feedback update (client holds L)
    fb1 = c.L * (a_v1 - u_v1);
    fb1_int = cell(nx, 1);
    for j = 1:nx, fb1_int{j, 1} = BigInteger.valueOf(int64(round(fb1(j) * scale_x))); end
    [X1_s1, X1_s2] = core1.add_feedback_shares(o1.W1, o1.W2, fb1_int, mat1);

    % Variant 2 commit: W_k stays in shares; client ONLY shares scalar (a_k - u_k) without knowing L!
    W2_s1 = o2.W1; W2_s2 = o2.W2;
    W2_int_pl = W2_pl;
    diff_fp = core2.encode_double_mat(a_v2 - u_v2);
    diff_prev_int = core2.decode_signed_mat(diff_fp);
    [dp_s1, dp_s2] = core2.share_mat(diff_fp);

    % Feedback-OFF commit: omits L*(a_k - u_k) completely
    X_nf = W_nf;

    a_prev_v1 = a_v1; a_prev_v2 = a_v2; a_prev_nf = a_nf;
end

% Quantify Feedback-ON vs Feedback-OFF ablation metrics after k = 25 disturbance onset
idx_post = (sc.dist_k_start + 1):N;
fb_on_peak_ang_deg  = max(abs(ang_v1_deg(idx_post)));
fb_off_peak_ang_deg = max(abs(ang_nf_deg(idx_post)));
fb_on_peak_pos_mm   = max(abs(pos_v1_mm(idx_post)));
fb_off_peak_pos_mm  = max(abs(pos_nf_mm(idx_post)));
fb_on_tail_rms_deg  = sqrt(mean(ang_v1_deg(idx_post).^2));
fb_off_tail_rms_deg = sqrt(mean(ang_nf_deg(idx_post).^2));
idx_last_on  = find(abs(ang_v1_deg) > 0.5, 1, 'last');
idx_last_off = find(abs(ang_nf_deg) > 0.5, 1, 'last');
fb_on_t_rec_s  = (idx_last_on  - sc.dist_k_start) * t.Ts;
fb_off_t_rec_s = (idx_last_off - sc.dist_k_start) * t.Ts;

%% Part B: Exact STM32F103 Communication, Latency & Unified 20 KB SRAM Budget (V1 vs V2)
be8 = 32; be6 = 24;
v1_pref_b8 = hw.hdr_std_bytes + (nr * (nx + nm)     + nx)     * be8; % 747 B (exact Table Ch. 4!)
v2_pref_b8 = hw.hdr_std_bytes + (nr * (nx_ext + nm) + nx_ext) * be8; % 907 B (+21.4%)
v1_suff_b8 = hw.hdr_std_bytes + nm * be8;                             % 75 B (unchanged in V2!)

% Online latency (calibrated DES plateau): IDENTICAL for V1 and V2 (+0.0% online penalty!)
des_v1_8 = ip570_des_scheduler(cfg, 7.0, 5, struct('nw', 8, 'enable_mat_bg', false));
v1_bon8_ms = des_v1_8.prop1_b_online_ms;
v2_bon8_ms = v1_bon8_ms;

% Prefix time increase at nw=8: +160 B peer SPI (0.569 ms) + +12 P1 mults (0.511 ms) - smaller fb frame (0.228 ms)
t_pref_wire_inc8 = (v2_pref_b8 - v1_pref_b8) * 8 / hw.spi_hz * 1e3;
t_pref_ar_inc8   = (3 * nr * nu * hw.cycles_mul_ref8) / hw.f_cpu_hz * 1e3;
t_fb_wire_save8  = ((nx - nu) * be8) * 8 / hw.spi_hz * 1e3; % client sends 1 scalar instead of 3!
v2_Lambda_delta8_ms = t_pref_wire_inc8 + t_pref_ar_inc8 - t_fb_wire_save8;

% Unified Party 2 static SRAM formula (exact match to Table 4.2 & Exp 4, ChaCha20 local mask derivation):
%   S_P2^V1 = B_fixed (14080) + 16 + [4*(nr + 2*nx) + 3*nr*nd + 5*nx] * (4*nw)
%   S_P2^V2 = S_P2^V1 + (3*nr*nu + 3*nu) * (4*nw)
%   (4-slot pool stores ONLY Z_k, r', r'' so it is invariant under V2; V2 expands single-copy matrix +
%    TX/RX peer prefix buffers + held scalar share <a_{k-1}-u_{k-1}>_2 by 3*nr*nu + 3*nu = 15 elems!)
nd_v1 = nx + nm;
n_elem_v1 = 4 * (nr + 2 * nx) + 3 * nr * nd_v1 + 5 * nx; % 40 + 75 = 115 elems at IP570
n_elem_v2_inc = 3 * nr * nu + 3 * nu;                    % 15 elems at IP570
sram_fixed = hw.sram_p2_fixed_base_bytes + hw.sram_p2_pool_meta_bytes; % 14096 B

sram_v1_nw8 = sram_fixed + n_elem_v1 * be8;                  % 17776 B (exact Table 4.2, free 2704 B)
sram_v2_nw8 = sram_v1_nw8 + n_elem_v2_inc * be8;             % 18256 B (+480 B, free 2224 B < 20480 B)
sram_v1_nw6 = sram_fixed + n_elem_v1 * be6;                  % 16856 B (16.46 KB, free 3624 B)
sram_v2_nw6 = sram_v1_nw6 + n_elem_v2_inc * be6;             % 17216 B (16.81 KB, +360 B, free 3264 B)

%% Part C: IP570 (l_f, kappa) Pareto Plane (Q12..Q24 x kappa in {40, 80, 128})
lf_vec    = [12, 14, 16, 18, 20, 22, 24];
kappa_vec = [40, 80, 128];
n_lf = numel(lf_vec); n_kp = numel(kappa_vec);

quant_u_err   = zeros(n_lf, 1);
quant_ang_err = zeros(n_lf, 1);
for i = 1:n_lf
    [quant_u_err(i), quant_ang_err(i)] = measure_ip570_quant_err(cfg, pd_nom, lf_vec(i), 100);
end

% Reference half-period max operand from IP570 phasic analysis (Q22 baseline)
r_ref = ip570_phasic_analysis(cfg, t.Ts, t.Delta, fp.lf_tight, sc.eps_a_ripple_v);
max_op_half = r_ref.max_operand;
nd_bits = ceil(log2(p.nd));

nw_mat     = zeros(n_lf, n_kp);
bits_mat   = zeros(n_lf, n_kp);
margin_mat = zeros(n_lf, n_kp);

for i = 1:n_lf
    lf_i = lf_vec(i);
    ec_i = ceil(log2(fp.max_coeff * 2^lf_i));
    ev_i = ceil(log2(max_op_half * 2^lf_i));
    for j = 1:n_kp
        kp_j = kappa_vec(j);
        b_req = ec_i + ev_i + nd_bits + kp_j + 2;
        nw_ij = ceil((b_req + 2) / 32);
        des_ij = ip570_des_scheduler(cfg, 7.0, 5, struct('nw', nw_ij, 'enable_mat_bg', false));
        bits_mat(i, j)   = b_req;
        nw_mat(i, j)     = nw_ij;
        margin_mat(i, j) = t.Du * 1e3 - des_ij.prop1_b_online_ms;
    end
end

% Cumulative session TVD over 4096 cycles (3 truncations/cycle -> 12288 truncations)
N_tr_4096 = nx * 4096;
cum_tvd_log2 = log2(N_tr_4096) - kappa_vec;
q22_vs_q16_gain     = quant_u_err(3)   / max(quant_u_err(6),   1e-15);
q22_vs_q16_ang_gain = quant_ang_err(3) / max(quant_ang_err(6), 1e-15);

res3 = struct();
res3.ell_c_v2               = ell_c_v2;
res3.max_coeff_v2           = max(abs(c.M_main_v2(:)));
res3.v2_max_int_err_plain   = max(v2_err_pl);
res3.v2_all_nowrap          = v2_all_nowrap;
res3.v2_min_margin_bits     = v2_min_margin_bits;
res3.max_u_diff_v2_v1_V     = max(u_diff_v);
res3.max_ang_diff_v2_v1_deg = max(abs(ang_v2_deg - ang_v1_deg));
res3.fb_on_peak_ang_deg     = fb_on_peak_ang_deg;
res3.fb_off_peak_ang_deg    = fb_off_peak_ang_deg;
res3.fb_on_peak_pos_mm      = fb_on_peak_pos_mm;
res3.fb_off_peak_pos_mm     = fb_off_peak_pos_mm;
res3.fb_on_t_rec_s          = fb_on_t_rec_s;
res3.fb_off_t_rec_s         = fb_off_t_rec_s;
res3.fb_on_tail_rms_deg     = fb_on_tail_rms_deg;
res3.fb_off_tail_rms_deg    = fb_off_tail_rms_deg;
res3.v1_pref_bytes_nw8      = v1_pref_b8;
res3.v2_pref_bytes_nw8      = v2_pref_b8;
res3.pref_inc_pct_nw8       = 100 * (v2_pref_b8 - v1_pref_b8) / v1_pref_b8;
res3.v1_bon8_ms             = v1_bon8_ms;
res3.v2_bon8_ms             = v2_bon8_ms;
res3.v2_Lambda_delta8_ms    = v2_Lambda_delta8_ms;
res3.sram_v1_nw8_B          = sram_v1_nw8;
res3.sram_v2_nw8_B          = sram_v2_nw8;
res3.sram_v2_free_nw8_B     = hw.sram_total_bytes - sram_v2_nw8;
res3.sram_v1_nw6_B          = sram_v1_nw6;
res3.sram_v2_nw6_B          = sram_v2_nw6;
res3.sram_v2_fits_20kb      = (sram_v2_nw8 < hw.sram_total_bytes);
res3.lf_vec                 = lf_vec;
res3.kappa_vec              = kappa_vec;
res3.quant_u_err            = quant_u_err;
res3.quant_ang_err          = quant_ang_err;
res3.nw_mat                 = nw_mat;
res3.bits_mat               = bits_mat;
res3.margin_mat             = margin_mat;
res3.cum_tvd_4096_log2      = cum_tvd_log2;
res3.q22_k128_nw            = nw_mat(6, 3);
res3.q24_k128_nw            = nw_mat(7, 3);
res3.q22_vs_q16_gain        = q22_vs_q16_gain;
res3.q22_vs_q16_ang_gain    = q22_vs_q16_ang_gain;

fprintf('  Variant 2 (4x6, Hidden L, ell_c=%d): vs own plaintext = %g LSB (0 wrap, +%.1fb) | vs V1 max|du|=%.2e V\n', ...
    ell_c_v2, res3.v2_max_int_err_plain, v2_min_margin_bits, res3.max_u_diff_v2_v1_V);
fprintf('  FB-OFF ablation (-5V/40ms): peak|theta| %.3f->%.3f deg (+%.1f%%), t_rec %.2f->%.2f s, tail RMS %.4f->%.4f deg\n', ...
    fb_on_peak_ang_deg, fb_off_peak_ang_deg, 100*(fb_off_peak_ang_deg/fb_on_peak_ang_deg - 1), ...
    fb_on_t_rec_s, fb_off_t_rec_s, fb_on_tail_rms_deg, fb_off_tail_rms_deg);
fprintf('  STM32F103 (nw=8): Prefix %d->%d B (+%.1f%%), Online +0.0%% (%.2f ms), Lambda_fb +%.2f ms, P2 SRAM %d->%d B (free %d B)\n', ...
    v1_pref_b8, v2_pref_b8, res3.pref_inc_pct_nw8, v1_bon8_ms, v2_Lambda_delta8_ms, ...
    sram_v1_nw8, sram_v2_nw8, res3.sram_v2_free_nw8_B);
fprintf('  Pareto @ kappa=128: Q16->nw=%d, Q22->nw=%d (req %.1fx / ang %.1fx finer than Q16), Q24->nw=%d\n', ...
    nw_mat(3,3), nw_mat(6,3), q22_vs_q16_gain, q22_vs_q16_ang_gain, nw_mat(7,3));

%% Publication-Grade Figure 3 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): V1 vs V2 Equivalence + FB-OFF Ablation Under -5 V / 40 ms Disturbance
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [sc.dist_k_start*t.Ts, (sc.dist_k_end+1)*t.Ts, (sc.dist_k_end+1)*t.Ts, sc.dist_k_start*t.Ts], ...
    [-2.0, -2.0, 2.35, 2.35], st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.65, ...
    'DisplayName', '-5 V / 40 ms 偏置窗');
plot(ax1, t_vec, ang_nf_deg, '-.', 'Color', st.c_red,  'LineWidth', st.lw_main, ...
    'DisplayName', sprintf('关闭回执校正 (峰 %.2f^{\\circ})', fb_off_peak_ang_deg));
plot(ax1, t_vec, ang_v1_deg, '-',  'Color', st.c_dark, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', sprintf('变体 1 持 {\\it L} (峰 %.2f^{\\circ})', fb_on_peak_ang_deg));
plot(ax1, t_vec, ang_v2_deg, '--', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'DisplayName', '变体 2 藏 {\it L} (4\times6)');
text(ax1, 1.00, 2.26, sprintf('变体 2 等价: %g LSB (0 回绕)\n双变体差: %.1e V / %.1e^{\\circ}\n关校正退化: 峰+%.1f%%, 恢复+%.0f%%', ...
    res3.v2_max_int_err_plain, res3.max_u_diff_v2_v1_V, res3.max_ang_diff_v2_v1_deg, ...
    100*(fb_off_peak_ang_deg/fb_on_peak_ang_deg - 1), 100*(fb_off_t_rec_s/fb_on_t_rec_s - 1)), ...
    'FontName', st.font_name, 'FontSize', 6.4, 'Color', st.c_dark, ...
    'BackgroundColor', [1,1,1], 'EdgeColor', st.c_light_gray, 'Margin', 2.0, 'VerticalAlignment', 'top');
st.apply_axes(ax1, 'open');
xlim(ax1, [0, t_vec(end)]); ylim(ax1, [-1.65, 2.40]);
xlabel(ax1, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax1, 'IP570 摆杆倾角 \theta (^{\circ})', 'FontSize', st.font_size_label);
title(ax1, '(a) 双变体偏置闭环核验与关回执校正消融', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'southeast');
st.style_legend(lgd1, 'framed');
lgd1.FontSize = 6.2;

% Panel (b): Variant 1 vs Variant 2 Resource & STM32 20 KB SRAM Budget
ax2 = nexttile(tl, 2); hold(ax2, 'on');
yyaxis(ax2, 'left');
v1_m = [v1_suff_b8, v1_pref_b8, v1_bon8_ms, sram_v1_nw8/1024];
v2_m = [v1_suff_b8, v2_pref_b8, v2_bon8_ms, sram_v2_nw8/1024];
bh = bar(ax2, 1:4, [100*ones(1,4); 100*(v2_m./v1_m)]', 'grouped', 'BarWidth', 0.60, 'EdgeColor', 'none');
bh(1).FaceColor = st.c_blue;   bh(1).DisplayName = '变体 1: 持 {\it L} (4\times5, {\it n}_w=8)';
bh(2).FaceColor = st.c_purple; bh(2).DisplayName = '变体 2: 藏 {\it L} (4\times6, {\it n}_w=8)';
raw_lbl = {sprintf('%d B', v1_suff_b8), sprintf('%d\\rightarrow%d B', v1_pref_b8, v2_pref_b8), ...
           sprintf('%.2f ms', v1_bon8_ms), sprintf('%.1f\\rightarrow%.1f KB', sram_v1_nw8/1024, sram_v2_nw8/1024)};
for k_b = 1:4
    pct_b = 100 * (v2_m(k_b)/v1_m(k_b) - 1);
    top_y = 100 * (v2_m(k_b)/v1_m(k_b));
    % Place delta % cleanly above bar (clear of the 115.2% 20-KB reference line and right spine)
    y_lbl = max(top_y + 3.5, 118.5);
    if k_b == 2, y_lbl = top_y + 3.5; end
    x_off = 0.12;
    if k_b == 4, x_off = -0.02; end
    text(ax2, k_b + x_off, y_lbl, sprintf('%+.1f%%\n(%s)', pct_b, raw_lbl{k_b}), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.0, 'Color', st.c_purple, ...
        'BackgroundColor', [1, 1, 1], 'Margin', 0.6);
end
ylabel(ax2, '相对变体 1 基准 (%)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_dark;
ylim(ax2, [0, 198]);

yyaxis(ax2, 'right');
yline(ax2, 20.0, '--', 'Color', st.c_red, 'LineWidth', 1.15, 'DisplayName', 'STM32F103 20 KB SRAM 上限');
ylabel(ax2, 'P2 片上 SRAM 占用参考 (KB)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_red;
ylim(ax2, [0, 198.0 * (sram_v1_nw8 / 1024.0) / 100.0]);

st.apply_axes(ax2, 'boxed');
xticks(ax2, 1:4);
xticklabels(ax2, {'在线后缀', '状态前缀', '在线延迟', 'P2 SRAM'});
title(ax2, '(b) 全隐藏 {\it L} 代价隔离在前缀且满足 20 KB SRAM', 'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'north', 'NumColumns', 2);
st.style_legend(lgd2, 'framed');
lgd2.FontSize = 6.0;

% Panel (c): IP570 Quantization Error vs 32-bit Word Count Pareto Knee (kappa=128)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
yyaxis(ax3, 'left');
semilogy(ax3, lf_vec, quant_u_err, 'o-', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', 'w', 'MarkerSize', 5.0, 'DisplayName', '请求误差 max|{\it du}| (V)');
semilogy(ax3, lf_vec, quant_ang_err, 's--', 'Color', st.c_green, 'LineWidth', st.lw_sub, ...
    'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', 'w', 'MarkerSize', 4.6, 'DisplayName', '摆角误差 max|\Delta\theta| (^{\circ})');
ylabel(ax3, '相对双精度量化误差 (对数)', 'FontSize', st.font_size_label);
ax3.YColor = st.c_blue;
set(ax3, 'YScale', 'log');
ylim(ax3, [1e-5, 2.0]);

yyaxis(ax3, 'right');
stairs(ax3, lf_vec, nw_mat(:, 3), '-', 'Color', st.c_red, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '\kappa=128 机器字数 {\it n}_w');
plot(ax3, 22, nw_mat(6, 3), 'p', 'MarkerSize', 10.0, 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'DisplayName', 'Q22 (6 字帕累托拐点)');
ylabel(ax3, '32 位机器字数 {\it n}_w', 'FontSize', st.font_size_label);
ax3.YColor = st.c_red;
ylim(ax3, [4.5, 8.2]); yticks(ax3, 5:8);

st.apply_axes(ax3, 'boxed');
xlim(ax3, [11.5, 24.5]); xticks(ax3, lf_vec);
xlabel(ax3, '定点小数位宽 {\it l}_f (Q 格式)', 'FontSize', st.font_size_label);
title(ax3, '(c) IP570 精度与机器字数帕累托权衡 (\kappa = 128)', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'southwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.3;

% Panel (d): (l_f, kappa) Word-Count & STM32 Online Margin Heatmap (n_w in 3..7)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
imagesc(ax4, 1:n_kp, 1:n_lf, nw_mat);
set(ax4, 'YDir', 'normal');
cmap_3to7 = [
    0.925, 0.953, 0.976; % n_w=3 (pale ice)
    0.780, 0.882, 0.945; % n_w=4 (soft sky)
    0.530, 0.745, 0.875; % n_w=5 (academic light blue)
    0.196, 0.565, 0.686; % n_w=6 (deep teal-blue - Q22 Pareto knee!)
    0.865, 0.560, 0.255  % n_w=7 (warm amber-orange - word jump!)
];
colormap(ax4, cmap_3to7);
cb = colorbar(ax4);
st.style_colorbar(cb, '32 位字数 {\it n}_w');
cb.Ticks = 3:7;
clim(ax4, [2.5, 7.5]);
for i = 1:n_lf
    for j = 1:n_kp
        if nw_mat(i, j) == 6
            tcol = 'w';
        else
            tcol = st.c_dark;
        end
        text(ax4, j, i + 0.17, sprintf('{\\it n}_w=%d', nw_mat(i, j)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontName', st.font_name, 'FontSize', 7.1, 'Color', tcol);
        text(ax4, j, i - 0.19, sprintf('(+%.2f ms)', margin_mat(i, j)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontName', st.font_name, 'FontSize', 6.5, 'Color', tcol);
    end
end
rectangle(ax4, 'Position', [2.52, 5.52, 0.96, 0.96], 'EdgeColor', st.c_red, 'LineWidth', 2.0);
st.apply_axes(ax4, 'boxed');
ax4.XGrid = 'off'; ax4.YGrid = 'off';
xlim(ax4, [0.5, n_kp + 0.5]); ylim(ax4, [0.5, n_lf + 0.5]);
xticks(ax4, 1:n_kp);
xticklabels(ax4, {'\kappa=40 (2^{-26})', '\kappa=80 (2^{-66})', '\kappa=128 (2^{-114})'});
yticks(ax4, 1:n_lf);
yticklabels(ax4, {'Q12', 'Q14', 'Q16', 'Q18', 'Q20', 'Q22*', 'Q24'});
xlabel(ax4, '统计安全参数 \kappa (4096 拍累计 TVD)', 'FontSize', st.font_size_label);
ylabel(ax4, '定点格式', 'FontSize', st.font_size_label);
title(ax4, '(d) ({\it l}_f, \kappa) 字数分布与 {\it D}_u=9 ms 余量*', 'FontSize', st.font_size_title);

st.save_figure(fig, fig_dir, 'fig_mcu3_hidden_L_and_pareto');
close(fig);
end

function out = step_v2_2pc(core, Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx_trunc, Wt_raw)
mat_tr = mat;
mat_tr.r1 = mat.r1(1:nx_trunc, 1); mat_tr.r2 = mat.r2(1:nx_trunc, 1);
mat_tr.rp1 = mat.rp1(1:nx_trunc, 1); mat_tr.rp2 = mat.rp2(1:nx_trunc, 1);
mat_tr.r_signed = mat.r_signed(1:nx_trunc, 1); mat_tr.rp_signed = mat.rp_signed(1:nx_trunc, 1);
out = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_tr, nu, nx_trunc, Wt_raw);
end

function [u_int, W_int, Wt_raw] = step_v2_plain(Mx_int, Mm_int, aug_int, m_int, mat, nu, nx_trunc, scale_bi, scale_half_bi)
import java.math.BigInteger;
nr = nu + nx_trunc;
yt = cell(nr, 1);
for i = 1:nr
    acc = BigInteger.ZERO;
    for j = 1:numel(aug_int), acc = acc.add(Mx_int{i, j}.multiply(aug_int{j, 1})); end
    for j = 1:numel(m_int),   acc = acc.add(Mm_int{i, j}.multiply(m_int{j, 1})); end
    yt{i, 1} = acc;
end
u_int  = yt(1:nu, 1);
Wt_raw = yt(nu+1:nu+nx_trunc, 1);
W_int  = cell(nx_trunc, 1);
for j = 1:nx_trunc
    val = yt{nu + j, 1}.add(mat.rp_signed{j, 1});
    rem_pos = val.mod(scale_bi);
    if rem_pos.compareTo(scale_half_bi) >= 0, ej = rem_pos.subtract(scale_bi); else, ej = rem_pos; end
    W_int{j, 1} = val.subtract(ej).divide(scale_bi);
end
end

function [max_u_err, max_ang_err] = measure_ip570_quant_err(cfg, pd, lf, N)
p = cfg.plant; c = cfg.ctrl; sc = cfg.scenario;
sf = 2^lf;
C_q  = round(c.C  * sf) / sf; Dm_q = round(c.Dm * sf) / sf;
As_q = round(c.As * sf) / sf; Bs_q = round(c.Bs * sf) / sf;

x_q = sc.x0_nominal; x_d = sc.x0_nominal;
z0 = [sc.x0_nominal([2, 4]) - c.J * sc.x0_nominal([1, 3]); 0.0];
X_q = round(z0 * sf) / sf; X_d = z0;
ap_q = 0.0; ap_d = 0.0;
max_u_err = 0.0; max_ang_err = 0.0;

for k = 0:(N - 1)
    max_ang_err = max(max_ang_err, abs(rad2deg(x_q(3) - x_d(3))));
    mq = round((p.Cp * x_q) * sf) / sf; md = p.Cp * x_d;
    Xq_r = round(X_q * sf) / sf;
    uq = C_q * Xq_r + Dm_q * mq;
    Wq = round((As_q * Xq_r + Bs_q * mq) * sf) / sf;
    ud = c.C * X_d + c.Dm * md;
    Wd = c.As * X_d + c.Bs * md;

    max_u_err = max(max_u_err, abs(uq - ud));
    bias_k = 0.0;
    if k >= sc.dist_k_start && k <= sc.dist_k_end, bias_k = sc.dist_bias_v; end
    aq = max(-p.u_max, min(p.u_max, uq + bias_k));
    ad = max(-p.u_max, min(p.u_max, ud + bias_k));

    x_q = pd.Phi_p * x_q + pd.Gamma_o * ap_q + pd.Gamma_n * aq;
    x_d = pd.Phi_p * x_d + pd.Gamma_o * ap_d + pd.Gamma_n * ad;
    X_q = Wq + round((c.L * (aq - uq)) * sf) / sf;
    X_d = Wd + c.L * (ad - ud);
    ap_q = aq; ap_d = ad;
end
end
