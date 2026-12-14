function res2 = mcu_exp2_phase_bitwidth_coupling(cfg, fig_dir)
%MCU_EXP2_PHASE_BITWIDTH_COUPLING Exp 2: Reverse coupling from actuation phase
%   Delta/T_s -> l1 disturbance amplification -> operand envelope B_xi ->
%   prime modulus bit-width & 6->7 word jump on the AUTHENTIC IP570 Profile 52
%   controller under compact Q22 (kappa = 128, 50 mV PWM drive ripple).
%
%   Directly closes the Chapter 4 Sec. 4.5.1 open question:
%   - Hardware used generous 8-word p = 2^255-19, observing ell_v: 18->19 without
%     crossing a 32-bit word boundary.
%   - Under compact 6-word p_6 = 2^191-19 (Q22, ell_c=33, kappa=128), delaying
%     Delta/T_s from 0.50 toward 1.00 keeps the request strictly unsaturated
%     (B_u <= 10.63 V < 12 V), yet triggers BOTH:
%       1) conservative integer 6->7 jump (floor(log2 p)>=191 > 190) around 0.916,
%       2) exact Eq. (3.6) breakdown & genuine p_6 modular wraparound around 0.992!
%   - Controlled same-phase 6-word vs 7-word java.math.BigInteger 2PC runs
%     isolate the pure bit-width penalty on STM32F103.

import java.math.BigInteger;

fprintf('\n=== [MCU Exp 2] IP570 Tight 6-Word Reverse Phase->Bit-Width Coupling & Wraparound Study ===\n');
p  = cfg.plant;
t  = cfg.timing;
fp = cfg.fp;
hw = cfg.hw;
sc = cfg.scenario;

lf = fp.lf_tight; % Q22 -> ell_c = 33; at Delta/Ts = 0.50, ell_v = 24 -> cons = 190 <= 190 (6-word!)
nd_bits = ceil(log2(p.nd)); % 3

%% 1. Dense Normalized Phase Sweep Delta/Ts in [0, 1.00]
ratios = unique([linspace(0.0, 0.85, 86), 0.85:0.002:1.00]');
n_pts  = numel(ratios);

rho_arr         = NaN(n_pts, 1);
alpha_arr       = NaN(n_pts, 1);
l1_u_ea_arr     = NaN(n_pts, 1);
max_op_arr      = NaN(n_pts, 1);
max_Bu_arr      = NaN(n_pts, 1);
unsat_arr       = false(n_pts, 1);
bits_exact_cont = NaN(n_pts, 1);
bits_exact_int  = NaN(n_pts, 1);
bits_cons       = NaN(n_pts, 1);
nw_cons_arr     = NaN(n_pts, 1);
nw_exact_arr    = NaN(n_pts, 1);

for i = 1:n_pts
    r = ip570_phasic_analysis(cfg, t.Ts, ratios(i) * t.Ts, lf, sc.eps_a_ripple_v);
    rho_arr(i)         = r.rho;
    alpha_arr(i)       = r.alpha;
    l1_u_ea_arr(i)     = r.l1_u_eps_a;
    max_op_arr(i)      = r.max_operand;
    max_Bu_arr(i)      = r.max_B_u;
    unsat_arr(i)       = r.is_unsaturated;
    bits_exact_cont(i) = r.min_log2_p_exact;
    bits_exact_int(i)  = r.min_log2_p_exact_int;
    bits_cons(i)       = r.min_floor_log2_p;
    nw_cons_arr(i)     = r.nw;
    nw_exact_arr(i)    = r.nw_exact;
end

r_half = ip570_phasic_analysis(cfg, t.Ts, 0.50 * t.Ts, lf, sc.eps_a_ripple_v);
r_full = ip570_phasic_analysis(cfg, t.Ts, 1.00 * t.Ts, lf, sc.eps_a_ripple_v);

idx_j_cons  = find(nw_cons_arr >= 7, 1, 'first');
jump_cons   = ratios(idx_j_cons);
idx_j_exact = find(nw_exact_arr >= 7, 1, 'first');
jump_exact  = ratios(idx_j_exact);

%% 2. Controlled Same-Phase 6-Word (2^191-19) vs 7-Word (2^223-235) BigInteger 2PC
sp_ratios = [0.50, 0.85, 0.95, 0.996];
n_sp = numel(sp_ratios);
two_bi = BigInteger.valueOf(2);
p6_bi  = two_bi.pow(191).subtract(BigInteger.valueOf(19));
p7_bi  = two_bi.pow(223).subtract(BigInteger.valueOf(235));
log2_p6 = 191.0 + log2(1.0 - 19 * 2^(-191));

sp_rows = struct( ...
    'phase_ratio', {}, 'Delta_ms', {}, 'rho', {}, 'l1_u_ea', {}, 'max_Bu', {}, ...
    'max_op', {}, 'ell_v', {}, 'By_bits', {}, 'eq_exact_rhs', {}, 'eq_cons_rhs', {}, ...
    'p6_pass_exact', {}, 'p6_pass_cons', {}, ...
    'wc_p6_margin_bits', {}, 'wc_p6_no_wrap', {}, 'wc_p6_corrupted', {}, ...
    'wc_p7_margin_bits', {}, 'wc_p7_no_wrap', {}, ...
    'p6_max_premod_bits', {}, 'p6_margin_bits', {}, 'p6_no_wrap', {}, 'p6_int_err', {}, ...
    'p7_max_premod_bits', {}, 'p7_margin_bits', {}, 'p7_no_wrap', {}, 'p7_int_err', {}, ...
    'b_online_nw6_ms', {}, 'b_online_nw7_ms', {}, 'margin_Du9_nw6_ms', {}, 'margin_Du9_nw7_ms', {});

for idx_s = 1:n_sp
    dr  = sp_ratios(idx_s);
    D_s = dr * t.Ts;
    pd_s = ip570_phasic_analysis(cfg, t.Ts, D_s, lf, sc.eps_a_ripple_v);
    By_bits_s = pd_s.By_bits;

    m6 = run_ip570_2pc_same_phase(cfg, D_s, lf, 191, 19,  By_bits_s, 60);
    m7 = run_ip570_2pc_same_phase(cfg, D_s, lf, 223, 235, By_bits_s, 60);
    wc6_s = test_corner_wrap(191, 19,  lf, fp.kappa, By_bits_s);
    wc7_s = test_corner_wrap(223, 235, lf, fp.kappa, By_bits_s);

    % Same-phase STM32 online latency at n_w = 6 vs n_w = 7 via calibrated DES (h_release = 7.0 ms plateau)
    des6 = ip570_des_scheduler(cfg, 7.0, 5, struct('nw', 6, 'enable_mat_bg', false));
    des7 = ip570_des_scheduler(cfg, 7.0, 5, struct('nw', 7, 'enable_mat_bg', false));

    rhs_bi = two_bi.pow(fp.kappa).add(BigInteger.ONE).multiply(two_bi.pow(By_bits_s)).shiftLeft(1);
    row = struct();
    row.phase_ratio        = dr;
    row.Delta_ms           = D_s * 1e3;
    row.rho                = pd_s.rho;
    row.l1_u_ea            = pd_s.l1_u_eps_a;
    row.max_Bu             = pd_s.max_B_u;
    row.max_op             = pd_s.max_operand;
    row.ell_v              = pd_s.ell_v;
    row.By_bits            = By_bits_s;
    row.eq_exact_rhs       = pd_s.min_log2_p_exact_int;
    row.eq_cons_rhs        = pd_s.min_floor_log2_p;
    row.p6_pass_exact      = (p6_bi.subtract(BigInteger.ONE).compareTo(rhs_bi) >= 0);
    row.p6_pass_cons       = (190 >= pd_s.min_floor_log2_p);
    row.wc_p6_margin_bits  = wc6_s.margin_bits;
    row.wc_p6_no_wrap      = wc6_s.no_wrap;
    row.wc_p6_corrupted    = wc6_s.corrupted;
    row.wc_p7_margin_bits  = wc7_s.margin_bits;
    row.wc_p7_no_wrap      = wc7_s.no_wrap;
    row.p6_max_premod_bits = m6.max_premod_bits;
    row.p6_margin_bits     = m6.min_margin_bits;
    row.p6_no_wrap         = m6.all_no_wrap;
    row.p6_int_err         = m6.max_int_err;
    row.p7_max_premod_bits = m7.max_premod_bits;
    row.p7_margin_bits     = m7.min_margin_bits;
    row.p7_no_wrap         = m7.all_no_wrap;
    row.p7_int_err         = m7.max_int_err;
    row.b_online_nw6_ms    = des6.prop1_b_online_ms;
    row.b_online_nw7_ms    = des7.prop1_b_online_ms;
    row.margin_Du9_nw6_ms  = t.Du * 1e3 - des6.prop1_b_online_ms;
    row.margin_Du9_nw7_ms  = t.Du * 1e3 - des7.prop1_b_online_ms;
    sp_rows(idx_s) = row;

    fprintf(['  Delta/Ts=%.3f: B_u=%.2fV, ell_v=%d, Exact=%.2f, Cons=%d | ', ...
        '6w(ex=%d,cn=%d,wc_mgn=%+.2fb,wc_nowrap=%d) | 7w(wc_mgn=%+.2fb,wc_nowrap=%d) | b_on: %.2f->%.2f ms\n'], ...
        dr, pd_s.max_B_u, pd_s.ell_v, pd_s.min_log2_p_exact_int, pd_s.min_floor_log2_p, ...
        row.p6_pass_exact, row.p6_pass_cons, wc6_s.margin_bits, wc6_s.no_wrap, ...
        wc7_s.margin_bits, wc7_s.no_wrap, row.b_online_nw6_ms, row.b_online_nw7_ms);
end

%% 3. Worst-Case Corner Wraparound & Deliberate +/- Overflow Negative Unit Tests
ell_c_q22 = fp.ell_c_q22; % 33
wc_p6_e25 = test_corner_wrap(191, 19,  lf, fp.kappa, ell_c_q22 + 25 + nd_bits); % By=61 (safe in p6!)
wc_p6_e26 = test_corner_wrap(191, 19,  lf, fp.kappa, ell_c_q22 + 26 + nd_bits); % By=62 (WRAPS in p6!)
wc_p7_e26 = test_corner_wrap(223, 235, lf, fp.kappa, ell_c_q22 + 26 + nd_bits); % By=62 (safe in p7!)

core6_diag = secure_2pc_core(191, 19, lf, fp.kappa, 202602, ell_c_q22 + 24 + nd_bits);
ovf_test   = core6_diag.test_overflow_detection();

% Deterministic pure 6w -> 7w STM32 penalty on IP570 (4x5)
rep6 = protocol_analytics(p.nx, p.nm, p.nu, 6, hw, t.Ts, t.Delta, t.Du);
rep7 = protocol_analytics(p.nx, p.nm, p.nu, 7, hw, t.Ts, t.Delta, t.Du);
rep8 = protocol_analytics(p.nx, p.nm, p.nu, 8, hw, t.Ts, t.Delta, t.Du);

res2 = struct();
res2.lf                      = lf;
res2.ell_c                   = ell_c_q22;
res2.half_rho                = r_half.rho;
res2.full_rho                = r_full.rho;
res2.half_l1_u_ea            = r_half.l1_u_eps_a;
res2.full_l1_u_ea            = r_full.l1_u_eps_a;
res2.half_max_Bu             = r_half.max_B_u;
res2.full_max_Bu             = r_full.max_B_u;
res2.full_unsaturated        = r_full.is_unsaturated;
res2.half_nw                 = r_half.nw;
res2.jump_cons_ratio         = jump_cons;
res2.jump_exact_ratio        = jump_exact;
res2.same_phase_table        = sp_rows;
res2.wc_e25_p6_nowrap        = wc_p6_e25.no_wrap;
res2.wc_e26_p6_wraps         = ~wc_p6_e26.no_wrap;
res2.wc_e26_p6_corrupted     = wc_p6_e26.corrupted;
res2.wc_e26_p7_nowrap        = wc_p7_e26.no_wrap;
res2.ovf_neg_test_passed     = ovf_test.negative_test_passed;
res2.prefix_bytes_nw6        = rep6.bytes_prefix_dir;
res2.prefix_bytes_nw7        = rep7.bytes_prefix_dir;
res2.prefix_bytes_nw8        = rep8.bytes_prefix_dir;
res2.comm_prefix_inc_6to7_pct = 100 * (rep7.bytes_prefix_dir - rep6.bytes_prefix_dir) / rep6.bytes_prefix_dir;
res2.arith_mul_inc_6to7_pct  = 100 * ((7/6)^2 - 1);
res2.p1_arith_inc_6to7_pct   = 100 * (rep7.t_p1_arith_total_ms - rep6.t_p1_arith_total_ms) / rep6.t_p1_arith_total_ms;
res2.pure_online_lat_pen_ms  = sp_rows(1).b_online_nw7_ms - sp_rows(1).b_online_nw6_ms;

fprintf('  Conservative 6->7 jump at Delta/Ts=%.3f | Exact Eq.(3.6) 6->7 breakdown at Delta/Ts=%.3f (both B_u < 12 V!)\n', ...
    jump_cons, jump_exact);
fprintf('  Corner test: ell_v=25 p6 nowrap=%d (+%.2fb) | ell_v=26 p6 wraps=%d (corrupt=%d), p7 nowrap=%d (+%.2fb)\n', ...
    wc_p6_e25.no_wrap, wc_p6_e25.margin_bits, ~wc_p6_e26.no_wrap, wc_p6_e26.corrupted, ...
    wc_p7_e26.no_wrap, wc_p7_e26.margin_bits);
fprintf('  Pure 6w->7w STM32 penalty: b_on +%.2f ms | Prefix %d->%d B (+%.1f%%) | O(n_w^2) mul +%.1f%%\n', ...
    res2.pure_online_lat_pen_ms, rep6.bytes_prefix_dir, rep7.bytes_prefix_dir, ...
    res2.comm_prefix_inc_6to7_pct, res2.arith_mul_inc_6to7_pct);

%% Publication-Grade Figure 2 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Spectral Radius & Continuous Decay Rate of Real IP570 Controller
ax1 = nexttile(tl, 1); hold(ax1, 'on');
yyaxis(ax1, 'left');
plot(ax1, ratios, rho_arr, '-', 'Color', st.c_blue, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '增广闭环谱半径 \rho(\Psi)');
yline(ax1, 1.0, '--', 'Color', st.c_red, 'LineWidth', 1.1, 'DisplayName', '稳定边界 \rho = 1');
plot(ax1, 0.50, r_half.rho, 'o', 'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.2, 'DisplayName', sprintf('半周期 (\\rho=%.5f)', r_half.rho));
plot(ax1, 1.00, r_full.rho, 'd', 'MarkerFaceColor', st.c_red, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.2, 'DisplayName', sprintf('整拍 (\\rho=%.5f)', r_full.rho));
ylabel(ax1, '谱半径 \rho(\Psi)', 'FontSize', st.font_size_label);
ax1.YColor = st.c_blue;
ylim(ax1, [0.975, 1.003]);

yyaxis(ax1, 'right');
plot(ax1, ratios, alpha_arr, '--', 'Color', st.c_orange, 'LineWidth', st.lw_sub + 0.2, ...
    'DisplayName', '等效连续衰减率 \alpha (s^{-1})');
ylabel(ax1, '等效衰减率 \alpha (s^{-1})', 'FontSize', st.font_size_label);
ax1.YColor = st.c_orange;
ylim(ax1, [0.0, 1.25]);

st.apply_axes(ax1, 'boxed');
xlim(ax1, [0.0, 1.02]);
xlabel(ax1, '归一化施加相位 \Delta / {\it T}_s (IP570, {\it T}_s = 20 ms)', 'FontSize', st.font_size_label);
title(ax1, '(a) 实机固定控制器在不同施加相位下的主导模态退化', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'west');
st.style_legend(lgd1, 'framed');
lgd1.FontSize = 6.3;

% Panel (b): l1 Disturbance Gain & Full-Horizon Operand Envelope (Strictly Unsaturated!)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
yyaxis(ax2, 'left');
semilogy(ax2, ratios, l1_u_ea_arr, '-', 'Color', st.c_blue, 'LineWidth', st.lw_main + 0.1, ...
    'DisplayName', '{\it l}_1 扰动增益 (\epsilon_{\it a}\rightarrow{\it u}_k)');
ylabel(ax2, '{\it l}_1 扰动放大增益', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
set(ax2, 'YScale', 'log');
ylim(ax2, [2, 300]);

yyaxis(ax2, 'right');
plot(ax2, ratios, max_op_arr, '--', 'Color', st.c_orange, 'LineWidth', st.lw_main, ...
    'DisplayName', '操作数包络 max|op| (V)');
yline(ax2, 4.0, ':',  'Color', st.c_red,    'LineWidth', 1.2, 'DisplayName', '保守跃迁界 4.0 ({\it l}_v: 24\rightarrow25)');
yline(ax2, 8.0, '-.', 'Color', st.c_purple, 'LineWidth', 1.15,'DisplayName', '精确越界 8.0 ({\it l}_v: 25\rightarrow26)');
ylabel(ax2, '操作数幅值包络 (V，未饱和 <12 V)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_orange;
ylim(ax2, [2.0, 11.8]);

st.apply_axes(ax2, 'boxed');
xlim(ax2, [0.0, 1.02]);
xlabel(ax2, '归一化施加相位 \Delta / {\it T}_s', 'FontSize', st.font_size_label);
title(ax2, '(b) 扰动放大 (5.6\rightarrow156.0) 与未饱和操作数包络抬升', 'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'northwest');
st.style_legend(lgd2, 'framed');
lgd2.FontSize = 6.3;

% Panel (c): Exact Eq. (3.6) vs Conservative Eq. (3.7) Bit-Width & 6->7 Word Jump
ax3 = nexttile(tl, 3); hold(ax3, 'on');
yyaxis(ax3, 'left');
plot(ax3, ratios, bits_exact_cont, '-.', 'Color', [0.00, 0.56, 0.50], 'LineWidth', 1.4, ...
    'DisplayName', '精确式(3.6) 连续下界');
stairs(ax3, ratios, bits_exact_int, '-', 'Color', st.c_purple, 'LineWidth', 1.6, ...
    'DisplayName', '精确式(3.6) 整数 {\it l}_v 界');
stairs(ax3, ratios, bits_cons, '--', 'Color', st.c_blue, 'LineWidth', 1.6, ...
    'DisplayName', '保守式(3.7) 工程选型下界');
yline(ax3, 190.0, ':', 'Color', st.c_red, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax3, log2_p6, '-.', 'Color', st.c_dark, 'LineWidth', 1.0, ...
    'DisplayName', '6 字精确界 log_2(2^{191}-19)\approx191.0');
ylabel(ax3, '所需素域模数位宽 (bit)', 'FontSize', st.font_size_label);
ax3.YColor = st.c_blue;
ylim(ax3, [188.2, 193.5]);

yyaxis(ax3, 'right');
stairs(ax3, ratios, nw_cons_arr,  '-', 'Color', st.c_red,   'LineWidth', 1.75, ...
    'DisplayName', sprintf('保守升字 (%.3f 换7字)', jump_cons));
stairs(ax3, ratios, nw_exact_arr, ':', 'Color', st.c_green, 'LineWidth', 1.75, ...
    'DisplayName', sprintf('精确失效 (%.3f 须7字)', jump_exact));
ylabel(ax3, '32 位机器字数 {\it n}_w', 'FontSize', st.font_size_label);
ax3.YColor = st.c_red;
ylim(ax3, [5.5, 7.6]); yticks(ax3, [6, 7]);
yticklabels(ax3, {'6 (2^{191}-19)', '7 (2^{223}-235)'});

st.apply_axes(ax3, 'boxed');
xlim(ax3, [0.45, 1.01]);
xlabel(ax3, '归一化施加相位 \Delta / {\it T}_s (Q22, \kappa = 128)', 'FontSize', st.font_size_label);
title(ax3, '(c) IP570 紧 6 字素域的保守换档与精确越界阈值', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.2;

% Panel (d): Controlled Same-Phase 6-Word vs 7-Word BigInteger Verification & Pure Cost
ax4 = nexttile(tl, 4); hold(ax4, 'on');
yyaxis(ax4, 'left');
mgn6_arr = [sp_rows.margin_Du9_nw6_ms];
mgn7_arr = [sp_rows.margin_Du9_nw7_ms];
bh = bar(ax4, 1:n_sp, [mgn6_arr; mgn7_arr]', 'grouped', 'BarWidth', 0.54, 'EdgeColor', 'none');
bh(1).FaceColor = st.c_blue; bh(1).DisplayName = '6 字 {\it p}_6: {\it D}_u(9)-{\it b}_{on}';
bh(2).FaceColor = st.c_red;  bh(2).DisplayName = sprintf('7 字 {\\it p}_7: 字乘+%.1f%% / 前缀+%.1f%%', ...
    res2.arith_mul_inc_6to7_pct, res2.comm_prefix_inc_6to7_pct);
for k_s = 1:n_sp
    text(ax4, k_s - 0.14, mgn6_arr(k_s) + 0.08, sprintf('%.2f', mgn6_arr(k_s)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.6, 'Color', st.c_blue);
    text(ax4, k_s + 0.14, mgn7_arr(k_s) + 0.08, sprintf('%.2f', mgn7_arr(k_s)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.6, 'Color', st.c_red);
end
ylabel(ax4, '固定 {\it D}_u=9 ms 在线余量* (ms)', 'FontSize', st.font_size_label);
ax4.YColor = st.c_blue;
ylim(ax4, [0, 5.8]);

yyaxis(ax4, 'right');
wc_mgn6 = [sp_rows.wc_p6_margin_bits];
wc_ok   = [sp_rows.wc_p6_no_wrap];
plot(ax4, 1:n_sp, wc_mgn6, '--', 'Color', st.c_green, 'LineWidth', st.lw_main, ...
    'DisplayName', '6 字最坏边界位宽余量 (bit)');
plot(ax4, find(wc_ok),  wc_mgn6(wc_ok),  'o', 'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', 'w', ...
    'MarkerSize', 5.6, 'HandleVisibility', 'off');
plot(ax4, find(~wc_ok), wc_mgn6(~wc_ok), 'x', 'Color', st.c_red, 'LineWidth', 1.8, ...
    'MarkerSize', 7.5, 'DisplayName', '6 字精确越界回绕点');
yline(ax4, 0.0, ':', 'Color', st.c_red, 'LineWidth', 1.0, 'HandleVisibility', 'off');
for k_s = 1:n_sp
    if sp_rows(k_s).wc_p6_no_wrap
        lbl_m = sprintf('+%.1f b\n(0回绕)', wc_mgn6(k_s));
        col_m = [0.00, 0.45, 0.33];
        y_off = 0.16;
    else
        lbl_m = sprintf('<0 b\n(越界回绕!)');
        col_m = st.c_red;
        y_off = 0.16;
    end
    text(ax4, k_s, wc_mgn6(k_s) + y_off, lbl_m, 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'FontName', st.font_name, 'FontSize', 6.3, 'Color', col_m);
end
ylabel(ax4, '6 字协议最坏取模前余量 (bit)', 'FontSize', st.font_size_label);
ax4.YColor = [0.00, 0.45, 0.33];
ylim(ax4, [-0.5, 3.6]);

st.apply_axes(ax4, 'boxed');
xticks(ax4, 1:n_sp);
xticklabels(ax4, {'0.50\newline(6w)', '0.85\newline(6w)', '0.95\newline(保守7w)', '0.996\newline(精确7w)'});
xlabel(ax4, '固定施加相位 \Delta / {\it T}_s (同相位 6 字 vs 7 字对照)', 'FontSize', st.font_size_label);
title(ax4, '(d) 同相位纯字数跃迁代价与极端边界回绕核验*', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'north');
st.style_legend(lgd4, 'framed');
lgd4.FontSize = 6.2;

st.save_figure(fig, fig_dir, 'fig_mcu2_phase_bitwidth_coupling');
close(fig);
end

function out = run_ip570_2pc_same_phase(cfg, Delta_s, lf, b_bits, c_const, By_bits, N_cyc)
import java.math.BigInteger;
p  = cfg.plant; t = cfg.timing; c = cfg.ctrl; fp = cfg.fp; sc = cfg.scenario;
nx = p.nx; nm = p.nm; nu = p.nu; nr = p.nr;
scale_u = 2^(2 * lf);
scale_x = 2^lf;

pd = ip570_phasic_analysis(cfg, t.Ts, Delta_s, lf, sc.eps_a_ripple_v);
core = secure_2pc_core(b_bits, c_const, lf, fp.kappa, 202621, By_bits);
Mx_fp  = core.encode_double_mat(c.Mx);
Mm_fp  = core.encode_double_mat(c.Mm);
Mx_int = core.decode_signed_mat(Mx_fp);
Mm_int = core.decode_signed_mat(Mm_fp);
[Mx1, Mx2] = core.share_mat(Mx_fp);
[Mm1, Mm2] = core.share_mat(Mm_fp);

rng(20262);
x = sc.x0_nominal;
z0 = [x([2, 4]) - c.J * x([1, 3]); 0.0];
X_fp0 = core.encode_double_mat(z0);
X_int_pl = core.decode_signed_mat(X_fp0);
[X1, X2] = core.share_mat(X_fp0);
a_prev = 0.0;

all_no_wrap = true;
max_premod_bits = 0.0;
min_margin_bits = inf;
max_int_err = 0.0;

for k = 0:(N_cyc - 1) %#ok<NASGU>
    m_vec = p.Cp * x + [sc.noise_pos_std_m * randn(); sc.noise_ang_std_rad * randn()];
    m_fp  = core.encode_double_mat(m_vec);
    m_int = core.decode_signed_mat(m_fp);
    [m1, m2] = core.share_mat(m_fp);

    mat_k = core.gen_material(nr, nx, nm);
    [~, Wt_raw_int] = core.compute_raw_inner_prod(Mx_int, Mm_int, X_int_pl, m_int, nu, nx);
    o_st = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_k, nu, nx, Wt_raw_int);
    [u_pl, W_pl] = core.step_plaintext_ref(Mx_int, Mm_int, X_int_pl, m_int, mat_k, nu, nx);

    all_no_wrap     = all_no_wrap && o_st.trunc_meta.no_wrap;
    max_premod_bits = max(max_premod_bits, o_st.trunc_meta.max_premod_bits);
    min_margin_bits = min(min_margin_bits, o_st.trunc_meta.premod_margin_bits);

    max_int_err = max(max_int_err, double(o_st.u_int{1,1}.subtract(u_pl{1,1}).abs().doubleValue()));
    for j = 1:nx
        max_int_err = max(max_int_err, double(o_st.W_int{j,1}.subtract(W_pl{j,1}).abs().doubleValue()));
    end

    u_k = o_st.u_int{1, 1}.doubleValue() / scale_u;
    eps_a = sc.eps_a_ripple_v * (2.0 * rand() - 1.0);
    a_k = max(-p.u_max, min(p.u_max, u_k + eps_a));

    % Exact ZOH phasic linear plant advance
    x = pd.Phi_p * x + pd.Gamma_o * a_prev + pd.Gamma_n * a_k;

    fb = c.L * (a_k - u_k);
    fb_int = cell(nx, 1);
    for j = 1:nx, fb_int{j, 1} = BigInteger.valueOf(int64(round(fb(j) * scale_x))); end
    [X1, X2] = core.add_feedback_shares(o_st.W1, o_st.W2, fb_int, mat_k);
    for j = 1:nx, X_int_pl{j, 1} = W_pl{j, 1}.add(fb_int{j, 1}); end
    a_prev = a_k;
end

out = struct('all_no_wrap', all_no_wrap, 'max_premod_bits', max_premod_bits, ...
    'min_margin_bits', min_margin_bits, 'max_int_err', max_int_err);
end

function wc = test_corner_wrap(b_bits, c_const, lf, kappa, By_bits)
import java.math.BigInteger;
two = BigInteger.valueOf(2);
core = secure_2pc_core(b_bits, c_const, lf, kappa, 202629, By_bits);
By_bi = two.pow(By_bits);
Wt_wc = By_bi.negate();
r_wc  = core.r_half.negate();
rp_wc = core.scale_half_bi.negate();
mr_premod = Wt_wc.add(core.scale_bi.multiply(r_wc)).add(rp_wc).add(core.scale_half_bi);
no_wrap = (mr_premod.abs().compareTo(core.p_half) <= 0);

mr_fp = mr_premod.mod(core.p);
if mr_fp.compareTo(core.p_half) > 0, mr_cen = mr_fp.subtract(core.p); else, mr_cen = mr_fp; end
rem_pos = mr_cen.subtract(core.scale_half_bi).mod(core.scale_bi);
if rem_pos.compareTo(core.scale_half_bi) >= 0, ej_fp = rem_pos.subtract(core.scale_bi); else, ej_fp = rem_pos; end

rem_pl = Wt_wc.add(rp_wc).mod(core.scale_bi);
if rem_pl.compareTo(core.scale_half_bi) >= 0, ej_pl = rem_pl.subtract(core.scale_bi); else, ej_pl = rem_pl; end

if no_wrap
    mgn_bits = log2(core.p_half_dbl) - log2(mr_premod.abs().doubleValue());
else
    diff_bi  = mr_premod.abs().subtract(core.p_half);
    mgn_bits = -max(diff_bi.doubleValue() / (core.p_half_dbl * log(2)), 1e-6);
end

wc = struct('no_wrap', no_wrap, ...
    'corrupted', (ej_fp.compareTo(ej_pl) ~= 0) || (mr_cen.compareTo(mr_premod) ~= 0), ...
    'margin_bits', mgn_bits);
end
