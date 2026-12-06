function res4 = exp4_phase_bitwidth_coupling(cfg, fig_dir)
%EXP4_PHASE_BITWIDTH_COUPLING Exp 4: Reverse coupling from actuation phase Delta
%   -> disturbance l1 amplification -> full-horizon operand envelope B_xi
%   -> exact Eq. (4) vs conservative integer bit-width budget -> word jump (6 -> 7)
%   + Controlled Same-Phase 6-Word (2^191-19) vs 7-Word (2^223-235) Comparison
%     at Delta/Ts in {0.50, 0.80, 0.82, 0.90} with identical controller, Q25,
%     kappa=128, initial state, and disturbance.
%
%   Clarifies cleanly:
%     1) At Delta/Ts = 0.82 & 0.90 (ell_v = 28), the 6->7 switch is triggered by
%        the conservative integer rule (floor(log2 p) >= 191 > 190), while the
%        exact inequality Eq. (4) (190.00 < log2(2^191-19) = 191.00) and actual
%        pre-mod BigInteger 2PC magnitude still leave ~1.0 bit margin in 6 words!
%     2) True exact-criterion breakdown of 6 words occurs once ell_v = 29
%        (max|op| > 8.0), where even exact Eq. (4) exceeds log2(2^191-19) and
%        6-word BigInteger 2PC genuinely suffers modular wraparound.
%     3) Holding actuation phase fixed isolates the pure bit-width penalty of
%        n_w = 6 -> 7 (online latency margin loss, prefix bytes, O(n_w^2) cost).

fprintf('\n=== [Exp 4] Actuation Phase -> Bit-Width Coupling & Same-Phase 6w vs 7w Control Study ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; fp = cfg.fp;

%% 1. Fine Phase Sweep over Delta/Ts in [0, 1] (densified 0.002 step across [0.80, 0.95])
ratios = unique([linspace(0.0, 0.80, 161), 0.80:0.002:0.95, linspace(0.95, 1.0, 26)]');
n_pts = numel(ratios);

rho_arr         = NaN(n_pts, 1);
alpha_arr       = NaN(n_pts, 1);
l1_gain_arr     = NaN(n_pts, 1);
max_op_arr      = NaN(n_pts, 1);
max_Bu_arr      = NaN(n_pts, 1);
unsat_arr       = false(n_pts, 1);
bits_exact_cont = NaN(n_pts, 1);
bits_exact_int  = NaN(n_pts, 1);
bits_cons       = NaN(n_pts, 1);
nw_cons_arr     = NaN(n_pts, 1);
nw_exact_arr    = NaN(n_pts, 1);

for i = 1:n_pts
    D_i = ratios(i) * t.Ts;
    r = phasic_discretization(cfg, t.Ts, D_i);
    rho_arr(i)         = r.rho;
    alpha_arr(i)       = r.alpha;
    l1_gain_arr(i)     = r.l1_gain_eps_a;
    max_op_arr(i)      = r.max_operand;
    max_Bu_arr(i)      = r.max_B_u;
    unsat_arr(i)       = r.is_unsaturated;
    bits_exact_cont(i) = r.min_log2_p_exact;
    bits_exact_int(i)  = r.min_log2_p_exact_int;
    bits_cons(i)       = r.min_floor_log2_p;
    nw_cons_arr(i)     = r.nw;
    nw_exact_arr(i)    = r.nw_exact;
end

r_half = phasic_discretization(cfg, t.Ts, 0.50 * t.Ts);
r_late = phasic_discretization(cfg, t.Ts, 0.90 * t.Ts);
r_full = phasic_discretization(cfg, t.Ts, 1.00 * t.Ts);

idx_jump_cons  = find(nw_cons_arr == 7, 1, 'first');
jump_ratio     = ratios(idx_jump_cons);
idx_jump_exact = find(nw_exact_arr == 7, 1, 'first');
if isempty(idx_jump_exact)
    jump_ratio_exact = NaN;
else
    jump_ratio_exact = ratios(idx_jump_exact);
end
idx_unstab   = find(rho_arr >= 1.0, 1, 'first');
unstab_ratio = ratios(idx_unstab);

%% 2. Controlled Same-Phase 6-Word (2^191-19) vs 7-Word (2^223-235) Study
%   Fixed: nominal LQG controller, Q25, kappa=128, initial state x0, bounded disturbance.
%   Varied ONLY: prime field p_6 = 2^191-19 vs p_7 = 2^223-235 at each identical phase.
sp_ratios = [0.50, 0.80, 0.82, 0.90];
n_sp = numel(sp_ratios);
nd_bits = ceil(log2(p.nd));
log2_p6 = 191.0 + log2(1.0 - 19 * 2^(-191));
log2_p7 = 223.0 + log2(1.0 - 235 * 2^(-223));

sp_rows = struct( ...
    'phase_ratio', {}, 'Delta_ms', {}, 'rho', {}, 'l1_gain', {}, 'max_op', {}, 'ell_v', {}, 'By_bits', {}, ...
    'eq_exact_int_rhs', {}, 'eq_cons_rhs', {}, ...
    'p6_pass_exact', {}, 'p6_pass_cons', {}, 'p7_pass_exact', {}, 'p7_pass_cons', {}, ...
    'p6_max_premod_bits', {}, 'p6_premod_ratio', {}, 'p6_margin_bits', {}, 'p6_no_wrap', {}, 'p6_int_err', {}, ...
    'p7_max_premod_bits', {}, 'p7_premod_ratio', {}, 'p7_margin_bits', {}, 'p7_no_wrap', {}, 'p7_int_err', {}, ...
    'b_online_nw6_ms', {}, 'b_online_nw7_ms', {}, 'delta_b_online_ms', {}, ...
    'margin_Du11_nw6_ms', {}, 'margin_Du11_nw7_ms', {}, ...
    'margin_DuPhase_nw6_ms', {}, 'margin_DuPhase_nw7_ms', {}, ...
    'fb_margin_nw6_ms', {}, 'fb_margin_nw7_ms', {});

fprintf('  --- Controlled Same-Phase 6-Word (2^191-19) vs 7-Word (2^223-235) Comparison ---\n');
for idx_s = 1:n_sp
    dr = sp_ratios(idx_s);
    D_s = dr * t.Ts;
    Du_phase_s = D_s - 1e-3; % phase-matched deadline D_u = Delta - 1 ms

    pd_s = phasic_discretization(cfg, t.Ts, D_s);
    By_bits_s = fp.ell_c + pd_s.ell_v + nd_bits;

    % Run genuine BigInteger 2PC closed-loop at this exact phase for BOTH primes
    m6 = run_2pc_same_phase_eval(cfg, D_s, 191, 19,  By_bits_s, 60);
    m7 = run_2pc_same_phase_eval(cfg, D_s, 223, 235, By_bits_s, 60);

    % Same-phase real-time protocol analytics for n_w = 6 vs n_w = 7
    rep6_s = protocol_analytics(p.nx, p.nm, p.nu, 6, hw, t.Ts, D_s, Du_phase_s);
    rep7_s = protocol_analytics(p.nx, p.nm, p.nu, 7, hw, t.Ts, D_s, Du_phase_s);

    row = struct();
    row.phase_ratio           = dr;
    row.Delta_ms              = D_s * 1e3;
    row.rho                   = pd_s.rho;
    row.l1_gain               = pd_s.l1_gain_eps_a;
    row.max_op                = pd_s.max_operand;
    row.ell_v                 = pd_s.ell_v;
    row.By_bits               = By_bits_s;
    row.eq_exact_int_rhs      = pd_s.min_log2_p_exact_int;
    row.eq_cons_rhs           = pd_s.min_floor_log2_p;
    row.p6_pass_exact         = (log2_p6 > pd_s.min_log2_p_exact_int);
    row.p6_pass_cons          = (190 >= pd_s.min_floor_log2_p);
    row.p7_pass_exact         = (log2_p7 > pd_s.min_log2_p_exact_int);
    row.p7_pass_cons          = (222 >= pd_s.min_floor_log2_p);
    row.p6_max_premod_bits    = m6.max_premod_bits;
    row.p6_premod_ratio       = m6.max_premod_ratio;
    row.p6_margin_bits        = m6.min_margin_bits;
    row.p6_no_wrap            = m6.all_no_wrap;
    row.p6_int_err            = m6.max_int_err;
    row.p7_max_premod_bits    = m7.max_premod_bits;
    row.p7_premod_ratio       = m7.max_premod_ratio;
    row.p7_margin_bits        = m7.min_margin_bits;
    row.p7_no_wrap            = m7.all_no_wrap;
    row.p7_int_err            = m7.max_int_err;
    row.b_online_nw6_ms       = rep6_s.b_online_preshift_ms;
    row.b_online_nw7_ms       = rep7_s.b_online_preshift_ms;
    row.delta_b_online_ms     = rep7_s.b_online_preshift_ms - rep6_s.b_online_preshift_ms;
    row.margin_Du11_nw6_ms    = t.Du * 1e3 - rep6_s.b_online_preshift_ms;
    row.margin_Du11_nw7_ms    = t.Du * 1e3 - rep7_s.b_online_preshift_ms;
    row.margin_DuPhase_nw6_ms = Du_phase_s * 1e3 - rep6_s.b_online_preshift_ms;
    row.margin_DuPhase_nw7_ms = Du_phase_s * 1e3 - rep7_s.b_online_preshift_ms;
    row.fb_margin_nw6_ms      = Du_phase_s * 1e3 - rep6_s.fb_branch_O_next_ms;
    row.fb_margin_nw7_ms      = Du_phase_s * 1e3 - rep7_s.fb_branch_O_next_ms;
    sp_rows(idx_s) = row;

    fprintf(['  Delta/Ts=%.2f: ell_v=%d, Exact=%.2f, Cons=%d | ', ...
        '6w(exact=%d,cons=%d,premod=2^%.2f,mgn=%.2fb,nowrap=%d) | ', ...
        '7w(premod=2^%.2f,mgn=%.2fb,nowrap=%d) | ', ...
        'b_on: %.2f->%.2f ms (Du11 mgn %.2f->%.2f ms)\n'], ...
        dr, pd_s.ell_v, pd_s.min_log2_p_exact_int, pd_s.min_floor_log2_p, ...
        row.p6_pass_exact, row.p6_pass_cons, m6.max_premod_bits, m6.min_margin_bits, m6.all_no_wrap, ...
        m7.max_premod_bits, m7.min_margin_bits, m7.all_no_wrap, ...
        rep6_s.b_online_preshift_ms, rep7_s.b_online_preshift_ms, ...
        row.margin_Du11_nw6_ms, row.margin_Du11_nw7_ms);
end

% Diagnostic worst-case corner check at ell_v = 28 (By=2^61, Delta/Ts=0.82/0.90) vs ell_v = 29 (By=2^62, Delta/Ts=0.94):
%   At worst-case boundary (Wt = -B_y, R_c = -2^kappa * B_y):
%     - ell_v = 28: |Wt + R_c| = (2^128 + 1)*2^61 = 2^189 + 2^61 < (2^191 - 20)/2  -> 6-word CANNOT wrap!
%     - ell_v = 29: |Wt + R_c| = (2^128 + 1)*2^62 = 2^190 + 2^62 > (2^191 - 20)/2  -> 6-word GENUINELY wraps, 7-word safe!
By_bits_ell28 = fp.ell_c + 28 + nd_bits; % 61
By_bits_ell29 = fp.ell_c + 29 + nd_bits; % 62
wc_p6_e28 = test_worstcase_corner(191, 19,  fp.lf, fp.kappa, By_bits_ell28);
wc_p6_e29 = test_worstcase_corner(191, 19,  fp.lf, fp.kappa, By_bits_ell29);
wc_p7_e29 = test_worstcase_corner(223, 235, fp.lf, fp.kappa, By_bits_ell29);

% Deterministic pure word-count cost comparison at identical phase Delta/Ts = 0.50
rep6 = protocol_analytics(p.nx, p.nm, p.nu, 6, hw, t.Ts, 0.50*t.Ts, 0.50*t.Ts - 1e-3);
rep7 = protocol_analytics(p.nx, p.nm, p.nu, 7, hw, t.Ts, 0.50*t.Ts, 0.50*t.Ts - 1e-3);

res4 = struct();
res4.half_rho = r_half.rho;
res4.half_alpha = r_half.alpha;
res4.half_l1_gain = r_half.l1_gain_eps_a;
res4.half_max_Bu = r_half.max_B_u;
res4.half_unsaturated = r_half.is_unsaturated;
res4.half_bits_exact = r_half.min_log2_p_exact_int;
res4.half_bits_cons = r_half.min_floor_log2_p;
res4.half_nw = r_half.nw;
res4.late90_rho = r_late.rho;
res4.late90_l1_gain = r_late.l1_gain_eps_a;
res4.late90_max_Bu = r_late.max_B_u;
res4.late90_unsaturated = r_late.is_unsaturated;
res4.late90_bits_exact = r_late.min_log2_p_exact_int;
res4.late90_bits_cons = r_late.min_floor_log2_p;
res4.late90_nw = r_late.nw;
res4.late90_nw_exact = r_late.nw_exact;
res4.full_rho = r_full.rho;
res4.nw_jump_delta_ratio = jump_ratio;
res4.nw_jump_exact_delta_ratio = jump_ratio_exact;
res4.unstab_delta_ratio = unstab_ratio;
res4.same_phase_table = sp_rows;
res4.ell28_p6_worstcase_nowrap = wc_p6_e28.no_wrap;
res4.ell29_p6_wraps = ~wc_p6_e29.no_wrap;
res4.ell29_p6_corrupted = wc_p6_e29.corrupted;
res4.ell29_p7_nowrap = wc_p7_e29.no_wrap;
res4.comm_prefix_increase_pct = 100 * (rep7.bytes_prefix_dir - rep6.bytes_prefix_dir) / rep6.bytes_prefix_dir;
res4.arith_mul_increase_pct   = 100 * ((7/6)^2 - 1);
res4.p1_arith_increase_pct    = 100 * (rep7.t_p1_arith_total_ms - rep6.t_p1_arith_total_ms) / rep6.t_p1_arith_total_ms;
res4.pure_online_lat_penalty_ms = rep7.b_online_preshift_ms - rep6.b_online_preshift_ms;
res4.t_p1_total_nw6_ms = rep6.t_p1_arith_total_ms;
res4.t_p1_total_nw7_ms = rep7.t_p1_arith_total_ms;
res4.t_post_nw6_ms = rep6.t_online_post_ms;
res4.t_post_nw7_ms = rep7.t_online_post_ms;
res4.provenance_note = hw.provenance_note;

fprintf('  Conservative rule jump 6->7 at Delta/Ts=%.3f | Exact Eq.(4) jump 6->7 at Delta/Ts=%.3f\n', ...
    jump_ratio, jump_ratio_exact);
fprintf('  Worst-case corner: ell_v=28 6w nowrap=%d (margin +%.2fb) | ell_v=29 6w wraps=%d (corrupted=%d) vs 7w nowrap=%d (+%.2fb)\n', ...
    wc_p6_e28.no_wrap, wc_p6_e28.margin_bits, ~wc_p6_e29.no_wrap, wc_p6_e29.corrupted, ...
    wc_p7_e29.no_wrap, wc_p7_e29.margin_bits);
fprintf('  Pure 6w->7w penalty at same phase: b_online +%.2f ms | Prefix +%.1f%% | O(n_w^2) mul +%.1f%% | P1 arith +%.1f%% (%.2f->%.2f ms)\n', ...
    res4.pure_online_lat_penalty_ms, res4.comm_prefix_increase_pct, res4.arith_mul_increase_pct, ...
    res4.p1_arith_increase_pct, rep6.t_p1_arith_total_ms, rep7.t_p1_arith_total_ms);

%% Publication-Grade Figure 4 (2x2, Noto Serif SC, Exact vs Conservative + Same-Phase 6w vs 7w)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Spectral radius vs Delta/Ts
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [unstab_ratio, 1.0, 1.0, unstab_ratio], [0.64, 0.64, 1.06, 1.06], ...
    st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.72, 'DisplayName', '线性失稳区 (\rho \geq 1)');
plot(ax1, ratios, rho_arr, '-', 'Color', st.c_blue, 'LineWidth', 1.8, 'DisplayName', '闭环谱半径 \rho(\Psi)');
yline(ax1, 1.0, '--', 'Color', st.c_red, 'LineWidth', 1.2, 'DisplayName', '稳定边界 \rho = 1');
plot(ax1, 0.50, r_half.rho, 'o', 'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.5, 'LineWidth', 0.9, 'DisplayName', sprintf('半周期 (\\rho = %.3f)', r_half.rho));
plot(ax1, 1.00, r_full.rho, 'd', 'MarkerFaceColor', st.c_red,   'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.5, 'LineWidth', 0.9, 'DisplayName', sprintf('整拍 (\\rho = %.3f)', r_full.rho));
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 1.02]); ylim(ax1, [0.65, 1.05]);
xlabel(ax1, '归一化施加相位 \Delta / {\it T}_s ({\it T}_s = 24 ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '增广闭环谱半径 \rho(\Psi)', 'FontSize', st.font_size_label);
title(ax1, '(a) 施加相位对闭环稳定裕度的影响', 'FontSize', st.font_size_title);
st.style_legend(legend(ax1, 'Location', 'southeast'), 'framed');

% Panel (b): L1 Disturbance Amplification & Full-Horizon Operand Envelope
ax2 = nexttile(tl, 2); hold(ax2, 'on');
valid = ~isnan(l1_gain_arr);
yyaxis(ax2, 'left');
semilogy(ax2, ratios(valid), l1_gain_arr(valid), '-', 'Color', st.c_blue, 'LineWidth', 1.8, ...
    'DisplayName', '{\it l}_1 扰动放大增益 (\epsilon_{\it a} \rightarrow 操作数)');
ylabel(ax2, '{\it l}_1 扰动放大增益', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
set(ax2, 'YScale', 'log');
ylim(ax2, [8, 900]);

yyaxis(ax2, 'right');
plot(ax2, ratios(valid), max_op_arr(valid), '--', 'Color', st.c_orange, 'LineWidth', 1.7, ...
    'DisplayName', '运行期操作数包络 max|op|');
yline(ax2, 4.0, ':', 'Color', st.c_red, 'LineWidth', 1.2, 'DisplayName', '保守跃迁界 4.0 ({\it l}_v: 27\rightarrow28)');
yline(ax2, 8.0, '-.', 'Color', st.c_purple, 'LineWidth', 1.15, 'DisplayName', '精确越界 8.0 ({\it l}_v: 28\rightarrow29)');
ylabel(ax2, '操作数幅值包络 {\it B}_\xi', 'FontSize', st.font_size_label);
ax2.YColor = st.c_orange;
ylim(ax2, [1.5, 10.2]);

st.apply_axes(ax2, 'boxed');
xlim(ax2, [0, 1.0]);
xlabel(ax2, '归一化施加相位 \Delta / {\it T}_s', 'FontSize', st.font_size_label);
title(ax2, '(b) 推迟施加相位引发扰动放大与包络抬升', 'FontSize', st.font_size_title);
st.style_legend(legend(ax2, 'Location', 'northwest'), 'framed');

% Panel (c): Exact Eq. (3.6) (continuous & integer ell_v) vs Conservative Rule Eq. (3.7)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
yyaxis(ax3, 'left');
plot(ax3, ratios(valid), bits_exact_cont(valid), '-.', 'Color', [0.00, 0.56, 0.50], 'LineWidth', 1.45, ...
    'DisplayName', '精确式(3.6) 连续下界');
stairs(ax3, ratios(valid), bits_exact_int(valid), '-', 'Color', st.c_purple, 'LineWidth', 1.65, ...
    'DisplayName', '精确式(3.6) 整数 {\it l}_v 界');
stairs(ax3, ratios(valid), bits_cons(valid), '--', 'Color', st.c_blue, 'LineWidth', 1.65, ...
    'DisplayName', '保守式(3.7) 工程选型下界');
yline(ax3, 190.0, ':', 'Color', st.c_red, 'LineWidth', 1.15, 'HandleVisibility', 'off');
yline(ax3, log2_p6, '-.', 'Color', st.c_dark, 'LineWidth', 1.05, ...
    'DisplayName', '6 字精确界 log_2(2^{191}-19)\approx191.0');
text(ax3, 0.02, 190.06, '\lfloorlog_2{\it p}_6\rfloor=190', 'FontName', st.font_name, ...
    'FontSize', 6.3, 'Color', st.c_red, 'VerticalAlignment', 'bottom');
ylabel(ax3, '所需素域模数位宽 (bit)', 'FontSize', st.font_size_label);
ax3.YColor = st.c_blue;
ylim(ax3, [188.0, 193.6]);

yyaxis(ax3, 'right');
stairs(ax3, ratios(valid), nw_cons_arr(valid), '-', 'Color', st.c_red, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('保守字数 {\\it n}_w (%.3f 换档)', jump_ratio));
stairs(ax3, ratios(valid), nw_exact_arr(valid), ':', 'Color', st.c_green, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('精确字数 (%.3f 换档)', jump_ratio_exact));
ylabel(ax3, '机器字数 {\it n}_w', 'FontSize', st.font_size_label);
ax3.YColor = st.c_red;
ylim(ax3, [5.5, 7.6]);
yticks(ax3, [6, 7]);
yticklabels(ax3, {'6 (2^{191}-19)', '7 (2^{223}-235)'});

st.apply_axes(ax3, 'boxed');
xlim(ax3, [0, 1.0]);
xlabel(ax3, '归一化施加相位 \Delta / {\it T}_s', 'FontSize', st.font_size_label);
title(ax3, '(c) 精确判据与保守判据的 6\rightarrow7 字换档边界辨析', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.3;

% Panel (d): Controlled Same-Phase 6-Word vs 7-Word Comparison (0.50, 0.80, 0.82, 0.90)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
yyaxis(ax4, 'left');
mgn6_arr = [sp_rows.margin_Du11_nw6_ms];
mgn7_arr = [sp_rows.margin_Du11_nw7_ms];
bh = bar(ax4, 1:n_sp, [mgn6_arr; mgn7_arr]', 'grouped', 'BarWidth', 0.54, 'EdgeColor', 'none');
bh(1).FaceColor = st.c_blue; bh(1).DisplayName = '6 字 {\it p}_6: {\it D}_u(11)-{\it b}_{on}';
bh(2).FaceColor = st.c_red;  bh(2).DisplayName = sprintf('7 字 {\\it p}_7: O({\\it n}_w^2)+%.1f%% / P1+%.1f%%', ...
    res4.arith_mul_increase_pct, res4.p1_arith_increase_pct);
for k_s = 1:n_sp
    text(ax4, k_s - 0.14, mgn6_arr(k_s) + 0.07, sprintf('%.2f', mgn6_arr(k_s)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.6, 'Color', st.c_blue);
    text(ax4, k_s + 0.14, mgn7_arr(k_s) + 0.07, sprintf('%.2f', mgn7_arr(k_s)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 6.6, 'Color', st.c_red);
end
ylabel(ax4, '固定 {\it D}_u=11 ms 在线验收余量* (ms)', 'FontSize', st.font_size_label);
ax4.YColor = st.c_blue;
ylim(ax4, [0, 6.25]);

yyaxis(ax4, 'right');
bit_mgn6 = [sp_rows.p6_margin_bits];
plot(ax4, 1:n_sp, bit_mgn6, 'o--', 'Color', st.c_green, 'LineWidth', st.lw_main, ...
    'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', 'w', 'MarkerSize', 5.4, ...
    'DisplayName', '6 字取模前余量 (bit)');
for k_s = 1:n_sp
    if bit_mgn6(k_s) >= 1.5
        y_txt = bit_mgn6(k_s) + 0.11;
        va_s = 'bottom';
    else
        y_txt = bit_mgn6(k_s) - 0.16;
        va_s = 'top';
    end
    text(ax4, k_s, y_txt, sprintf('+%.1f b (0回绕)', bit_mgn6(k_s)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', va_s, ...
        'FontName', st.font_name, 'FontSize', 6.5, 'Color', [0.00, 0.45, 0.33], ...
        'BackgroundColor', [1, 1, 1], 'Margin', 1.0);
end
ylabel(ax4, '6 字取模前位宽余量 (bit)', 'FontSize', st.font_size_label);
ax4.YColor = [0.00, 0.45, 0.33];
ylim(ax4, [0, 3.45]);

st.apply_axes(ax4, 'boxed');
xticks(ax4, 1:n_sp);
xticklabels(ax4, {'0.50 (6w)', '0.80 (6w)', '0.82 (7w*)', '0.90 (7w*)'});
xtickangle(ax4, 0);
xlabel(ax4, '固定施加相位 \Delta / {\it T}_s (*为保守判据换档)', 'FontSize', st.font_size_label);
title(ax4, '(d) 同相位 6 字 vs 7 字控制变量对照 (剥离纯位宽代价)*', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'north', 'NumColumns', 1);
st.style_legend(lgd4, 'framed');
lgd4.FontSize = 6.3;

st.save_figure(fig, fig_dir, 'fig4_exp4_phase_bitwidth_coupling');
close(fig);
end

function out = run_2pc_same_phase_eval(cfg, Delta_s, b_bits, c_const, By_bits, N_cyc)
% Run genuine F_p BigInteger 2PC over identical plant, controller, Q25, kappa=128,
% initial state, and bounded actuator/sensor disturbance, swapping ONLY the prime p.
import java.math.BigInteger;

p = cfg.plant; t = cfg.timing; c = cfg.ctrl; fp = cfg.fp; sc = cfg.scenario;
nx = p.nx; nm = p.nm; nu = p.nu; nr = p.nr;
lf = fp.lf;
scale_u = 2^(2 * lf);
scale_x = 2^lf;

core = secure_2pc_core(b_bits, c_const, lf, fp.kappa, 40401, By_bits);
Mx_fp  = core.encode_double_mat(c.Mx);
Mm_fp  = core.encode_double_mat(c.Mm);
Mx_int = core.decode_signed_mat(Mx_fp);
Mm_int = core.decode_signed_mat(Mm_fp);
[Mx1, Mx2] = core.share_mat(Mx_fp);
[Mm1, Mm2] = core.share_mat(Mm_fp);

rng(4001);
dt_rk4 = 4e-4;
x = [0.05; 0.5; 0.05; 0.5]; % Bounded nominal operating point matching exp4_xi0_bar
X_int_pl = cell(nx, 1);
for j = 1:nx, X_int_pl{j, 1} = BigInteger.ZERO; end
[X1, X2] = core.share_mat(core.encode_int_mat(X_int_pl));
a_prev = zeros(nu, 1);

all_no_wrap = true;
max_premod_bits = 0.0;
max_premod_ratio = 0.0;
min_margin_bits = inf;
max_int_err = 0.0;

for k = 0:(N_cyc - 1)
    m_vec = [x(1); x(3)] + sc.noise_std_mm * randn(nm, 1);
    m_fp  = core.encode_double_mat(m_vec);
    m_int = core.decode_signed_mat(m_fp);
    [m1, m2] = core.share_mat(m_fp);

    mat_k = core.gen_material(nr, nx, nm);
    [~, Wt_raw_int] = core.compute_raw_inner_prod(Mx_int, Mm_int, X_int_pl, m_int, nu, nx);
    o_st = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_k, nu, nx, Wt_raw_int);
    [u_pl, W_pl] = core.step_plaintext_ref(Mx_int, Mm_int, X_int_pl, m_int, mat_k, nu, nx);

    all_no_wrap      = all_no_wrap && o_st.trunc_meta.no_wrap;
    max_premod_bits  = max(max_premod_bits, o_st.trunc_meta.max_premod_bits);
    max_premod_ratio = max(max_premod_ratio, o_st.trunc_meta.premod_ratio_to_phalf);
    min_margin_bits  = min(min_margin_bits, o_st.trunc_meta.premod_margin_bits);

    for j = 1:nu
        max_int_err = max(max_int_err, double(o_st.u_int{j,1}.subtract(u_pl{j,1}).abs().doubleValue()));
    end
    for j = 1:nx
        max_int_err = max(max_int_err, double(o_st.W_int{j,1}.subtract(W_pl{j,1}).abs().doubleValue()));
    end

    u_k = zeros(nu, 1);
    for j = 1:nu, u_k(j) = o_st.u_int{j, 1}.doubleValue() / scale_u; end
    % Bounded +/- 5 mA actuator ripple matching exp4_eps_a_bar
    eps_a = sc.exp4_eps_a_bar .* (2.0 * rand(nu, 1) - 1.0);
    a_k = max(-p.i_max, min(p.i_max, u_k + eps_a));

    x = amb_nonlinear_step(x, a_prev, a_k, t.Ts, Delta_s, dt_rk4, p);
    fb = c.L * (a_k - u_k);
    fb_int = cell(nx, 1);
    for j = 1:nx, fb_int{j, 1} = BigInteger.valueOf(int64(round(fb(j) * scale_x))); end
    [X1, X2] = core.add_feedback_shares(o_st.W1, o_st.W2, fb_int, mat_k);
    for j = 1:nx, X_int_pl{j, 1} = W_pl{j, 1}.add(fb_int{j, 1}); end
    a_prev = a_k;
end

out = struct( ...
    'all_no_wrap', all_no_wrap, ...
    'max_premod_bits', max_premod_bits, ...
    'max_premod_ratio', max_premod_ratio, ...
    'min_margin_bits', min_margin_bits, ...
    'max_int_err', max_int_err);
end

function wc = test_worstcase_corner(b_bits, c_const, lf, kappa, By_bits)
% Deterministic worst-case Protocol 2 corner test:
%   Wt = -B_y = -2^(By_bits), R_c = -2^kappa * B_y  =>  mr_raw = -(2^kappa + 1)*B_y.
%   Checks exact BigInteger comparison against p_half = (p-1)/2 AND verifies
%   whether modular wraparound corrupts the Protocol 2 truncated output.
import java.math.BigInteger;

two = BigInteger.valueOf(2);
core = secure_2pc_core(b_bits, c_const, lf, kappa, 40499, By_bits);
By_bi = two.pow(By_bits);
Wt_wc = By_bi.negate(); % -B_y
% Minimum R_c = 2^lf * (-r_half) + (-2^(lf-1)) + 2^(lf-1) = -2^(kappa + By_bits)
r_wc  = core.r_half.negate();
rp_wc = core.scale_half_bi.negate();

mr_premod = Wt_wc.add(core.scale_bi.multiply(r_wc)).add(rp_wc).add(core.scale_half_bi);
no_wrap = (mr_premod.abs().compareTo(core.p_half) <= 0);

% Execute actual F_p centered reduction & Protocol 2 truncation to check corruption
mr_fp = mr_premod.mod(core.p);
if mr_fp.compareTo(core.p_half) > 0
    mr_cen = mr_fp.subtract(core.p);
else
    mr_cen = mr_fp;
end
val_unb = mr_cen.subtract(core.scale_half_bi);
rem_pos = val_unb.mod(core.scale_bi);
if rem_pos.compareTo(core.scale_half_bi) >= 0, ej_fp = rem_pos.subtract(core.scale_bi); else, ej_fp = rem_pos; end

% Exact plaintext remainder (zero wrap)
val_pl  = Wt_wc.add(rp_wc);
rem_pl  = val_pl.mod(core.scale_bi);
if rem_pl.compareTo(core.scale_half_bi) >= 0, ej_pl = rem_pl.subtract(core.scale_bi); else, ej_pl = rem_pl; end

corrupted = (ej_fp.compareTo(ej_pl) ~= 0) || (mr_cen.compareTo(mr_premod) ~= 0);
margin_bits = log2(core.p_half_dbl) - log2(mr_premod.abs().doubleValue());

wc = struct('no_wrap', no_wrap, 'corrupted', corrupted, 'margin_bits', margin_bits);
end
