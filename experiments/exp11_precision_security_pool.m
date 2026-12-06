function res11 = exp11_precision_security_pool(cfg, fig_dir)
%EXP11_PRECISION_SECURITY_POOL Exp 11: Fixed-point precision (l_f) x statistical
%   security parameter (kappa) Pareto trade-off analysis, plus Simulink/Stateflow
%   buffer capacity tightness stress test (K_j = 1, 2, 3, 4) verifying Eq. inventory.

fprintf('\n=== [Exp 11] Precision (l_f) x Security (kappa) Pareto & 4-Slot Pool Tightness Stress Test ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw; sc = cfg.scenario;

%% Part A: Fixed-Point Format l_f x Security Parameter kappa Sweep
lf_vec    = [16, 18, 20, 22, 25, 28];
kappa_vec = [40, 80, 128];
n_lf = numel(lf_vec);
n_kp = numel(kappa_vec);

% Measure actual nonlinear closed-loop quantization error vs double precision for each l_f
quant_u_err   = zeros(n_lf, 1);
quant_pos_err = zeros(n_lf, 1);
for i = 1:n_lf
    [quant_u_err(i), quant_pos_err(i)] = measure_quant_err(cfg, lf_vec(i), 80);
end

% Reference half-period max operand from phasic_discretization
pd_half = phasic_discretization(cfg, t.Ts, t.Delta);
max_op_half = pd_half.max_operand;
nd_bits = ceil(log2(p.nd));

nw_mat     = zeros(n_lf, n_kp);
bits_mat   = zeros(n_lf, n_kp);
margin_mat = zeros(n_lf, n_kp);
Ts_min_mat = zeros(n_lf, n_kp);

for i = 1:n_lf
    lf_i = lf_vec(i);
    ell_c_i = ceil(log2(cfg.fp.max_coeff * 2^lf_i));
    ell_v_i = ceil(log2(max_op_half * 2^lf_i));
    for j = 1:n_kp
        kp_j = kappa_vec(j);
        b_req = ell_c_i + ell_v_i + nd_bits + kp_j + 2;
        % Smallest 32-bit pseudo-Mersenne prime word count n_w holding floor(log2 p) = 32*n_w - 2 >= b_req
        nw_ij = ceil((b_req + 2) / 32);
        rep_ij = protocol_analytics(p.nx, p.nm, p.nu, nw_ij, hw, t.Ts, t.Delta, t.Du);
        bits_mat(i, j)   = b_req;
        nw_mat(i, j)     = nw_ij;
        margin_mat(i, j) = t.Du * 1e3 - rep_ij.b_online_preshift_ms;
        Ts_min_mat(i, j) = max(2.0 * (rep_ij.b_online_preshift_ms + 1.0), ...
                               hw.receipt_delay_after_latch_ms + rep_ij.Lambda_fb_to_O_next_ms + 1.0);
    end
end

% Cumulative session statistical privacy distance over 4096 cycles (N_tr = 4 * 4096 = 16384 truncations)
N_tr_4096 = p.nx * 4096;
cum_tvd_log2 = log2(N_tr_4096) - kappa_vec; % e.g. 14 - 128 = -114 -> 2^-114

%% Part B: Four-Slot Material Pool Tightness Stress Test (K_j = 1, 2, 3, 4) in Compiled Simulink
rep6 = protocol_analytics(p.nx, p.nm, p.nu, cfg.fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);
K_vec = [1, 2, 3, 4];
pool_crashed   = false(1, 4);
pool_aborted   = false(1, 4);
pool_underflow = false(1, 4);
pool_ontime    = zeros(1, 4);
pool_tcrash_s  = NaN(1, 4);
pool_runs      = cell(1, 4);

for idx_k = 1:4
    K_cap = K_vec(idx_k);
    rr = run_amb_simulink(cfg, rep6, struct( ...
        'mode', 4, 'Tstop', 1.44, 'x0', sc.x0_nominal, 'X0', zeros(p.nx, 1), ...
        'pool_slots', K_cap, 'noise_std', sc.noise_std_mm, 'noise_seed', 1101));
    pool_crashed(idx_k)   = rr.has_crashed;
    pool_aborted(idx_k)   = rr.has_aborted;
    pool_underflow(idx_k) = rr.pool_underflow;
    pool_ontime(idx_k)    = rr.ontime_rate;
    pool_tcrash_s(idx_k)  = rr.t_crash_s;
    pool_runs{idx_k}      = rr;
end

% Quantify Q25 vs Q16 accuracy gain at identical n_w = 6 (kappa = 128)
q25_vs_q16_gain = quant_u_err(1) / max(quant_u_err(5), 1e-15);

res11 = struct();
res11.lf_vec = lf_vec;
res11.kappa_vec = kappa_vec;
res11.quant_u_err = quant_u_err;
res11.quant_pos_err = quant_pos_err;
res11.nw_mat = nw_mat;
res11.bits_mat = bits_mat;
res11.margin_mat = margin_mat;
res11.Ts_min_mat = Ts_min_mat;
res11.cum_tvd_4096_log2 = cum_tvd_log2;
res11.q25_vs_q16_accuracy_gain = q25_vs_q16_gain;
res11.q25_k128_nw = nw_mat(5, 3);
res11.q28_k128_nw = nw_mat(6, 3);
res11.pool_K_vec = K_vec;
res11.pool_crashed = pool_crashed;
res11.pool_aborted = pool_aborted;
res11.pool_ontime = pool_ontime;
res11.pool_tightness_verified = all(pool_crashed(1:2)) && all(~pool_crashed(3:4)) && all(pool_ontime(3:4) == 1.0);

fprintf('  At kappa=128: Q16 -> n_w=%d (err=%.2e A) | Q25 -> n_w=%d (err=%.2e A, %.0fx better!) | Q28 -> n_w=%d\n', ...
    nw_mat(1,3), quant_u_err(1), nw_mat(5,3), quant_u_err(5), q25_vs_q16_gain, nw_mat(6,3));
fprintf('  4096-cycle cumulative TVD @ kappa=128: 2^(%d)\n', round(cum_tvd_log2(3)));
fprintf('  Pool tightness test K_j=[1,2,3,4]: crashed=[%d,%d,%d,%d], ontime=[%.0f%%,%.0f%%,%.0f%%,%.0f%%]\n', ...
    pool_crashed(1), pool_crashed(2), pool_crashed(3), pool_crashed(4), ...
    100*pool_ontime(1), 100*pool_ontime(2), 100*pool_ontime(3), 100*pool_ontime(4));

%% Publication-Grade Figure 11 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Quantization Error vs Word Count n_w (Pareto Knee at Q25, kappa=128)
ax1 = nexttile(tl, 1); hold(ax1, 'on');
yyaxis(ax1, 'left');
semilogy(ax1, lf_vec, quant_u_err, 'o-', 'Color', st.c_blue, 'LineWidth', st.lw_main, ...
    'MarkerFaceColor', st.c_blue, 'MarkerEdgeColor', 'w', 'MarkerSize', 5.2, ...
    'DisplayName', '请求误差 max|{\it du}|');
semilogy(ax1, lf_vec, quant_pos_err, 's--', 'Color', st.c_green, 'LineWidth', st.lw_main - 0.1, ...
    'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', 'w', 'MarkerSize', 4.8, ...
    'DisplayName', '位移偏差 max|{\it dx}|');
ylabel(ax1, '相对双精度量化偏差 (对数)', 'FontSize', st.font_size_label);
ax1.YColor = st.c_blue;
set(ax1, 'YScale', 'log');
ylim(ax1, [1e-9, 5e-3]);

yyaxis(ax1, 'right');
stairs(ax1, lf_vec, nw_mat(:, 3), '-', 'Color', st.c_red, 'LineWidth', st.lw_main + 0.15, ...
    'DisplayName', '\kappa=128 字数 {\it n}_w');
plot(ax1, 25, nw_mat(5, 3), 'p', 'MarkerSize', 10.5, 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'LineWidth', 0.7, 'DisplayName', '选型 Q25 (6 字拐点)');
ylabel(ax1, '32 位伪梅森机器字数 {\it n}_w', 'FontSize', st.font_size_label);
ax1.YColor = st.c_red;
ylim(ax1, [4.5, 8.2]); yticks(ax1, 5:8);

st.apply_axes(ax1, 'boxed');
xlim(ax1, [15.5, 28.5]); xticks(ax1, lf_vec);
xlabel(ax1, '定点小数位宽 {\it l}_f (Q 格式)', 'FontSize', st.font_size_label);
title(ax1, '(a) 定点精度与素域字数帕累托权衡 (\kappa = 128)', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'southwest');
st.style_legend(lgd1, 'framed');

% Panel (b): (l_f, kappa) Word Count & Deadline Margin Heatmap
ax2 = nexttile(tl, 2); hold(ax2, 'on');
imagesc(ax2, 1:n_kp, 1:n_lf, nw_mat);
set(ax2, 'YDir', 'normal');
colormap(ax2, st.cmap_nw_discrete());
cb = colorbar(ax2);
st.style_colorbar(cb, '32 位机器字数 {\it n}_w');
cb.Ticks = 3:7;
clim(ax2, [2.5, 7.5]);
for i = 1:n_lf
    for j = 1:n_kp
        if nw_mat(i, j) == 5 || nw_mat(i, j) == 7
            txt_col = 'w';
        else
            txt_col = st.c_dark;
        end
        text(ax2, j, i + 0.17, sprintf('{\\it n}_w = %d', nw_mat(i, j)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontName', st.font_name, 'FontSize', 7.4, 'Color', txt_col);
        text(ax2, j, i - 0.19, sprintf('(%.1f ms)', margin_mat(i, j)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontName', st.font_name, 'FontSize', 6.8, 'Color', txt_col);
    end
end
rectangle(ax2, 'Position', [2.52, 4.52, 0.96, 0.96], 'EdgeColor', st.c_red, 'LineWidth', 2.2);
st.apply_axes(ax2, 'boxed');
ax2.XGrid = 'off'; ax2.YGrid = 'off';
xlim(ax2, [0.5, n_kp + 0.5]); ylim(ax2, [0.5, n_lf + 0.5]);
xticks(ax2, 1:n_kp);
xticklabels(ax2, {'\kappa=40 (2^{-26})', '\kappa=80 (2^{-66})', '\kappa=128 (2^{-114})'});
yticks(ax2, 1:n_lf);
yticklabels(ax2, {'Q16', 'Q18', 'Q20', 'Q22', 'Q25*', 'Q28'});
xlabel(ax2, '统计安全参数 \kappa (4096 拍累计 TVD 上界)', 'FontSize', st.font_size_label);
ylabel(ax2, '定点编码格式', 'FontSize', st.font_size_label);
title(ax2, '(b) ({\it l}_f, \kappa) 字数分布与交付余量 {\it D}_u - {\it b}_{online}*', ...
    'FontSize', st.font_size_title);

% Panel (c): Buffer Capacity Stress Test Trajectories (K_j = 1, 2, 3, 4)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
ds = 1:5:numel(pool_runs{4}.t);
styles_k = {':', '-.', '--', '-'};
cols_k   = {st.c_purple, st.c_red, st.c_green, st.c_blue};
lbls_k   = {
    sprintf('{\\it K}_j = 1 (< 3): 溢出中止\\rightarrow%.2f s 撞壁', pool_tcrash_s(1)), ...
    sprintf('{\\it K}_j = 2 (< 3): 溢出中止\\rightarrow%.2f s 撞壁', pool_tcrash_s(2)), ...
    '{\it K}_j = 3 (周期门槛): 稳定收敛', ...
    '{\it K}_j = 4 (四槽原型): 含逐事件裕度'
};
for idx_k = 1:4
    rr = pool_runs{idx_k};
    rad_k = max(abs(rr.xp(ds, [1, 3])), [], 2);
    plot(ax3, rr.t(ds), rad_k, styles_k{idx_k}, 'Color', cols_k{idx_k}, ...
        'LineWidth', st.lw_main, 'DisplayName', lbls_k{idx_k});
end
yline(ax3, p.r_back, ':', 'Color', st.c_dark, 'LineWidth', st.lw_ref, 'DisplayName', '保护轴承碰摩边界 (2.5 mm)');
st.apply_axes(ax3, 'open');
xlim(ax3, [0, 1.0]); ylim(ax3, [0, 2.85]);
xlabel(ax3, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax3, '最大轴向偏移 max(|{\it x}|, |{\it y}|) (mm)', 'FontSize', st.font_size_label);
title(ax3, '(c) Stateflow 周期检查点材料池容量压测 ({\it K}_j = 1–4)', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'east');
st.style_legend(lgd3, 'clean');

% Panel (d): Capacity Stress Test Summary Bars (On-Time Rate & Peak Inventory)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
bh = bar(ax4, K_vec, 100 * pool_ontime, 0.50, 'FaceColor', 'flat', 'EdgeColor', 'none');
bh.CData = [st.c_purple; st.c_red; st.c_green; st.c_blue];
for idx_k = 1:4
    if pool_crashed(idx_k)
        text(ax4, K_vec(idx_k), 13.5, '0%', 'HorizontalAlignment', 'center', ...
            'FontName', st.font_name, 'FontSize', st.font_size_annot, 'Color', st.c_dark);
        text(ax4, K_vec(idx_k), 5.0, '(溢出撞壁)', 'HorizontalAlignment', 'center', ...
            'FontName', st.font_name, 'FontSize', 6.9, 'Color', st.c_red);
    else
        text(ax4, K_vec(idx_k), 114.5, '100%', 'HorizontalAlignment', 'center', ...
            'FontName', st.font_name, 'FontSize', st.font_size_annot, 'Color', st.c_dark);
        text(ax4, K_vec(idx_k), 105.5, '(稳定收敛)', 'HorizontalAlignment', 'center', ...
            'FontName', st.font_name, 'FontSize', 6.9, 'Color', st.c_green);
    end
end
xline(ax4, 2.5, '--', 'Color', st.c_red, 'LineWidth', st.lw_ref + 0.15);
text(ax4, 2.40, 74, 'Stateflow', 'HorizontalAlignment', 'right', ...
    'FontName', st.font_name, 'FontSize', st.font_size_annot, 'Color', st.c_red);
text(ax4, 2.40, 63, '周期检查点门槛', 'HorizontalAlignment', 'right', ...
    'FontName', st.font_name, 'FontSize', st.font_size_annot, 'Color', st.c_red);
text(ax4, 2.40, 51, '{\it K}_{prot}^{min} = 3', 'HorizontalAlignment', 'right', ...
    'FontName', st.font_name, 'FontSize', st.font_size_annot, 'Color', st.c_red);
st.apply_axes(ax4, 'open');
xticks(ax4, K_vec);
xticklabels(ax4, {'{\it K}_j=1', '{\it K}_j=2', '{\it K}_j=3\newline(门槛)', '{\it K}_j=4\newline(原型)'});
xtickangle(ax4, 0);
ylim(ax4, [0, 128]);
ylabel(ax4, '闭环按期交付率 (%)', 'FontSize', st.font_size_label);
title(ax4, '(d) 片上缓冲槽位上限对实时可用性的阶跃门槛', 'FontSize', st.font_size_title);

st.save_figure(fig, fig_dir, 'fig11_exp11_precision_security_pool');
close(fig);
end

function [max_u_err, max_pos_err] = measure_quant_err(cfg, lf, N)
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; sc = cfg.scenario;
sc_fp = 2^lf;
C_q  = round(c.C  * sc_fp) / sc_fp;
Dm_q = round(c.Dm * sc_fp) / sc_fp;
As_q = round(c.As * sc_fp) / sc_fp;
Bs_q = round(c.Bs * sc_fp) / sc_fp;

x_q = sc.x0_nominal; x_d = sc.x0_nominal;
X_q = zeros(p.nx, 1); X_d = zeros(p.nx, 1);
ap_q = zeros(p.nu, 1); ap_d = zeros(p.nu, 1);
dt = 4e-4;
max_u_err = 0; max_pos_err = 0;

for k = 0:(N - 1)
    max_pos_err = max(max_pos_err, max(abs(x_q([1,3]) - x_d([1,3]))));
    mq = round([x_q(1); x_q(3)] * sc_fp) / sc_fp;
    md = [x_d(1); x_d(3)];
    Xq_r = round(X_q * sc_fp) / sc_fp;
    uq = C_q * Xq_r + Dm_q * mq;
    Wq = round((As_q * Xq_r + Bs_q * mq) * sc_fp) / sc_fp;
    ud = c.C * X_d + c.Dm * md;
    Wd = c.As * X_d + c.Bs * md;

    max_u_err = max(max_u_err, max(abs(uq - ud)));
    aq = max(-p.i_max, min(p.i_max, uq));
    ad = max(-p.i_max, min(p.i_max, ud));

    x_q = amb_nonlinear_step(x_q, ap_q, aq, t.Ts, t.Delta, dt, p);
    x_d = amb_nonlinear_step(x_d, ap_d, ad, t.Ts, t.Delta, dt, p);
    X_q = Wq + round((c.L * (aq - uq)) * sc_fp) / sc_fp;
    X_d = Wd + c.L * (ad - ud);
    ap_q = aq; ap_d = ad;
end
end
