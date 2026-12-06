function res4 = exp4_phase_bitwidth_coupling(cfg, fig_dir)
%EXP4_PHASE_BITWIDTH_COUPLING Exp 4: Reverse coupling from actuation phase Delta
%   -> disturbance l1 amplification -> full-horizon operand envelope B_xi
%   -> modulus bit-width budget & 32-bit pseudo-Mersenne word jump (n_w: 6 -> 7)
%   -> communication & O(n_w^2) field multiplication cost surge.

fprintf('\n=== [Exp 4] Actuation Phase -> Disturbance Amplification -> Word-Count (6->7) Reverse Coupling ===\n');
p = cfg.plant; t = cfg.timing; hw = cfg.hw;

ratios = linspace(0.0, 1.0, 101)';
n_pts = numel(ratios);

rho_arr      = NaN(n_pts, 1);
alpha_arr    = NaN(n_pts, 1);
l1_gain_arr  = NaN(n_pts, 1);
max_op_arr   = NaN(n_pts, 1);
max_Bu_arr   = NaN(n_pts, 1);
unsat_arr    = false(n_pts, 1);
bits_exact   = NaN(n_pts, 1);
bits_cons    = NaN(n_pts, 1);
nw_arr       = NaN(n_pts, 1);

for i = 1:n_pts
    D_i = ratios(i) * t.Ts;
    r = phasic_discretization(cfg, t.Ts, D_i);
    rho_arr(i)     = r.rho;
    alpha_arr(i)   = r.alpha;
    l1_gain_arr(i) = r.l1_gain_eps_a;
    max_op_arr(i)  = r.max_operand;
    max_Bu_arr(i)  = r.max_B_u;
    unsat_arr(i)   = r.is_unsaturated;
    bits_exact(i)  = r.min_log2_p_exact;
    bits_cons(i)   = r.min_floor_log2_p;
    nw_arr(i)      = r.nw;
end

% Key reference points: half-period (0.50), late-phase (0.90), full-period (1.00)
r_half = phasic_discretization(cfg, t.Ts, 0.50 * t.Ts);
r_late = phasic_discretization(cfg, t.Ts, 0.90 * t.Ts);
r_full = phasic_discretization(cfg, t.Ts, 1.00 * t.Ts);

% Deterministic protocol cost comparison between n_w = 6 and n_w = 7
rep6 = protocol_analytics(p.nx, p.nm, p.nu, 6, hw, t.Ts, 0.50*t.Ts, 0.50*t.Ts - 1e-3);
rep7 = protocol_analytics(p.nx, p.nm, p.nu, 7, hw, t.Ts, 0.90*t.Ts, 0.90*t.Ts - 1e-3);

idx_jump = find(nw_arr == 7, 1, 'first');
jump_ratio = ratios(idx_jump);
idx_unstab = find(rho_arr >= 1.0, 1, 'first');
unstab_ratio = ratios(idx_unstab);

res4 = struct();
res4.half_rho = r_half.rho;
res4.half_alpha = r_half.alpha;
res4.half_l1_gain = r_half.l1_gain_eps_a;
res4.half_max_Bu = r_half.max_B_u;
res4.half_unsaturated = r_half.is_unsaturated;
res4.half_bits_cons = r_half.min_floor_log2_p;
res4.half_nw = r_half.nw;
res4.late90_rho = r_late.rho;
res4.late90_l1_gain = r_late.l1_gain_eps_a;
res4.late90_max_Bu = r_late.max_B_u;
res4.late90_unsaturated = r_late.is_unsaturated;
res4.late90_bits_cons = r_late.min_floor_log2_p;
res4.late90_nw = r_late.nw;
res4.full_rho = r_full.rho;
res4.nw_jump_delta_ratio = jump_ratio;
res4.unstab_delta_ratio = unstab_ratio;
res4.comm_prefix_increase_pct = 100 * (rep7.bytes_prefix_dir - rep6.bytes_prefix_dir) / rep6.bytes_prefix_dir;
res4.arith_mul_increase_pct   = 100 * ((7/6)^2 - 1);
res4.t_p1_total_nw6_ms = rep6.t_p1_arith_total_ms;
res4.t_p1_total_nw7_ms = rep7.t_p1_arith_total_ms;
res4.t_post_nw6_ms = rep6.t_online_post_ms;
res4.t_post_nw7_ms = rep7.t_online_post_ms;
res4.provenance_note = hw.provenance_note;

fprintf('  Half-period (Delta/Ts=0.50): rho=%.4f, l1=%.1f, B_u=%.3f A (<3A:%d), floor(log2p)>=%d => n_w=%d (%s)\n', ...
    r_half.rho, r_half.l1_gain_eps_a, r_half.max_B_u, r_half.is_unsaturated, r_half.min_floor_log2_p, r_half.nw, r_half.prime_label);
fprintf('  Late-phase  (Delta/Ts=0.90): rho=%.4f, l1=%.1f, B_u=%.3f A (<3A:%d), floor(log2p)>=%d => n_w=%d (%s)\n', ...
    r_late.rho, r_late.l1_gain_eps_a, r_late.max_B_u, r_late.is_unsaturated, r_late.min_floor_log2_p, r_late.nw, r_late.prime_label);
fprintf('  Full-period (Delta/Ts=1.00): rho=%.4f (UNSTABLE)\n', r_full.rho);
fprintf('  Word jump 6 -> 7 at Delta/Ts=%.2f | Prefix bytes: %d -> %d (+%.1f%%) | O(n_w^2) mul: +%.1f%%\n', ...
    jump_ratio, rep6.bytes_prefix_dir, rep7.bytes_prefix_dir, res4.comm_prefix_increase_pct, res4.arith_mul_increase_pct);

%% Publication-Grade Figure 4
st = plot_style();
fig = figure('Visible', 'off', 'Position', [80, 80, 1140, 740], 'Color', 'w');
tl = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

% Panel (a): Spectral radius & equivalent decay rate vs Delta/Ts
ax1 = nexttile(tl, 1); hold(ax1, 'on');
patch(ax1, [unstab_ratio, 1.0, 1.0, unstab_ratio], [0.6, 0.6, 1.06, 1.06], ...
    [0.98, 0.85, 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.7, 'DisplayName', '线性失稳区 (\rho \geq 1)');
plot(ax1, ratios, rho_arr, '-', 'Color', st.c_blue, 'LineWidth', 2.0, 'DisplayName', '闭环谱半径 \rho(\Psi)');
yline(ax1, 1.0, '--', 'Color', st.c_red, 'LineWidth', 1.4, 'DisplayName', '稳定边界 \rho = 1');
plot(ax1, 0.50, r_half.rho, 'o', 'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 7.5, 'DisplayName', sprintf('半周期定相 (\\rho=%.3f)', r_half.rho));
plot(ax1, 1.00, r_full.rho, 'd', 'MarkerFaceColor', st.c_red, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 7.5, 'DisplayName', sprintf('整拍延迟 (\\rho=%.3f)', r_full.rho));
st.apply_axes(ax1);
xlim(ax1, [0, 1.0]); ylim(ax1, [0.65, 1.05]);
xlabel(ax1, '归一化施加相位 \Delta / T_s (T_s = 24 ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '增广闭环谱半径 \rho(\Psi)', 'FontSize', st.font_size_label);
title(ax1, '(a) 施加相位对闭环稳定裕度的影响', 'FontSize', st.font_size_title);
legend(ax1, 'Location', 'northwest', 'FontSize', st.font_size_legend);

% Panel (b): L1 Disturbance Amplification & Full-Horizon Operand Envelope
ax2 = nexttile(tl, 2); hold(ax2, 'on');
valid = ~isnan(l1_gain_arr);
yyaxis(ax2, 'left');
semilogy(ax2, ratios(valid), l1_gain_arr(valid), '-', 'Color', st.c_blue, 'LineWidth', 2.0, ...
    'DisplayName', '{\it l}_1 扰动放大增益 (\epsilon_a \rightarrow 操作数)');
ylabel(ax2, '{\it l}_1 扰动放大增益 (对数)', 'FontSize', st.font_size_label);
ax2.YColor = st.c_blue;
set(ax2, 'YScale', 'log');
ylim(ax2, [8, 420]);

yyaxis(ax2, 'right');
plot(ax2, ratios(valid), max_op_arr(valid), '--', 'Color', st.c_orange, 'LineWidth', 2.0, ...
    'DisplayName', '运行期操作数包络上界 max|op|');
yline(ax2, 4.0, ':', 'Color', st.c_red, 'LineWidth', 1.5, 'DisplayName', '位宽跃迁阈值 2^2 = 4.0 ({\it l}_v: 27\rightarrow28)');
ylabel(ax2, '操作数幅值包络 B_\xi 上界', 'FontSize', st.font_size_label);
ax2.YColor = st.c_orange;
ylim(ax2, [1.5, 6.2]);

st.apply_axes(ax2);
xlim(ax2, [0, 1.0]);
xlabel(ax2, '归一化施加相位 \Delta / T_s', 'FontSize', st.font_size_label);
title(ax2, '(b) 推迟施加相位引发扰动放大与状态包络抬升', 'FontSize', st.font_size_title);
legend(ax2, 'Location', 'northwest', 'FontSize', st.font_size_legend);

% Panel (c): Minimum Modulus Bits & 32-bit Word Count Step (6 -> 7)
ax3 = nexttile(tl, 3); hold(ax3, 'on');
yyaxis(ax3, 'left');
plot(ax3, ratios(valid), bits_exact(valid), '-', 'Color', st.c_purple, 'LineWidth', 1.8, ...
    'DisplayName', '式(4) 严格最小位宽 log_2 p_{min}');
stairs(ax3, ratios(valid), bits_cons(valid), '--', 'Color', st.c_blue, 'LineWidth', 1.8, ...
    'DisplayName', '保守整数下界 \lfloor log_2 p \rfloor');
yline(ax3, 190, ':', 'Color', st.c_red, 'LineWidth', 1.5, 'DisplayName', '6字素数上限 \lfloor log_2(2^{191}-19) \rfloor = 190');
ylabel(ax3, '所需素域模数位宽 (bit)', 'FontSize', st.font_size_label);
ax3.YColor = st.c_blue;
ylim(ax3, [186.5, 193.5]);

yyaxis(ax3, 'right');
stairs(ax3, ratios(valid), nw_arr(valid), '-', 'Color', st.c_red, 'LineWidth', 2.2, ...
    'DisplayName', '32位伪梅森机器字数 n_w');
ylabel(ax3, '32位处理器字数 n_w (words)', 'FontSize', st.font_size_label);
ax3.YColor = st.c_red;
ylim(ax3, [5.5, 7.6]);
yticks(ax3, [6, 7]);
yticklabels(ax3, {'6 (2^{191}-19)', '7 (2^{223}-235)'});

st.apply_axes(ax3);
xlim(ax3, [0, 1.0]);
xlabel(ax3, '归一化施加相位 \Delta / T_s', 'FontSize', st.font_size_label);
title(ax3, sprintf('(c) Q25 (\\kappa=128) 位宽反向校核与字数跃迁 (\\Delta/T_s=%.2f)', jump_ratio), ...
    'FontSize', st.font_size_title);
legend(ax3, 'Location', 'northwest', 'FontSize', st.font_size_legend);

% Panel (d): Communication Payload & O(n_w^2) Arithmetic Cost Surge (n_w=6 -> 7)
ax4 = nexttile(tl, 4); hold(ax4, 'on');
v6 = [rep6.elem_bytes, rep6.bytes_prefix_dir, rep6.material_bytes_per_slot, rep6.t_p1_arith_total_ms];
v7 = [rep7.elem_bytes, rep7.bytes_prefix_dir, rep7.material_bytes_per_slot, rep7.t_p1_arith_total_ms];
rel6 = 100 * ones(1, 4);
rel7 = 100 * (v7 ./ v6);

bh = bar(ax4, 1:4, [rel6; rel7]', 'grouped', 'BarWidth', 0.65);
bh(1).FaceColor = st.c_blue;   bh(1).DisplayName = 'n_w = 6 (2^{191}-19, \Delta/T_s=0.50)';
bh(2).FaceColor = st.c_red;    bh(2).DisplayName = 'n_w = 7 (2^{223}-235, \Delta/T_s=0.90)';
for idx_b = 1:4
    inc = rel7(idx_b) - 100;
    if idx_b < 4
        lbl = sprintf('+%.1f%%\n(%d\\rightarrow%d)', inc, round(v6(idx_b)), round(v7(idx_b)));
    else
        lbl = sprintf('+%.1f%%\n(%.2f\\rightarrow%.2f)', inc, v6(idx_b), v7(idx_b));
    end
    text(ax4, idx_b + 0.16, rel7(idx_b) + 3.0, lbl, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
        'FontName', st.font_name, 'FontSize', 8.0, 'FontWeight', 'bold', 'Color', st.c_red);
end
st.apply_axes(ax4);
xticks(ax4, 1:4);
xticklabels(ax4, {'单元素 (B)', '前缀单向 (B)', '单槽材料 (B)', 'P1算术* (ms)'});
ylim(ax4, [0, 198]);
ylabel(ax4, '相对 n_w=6 基准代价 (%)', 'FontSize', st.font_size_label);
title(ax4, '(d) 字数跳变导致的通信与算术代价反向放大', 'FontSize', st.font_size_title);
legend(ax4, 'Location', 'north', 'Orientation', 'horizontal', 'FontSize', 7.8);

sgtitle(tl, {'实验4：施加相位 \Delta \rightarrow 扰动放大 \rightarrow 模数字数 n_w 跳变 (6\rightarrow7) 反向耦合闭环', ...
    '(*算术耗时为基于 STM32F103 实测单算子基元的参数化模型评估，非新平台板级实测)'}, ...
    'FontName', st.font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

st.save_figure(fig, fig_dir, 'fig4_exp4_phase_bitwidth_coupling');
close(fig);
end
