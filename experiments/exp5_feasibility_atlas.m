function res5 = exp5_feasibility_atlas(cfg, fig_dir)
%EXP5_FEASIBILITY_ATLAS Exp 5: Cross-layer real-time & control joint feasibility
%   atlas across (Ts, Delta/Ts) and across resource-constrained MCU tiers /
%   controller dimensions.
%
%   Academic rigor notice:
%     All compute timing bounds are parameterized model evaluations extrapolated
%     from measured STM32F103C8T6 single-operator primitives (NOT new board-level
%     hardware measurements), explicitly annotated on all outputs and figures.

fprintf('\n=== [Exp 5] Cross-Layer Real-Time & Control Joint Feasibility Atlas ===\n');
p = cfg.plant; hw_base = cfg.hw; fp = cfg.fp;

%% Part A: (Ts, Delta/Ts) Joint Feasibility Map for 2-DOF AMB (Fixed Controller)
Ts_grid_ms = linspace(14, 34, 81);
dr_grid    = linspace(0.15, 1.00, 86);
[TS, DR] = meshgrid(Ts_grid_ms, dr_grid);

rho_map    = NaN(size(TS));
nw_map     = NaN(size(TS));
feas_online = false(size(TS));
feas_fb     = false(size(TS));
feas_stab   = false(size(TS));
feas_joint  = false(size(TS));

for j = 1:numel(Ts_grid_ms)
    Ts_s = Ts_grid_ms(j) * 1e-3;
    for i = 1:numel(dr_grid)
        D_s = dr_grid(i) * Ts_s;
        Du_s = max(1e-4, D_s - 1e-3); % 1 ms latch setup guard before Delta (paper Sec. 4.3)
        pd = phasic_discretization(cfg, Ts_s, D_s);
        rho_map(i, j) = pd.rho;
        nw_eff = pd.nw;
        if isnan(nw_eff)
            nw_eff = fp.nw_nominal; % evaluate timing at nominal word count if unstable
        end
        nw_map(i, j) = pd.nw;

        rep_ij = protocol_analytics(p.nx, p.nm, p.nu, nw_eff, hw_base, Ts_s, D_s, Du_s);
        % Boundary 1: Post-sample strict command acceptance D_u
        feas_online(i, j) = rep_ij.preshift_online_feasible;
        % Boundary 2: Proposition 1 cross-cycle feedback release for pre-sample prefix readiness:
        %   h + t_fb + t_prefix <= Ts  AND  h + Lambda_fb - Ts < Du
        t_pref_done_ms = rep_ij.h_nominal_ms + rep_ij.t_fb_stage_ms + rep_ij.t_prefix_stage_ms;
        feas_fb(i, j) = rep_ij.preshift_feedback_feasible && (t_pref_done_ms <= Ts_s * 1e3);
        % Boundary 3: Closed-loop stability rho(Psi) < 1
        feas_stab(i, j) = pd.is_stable;
        feas_joint(i, j) = feas_online(i, j) && feas_fb(i, j) && feas_stab(i, j);
    end
end

% Extract clean boundary curves as functions of Ts_ms
bound_online_dr = NaN(size(Ts_grid_ms)); % lower bound on Delta/Ts from post-sample D_u
bound_fb_dr     = NaN(size(Ts_grid_ms)); % upper bound on Delta/Ts from Proposition 1 feedback release
bound_stab_dr   = NaN(size(Ts_grid_ms)); % upper bound on Delta/Ts from rho(Psi) < 1
bound_nw7_dr    = NaN(size(Ts_grid_ms)); % contour where n_w jumps from 6 to 7

for j = 1:numel(Ts_grid_ms)
    idx_on = find(feas_online(:, j), 1, 'first');
    if ~isempty(idx_on), bound_online_dr(j) = dr_grid(idx_on); end

    idx_fb = find(feas_fb(:, j), 1, 'last');
    if ~isempty(idx_fb), bound_fb_dr(j) = dr_grid(idx_fb); end

    idx_st = find(feas_stab(:, j), 1, 'last');
    if ~isempty(idx_st), bound_stab_dr(j) = dr_grid(idx_st); end

    idx_n7 = find(nw_map(:, j) >= 7, 1, 'first');
    if ~isempty(idx_n7), bound_nw7_dr(j) = dr_grid(idx_n7); end
end

% Verify nominal operating point (Ts = 24 ms, Delta/Ts = 0.50) is strictly inside joint feasible region
rep_nom = protocol_analytics(p.nx, p.nm, p.nu, fp.nw_nominal, hw_base, cfg.timing.Ts, cfg.timing.Delta, cfg.timing.Du);
pd_nom  = phasic_discretization(cfg, cfg.timing.Ts, cfg.timing.Delta);
nom_feasible = rep_nom.preshift_realtime_feasible && pd_nom.is_stable;

%% Part B: Cross-Platform Parameterized Minimum Feasible Period T_s_min vs Controller Dimension
% Three constrained edge resource tiers (explicitly parameterized model evaluations!)
tiers = struct( ...
    'name',      {'T1: STM32F103级 (72MHz, 500k UART, 2.25M SPI)*', ...
                  'T2: 增强链路级 (72MHz, 1M UART, 4.5M SPI)*', ...
                  'T3: Cortex-M4级 (168MHz, 2M UART, 9M SPI)*'}, ...
    'f_cpu_hz',  {72e6,   72e6,   168e6}, ...
    'uart_baud', {500e3,  1.0e6,  2.0e6}, ...
    'spi_hz',    {2.25e6, 4.5e6,  9.0e6} ...
);

% Representative controller dimensions (nx, nm, nu, nw, label)
dim_cases = {
    3, 2, 1, 8, 'IP570 (4x5, n_w=8)';
    4, 1, 1, 6, '伺服 (5x5, n_w=6)';
    4, 2, 2, 6, 'AMB (6x6, n_w=6)';
    4, 2, 2, 7, 'AMB (6x6, n_w=7)';
    6, 2, 2, 6, 'MIMO (8x8, n_w=6)';
};
n_dims = size(dim_cases, 1);
n_tiers = numel(tiers);

Ts_min_preshift = zeros(n_dims, n_tiers);
Ts_min_post     = zeros(n_dims, n_tiers);

for d = 1:n_dims
    nx_d = dim_cases{d, 1}; nm_d = dim_cases{d, 2}; nu_d = dim_cases{d, 3}; nw_d = dim_cases{d, 4};
    for tr = 1:n_tiers
        hw_t = hw_base;
        hw_t.f_cpu_hz  = tiers(tr).f_cpu_hz;
        hw_t.uart_baud = tiers(tr).uart_baud;
        hw_t.spi_hz    = tiers(tr).spi_hz;
        % At half-period phasic actuation (Delta = 0.5*Ts, Du = 0.5*Ts - 1 ms):
        %   Condition 1 (online):   b_online < 0.5*Ts - 1  => Ts > 2*(b_online + 1)
        %   Condition 2 (feedback): (0.5*Ts + t_rcpt) + Lambda_fb - Ts < 0.5*Ts - 1
        %                           => Ts > t_rcpt + Lambda_fb + 1
        rep_tmp = protocol_analytics(nx_d, nm_d, nu_d, nw_d, hw_t, 0.050, 0.025, 0.024);
        Ts_min_on = 2.0 * (rep_tmp.b_online_preshift_ms + 1.0);
        Ts_min_fb = hw_t.receipt_delay_after_latch_ms + rep_tmp.Lambda_fb_to_O_next_ms + 1.0;
        Ts_min_preshift(d, tr) = max(Ts_min_on, Ts_min_fb);
        % Post-sample requires t_online_post < 0.5*Ts - 1 => Ts > 2*(t_online_post + 1)
        Ts_min_post(d, tr) = 2.0 * (rep_tmp.t_online_post_ms + 1.0);
    end
end

joint_area_pct = 100 * mean(feas_joint(:));
res5 = struct();
res5.nominal_point_feasible = nom_feasible;
res5.joint_feasible_grid_pct = joint_area_pct;
res5.amb_nw6_Ts_min_T1_ms = Ts_min_preshift(3, 1);
res5.amb_nw6_Ts_min_post_T1_ms = Ts_min_post(3, 1);
res5.amb_nw7_Ts_min_T1_ms = Ts_min_preshift(4, 1);
res5.amb_nw6_Ts_min_T3_ms = Ts_min_preshift(3, 3);
res5.servo_nw6_Ts_min_T1_ms = Ts_min_preshift(2, 1);
res5.Ts_min_preshift_table = Ts_min_preshift;
res5.Ts_min_post_table = Ts_min_post;
res5.is_parameterized_extrapolation = true;
res5.provenance_note = hw_base.provenance_note;

fprintf('  Joint feasible region occupies %.1f%% of (Ts, Delta/Ts) grid; nominal (24ms, 0.50) feasible=%d\n', ...
    joint_area_pct, nom_feasible);
fprintf('  AMB (6x6, n_w=6) on T1 (72MHz/500k UART): T_s_min = %.2f ms (preshift) vs %.2f ms (post-sample)\n', ...
    res5.amb_nw6_Ts_min_T1_ms, res5.amb_nw6_Ts_min_post_T1_ms);
fprintf('  AMB (6x6, n_w=7) on T1 (word-jump penalty): T_s_min = %.2f ms (exceeds 24 ms? %d)\n', ...
    res5.amb_nw7_Ts_min_T1_ms, res5.amb_nw7_Ts_min_T1_ms > 24.0);

%% Publication-Grade Figure 5
st = plot_style();
fig = figure('Visible', 'off', 'Position', [80, 80, 1180, 500], 'Color', 'w');
tl = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

% Panel (a): (Ts, Delta/Ts) 3-Boundary Joint Feasibility Atlas
ax1 = nexttile(tl, 1); hold(ax1, 'on');
% Shade joint feasible region cleanly via contourf
contourf(ax1, TS, DR, double(feas_joint), [0.5, 1.5], 'LineStyle', 'none', ...
    'FaceColor', st.c_green, 'FaceAlpha', 0.24, 'DisplayName', '三边界联合可行域');

plot(ax1, Ts_grid_ms, bound_online_dr, '-', 'Color', st.c_blue, 'LineWidth', 2.2, ...
    'DisplayName', '边界①: 采样后截止 D_u 下界');
plot(ax1, Ts_grid_ms, bound_fb_dr, '-', 'Color', st.c_purple, 'LineWidth', 2.2, ...
    'DisplayName', '边界②: 命题1跨周期反馈上界');
plot(ax1, Ts_grid_ms, bound_stab_dr, '-', 'Color', st.c_red, 'LineWidth', 2.2, ...
    'DisplayName', '边界③: 闭环稳定边界 (\rho = 1)');
plot(ax1, Ts_grid_ms, bound_nw7_dr, '--', 'Color', st.c_orange, 'LineWidth', 1.8, ...
    'DisplayName', '位宽跃迁界 (n_w: 6 \rightarrow 7)');

% Mark nominal operating point (24 ms, 0.50)
plot(ax1, 24.0, 0.50, 'p', 'MarkerSize', 12, 'MarkerFaceColor', st.c_green, ...
    'MarkerEdgeColor', st.c_dark, 'LineWidth', 1.2, 'DisplayName', '本文工作点 (24 ms, 0.50)');

% Clear region labels inside non-overlapping zones
text(ax1, 24.0, 0.56, '三边界联合可行域', 'FontName', st.font_name, 'FontSize', 9.2, ...
    'FontWeight', 'bold', 'Color', [0.0, 0.42, 0.30], 'HorizontalAlignment', 'center');
text(ax1, 28.5, 0.22, '采样后在线超期区', 'FontName', st.font_name, 'FontSize', 8.5, ...
    'Color', st.c_blue, 'HorizontalAlignment', 'center');
text(ax1, 18.2, 0.85, '跨周期反馈超期区', 'FontName', st.font_name, 'FontSize', 8.5, ...
    'Color', st.c_purple, 'HorizontalAlignment', 'center');
text(ax1, 31.0, 0.72, '闭环失稳区', 'FontName', st.font_name, 'FontSize', 8.5, ...
    'Color', st.c_red, 'HorizontalAlignment', 'center');

st.apply_axes(ax1);
xlim(ax1, [14, 34]); ylim(ax1, [0.15, 1.00]);
xlabel(ax1, '采样周期 T_s (ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '归一化施加相位 \Delta / T_s', 'FontSize', st.font_size_label);
title(ax1, '(a) 2-DOF AMB 三边界跨层实时—控制联合可行域*', 'FontSize', st.font_size_title);
legend(ax1, 'Location', 'southwest', 'FontSize', 7.8);

% Panel (b): Cross-Platform Parameterized Minimum Feasible Period T_s_min
ax2 = nexttile(tl, 2); hold(ax2, 'on');
bh = bar(ax2, 1:n_dims, [Ts_min_post(:, 1), Ts_min_preshift(:, 1), Ts_min_preshift(:, 2), Ts_min_preshift(:, 3)], ...
    'grouped', 'BarWidth', 0.78);
bh(1).FaceColor = st.c_red;    bh(1).DisplayName = 'T1 前缀后置 (72MHz/500k)*';
bh(2).FaceColor = st.c_blue;   bh(2).DisplayName = 'T1 前缀前移 (72MHz/500k)*';
bh(3).FaceColor = st.c_orange; bh(3).DisplayName = 'T2 前缀前移 (72MHz/1M)*';
bh(4).FaceColor = st.c_green;  bh(4).DisplayName = 'T3 前缀前移 (168MHz/2M)*';

yline(ax2, 24.0, '--', 'Color', st.c_dark, 'LineWidth', 1.3, 'DisplayName', '2-DOF AMB 基准周期 T_s = 24 ms');
yline(ax2, 20.0, ':',  'Color', st.c_gray, 'LineWidth', 1.3, 'DisplayName', 'IP570 / 伺服周期 T_s = 20 ms');

st.apply_axes(ax2);
xticks(ax2, 1:n_dims);
xticklabels(ax2, dim_cases(:, 5));
xtickangle(ax2, 15);
ylim(ax2, [0, 56]);
ylabel(ax2, '半周期定相最小可行周期 T_s^{min} (ms)', 'FontSize', st.font_size_label);
title(ax2, '(b) 跨维度与跨受限端侧资源等级最小可行周期*', 'FontSize', st.font_size_title);
legend(ax2, 'Location', 'northwest', 'FontSize', 7.8, 'NumColumns', 2);

sgtitle(tl, {'实验5：跨层实时—控制联合可行域与跨端侧平台参数化评估图谱', ...
    '(*注：计算耗时为基于 STM32F103 实测单算子基元的参数化模型外推，非新平台板级实测)'}, ...
    'FontName', st.font_name, 'FontSize', 11.5, 'FontWeight', 'bold');

st.save_figure(fig, fig_dir, 'fig5_exp5_feasibility_atlas');
close(fig);
end
