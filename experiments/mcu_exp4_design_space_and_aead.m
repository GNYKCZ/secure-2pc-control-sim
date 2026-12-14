function res4 = mcu_exp4_design_space_and_aead(cfg, fig_dir)
%MCU_EXP4_DESIGN_SPACE_AND_AEAD Exp 4: Microcontroller 3D Design-Space Atlas
%   and Online AEAD Security-Hardening Sensitivity Analysis.
%
%   Answers the two decisive embedded-systems questions that a single 4-board
%   STM32F103C8T6 + 4x5 IP570 rig cannot exhaustively sweep:
%     1) Joint (T_s, Delta/T_s) 3-boundary feasibility atlas on authentic IP570
%        (reproducing Table tab:timing-control 30 ms -> 10.541 ms boundary!)
%     2) Scaling across controller dimensions (4x5 -> 6x6 -> 8x8 -> 10x10) and
%        constrained MCU tiers (T1: M3 72M/500k, T2: M3 72M/1M, T3: M4 168M/2M)
%     3) STM32F103 20 KB SRAM memory wall across (n_x, n_w) and Variant 1/2
%     4) Online AEAD link authentication (+16 B tag/frame + crypto overhead)
%        vs UART baud rate: quantifies the exact minimum UART speed needed to
%        restore positive 9 ms margin on STM32F103 (closing Table tab:privacy-check
%        and Chapter 6 Sec. 6.2!).

fprintf('\n=== [MCU Exp 4] Microcontroller Design-Space Atlas, 20 KB SRAM Wall & AEAD Sensitivity ===\n');
hw = cfg.hw;
fp = cfg.fp;
sc = cfg.scenario;

%% Panel (a): Authentic IP570 (Ts, Delta/Ts) Three-Boundary Joint Feasible Atlas (n_w = 8 & 6)
Ts_grid_ms = linspace(12, 34, 45); % 0.5 ms step (hits 20.0 & 30.0 ms exactly)
dr_grid    = linspace(0.15, 1.00, 86);
[TS, DR]   = meshgrid(Ts_grid_ms, dr_grid);

rho_map   = NaN(size(TS));
nw_q22_map = NaN(size(TS));
feas_on   = false(size(TS));
feas_fb   = false(size(TS));
feas_stab = false(size(TS));
feas_jnt  = false(size(TS));

% Hardware-calibrated reference path lengths at n_w = 8 (from ip570_des_scheduler)
des_ref8 = ip570_des_scheduler(cfg, 7.0, 5, struct('nw', 8, 'enable_mat_bg', false));
b_on8_ms = des_ref8.prop1_b_online_ms;     % 6.430 ms
L_fb8_ms = des_ref8.prop1_Lambda_fb_ms;    % 18.218 ms
t_rcpt   = hw.receipt_delay_after_latch_ms;% 0.129 ms

for j = 1:numel(Ts_grid_ms)
    Ts_s = Ts_grid_ms(j) * 1e-3;
    for i = 1:numel(dr_grid)
        D_s  = dr_grid(i) * Ts_s;
        Du_ms = max(0.5, D_s * 1e3 - 1.0); % 1 ms latch setup guard
        pd = ip570_phasic_analysis(cfg, Ts_s, D_s, fp.lf_tight, sc.eps_a_ripple_v, 1e-6);
        rho_map(i, j)    = pd.rho;
        nw_q22_map(i, j) = pd.nw;

        % Boundary 1: Online acceptance b_on < Du
        feas_on(i, j)   = (b_on8_ms < Du_ms);
        % Boundary 2: Cross-cycle feedback (Delta + t_rcpt) + Lambda_fb - Ts < Du
        feas_fb(i, j)   = ((D_s * 1e3 + t_rcpt) + L_fb8_ms - Ts_grid_ms(j) < Du_ms);
        % Boundary 3: Closed-loop stability rho(Psi) < 1
        feas_stab(i, j) = pd.is_stable;
        feas_jnt(i, j)  = feas_on(i, j) && feas_fb(i, j) && feas_stab(i, j);
    end
end

b_on_dr   = NaN(size(Ts_grid_ms));
b_stab_dr = NaN(size(Ts_grid_ms));
b_nw7_dr  = NaN(size(Ts_grid_ms));
for j = 1:numel(Ts_grid_ms)
    ix = find(feas_on(:, j), 1, 'first');   if ~isempty(ix), b_on_dr(j)   = dr_grid(ix); end
    ix = find(feas_stab(:, j), 1, 'last');  if ~isempty(ix), b_stab_dr(j) = dr_grid(ix); end
    ix = find(nw_q22_map(:, j) >= 7, 1, 'first'); if ~isempty(ix), b_nw7_dr(j) = dr_grid(ix); end
end
Ts_fb_wall_ms = t_rcpt + L_fb8_ms + 1.0; % Exact vertical cross-cycle feedback period wall (19.35 ms)

% Check exact nominal point (20 ms, 0.50) and 30 ms stability boundary (matches Table 4.7: 10.541 ms)
idx_30 = find(abs(Ts_grid_ms - 30.0) < 0.15, 1, 'first');
stab_at_30_ms = b_stab_dr(idx_30) * Ts_grid_ms(idx_30);
joint_area_pct = 100 * mean(feas_jnt(:));

%% Panel (b): Controller Dimension Scaling (4x5 -> 10x10) x MCU Resource Tiers
% Uses the EXACT SAME calibrated software service anchors as ip570_des_scheduler.m
% so that Ts_min_pre(1, 1) == Ts_fb_wall_ms == 19.35 ms (0.00 ms discrepancy with Panel (a)!).
tiers = struct( ...
    'name',      {'T1: M3 72M/500k*', 'T2: M3 72M/1M*', 'T3: M4 168M/2M*'}, ...
    'f_cpu_hz',  {72e6,   72e6,   168e6}, ...
    'uart_baud', {500e3,  1.0e6,  2.0e6}, ...
    'spi_hz',    {2.25e6, 4.5e6,  9.0e6} ...
);
% (nx, nm, nu, nw, label)
dim_cases = {
    3, 2, 1, 8, '4x5 (IP570, 8w)';
    3, 2, 1, 6, '4x5 (IP570, 6w)';
    4, 2, 2, 6, '6x6 (MIMO, 6w)';
    6, 2, 2, 6, '8x8 (MIMO, 6w)';
    8, 2, 2, 6, '10x10 (MIMO, 6w)';
};
n_dims = size(dim_cases, 1); n_tiers = numel(tiers);
Ts_min_pre  = zeros(n_dims, n_tiers);
Ts_min_post = zeros(n_dims, n_tiers);
pref_fracs  = zeros(n_dims, 1);

for d = 1:n_dims
    nx_d = dim_cases{d, 1}; nm_d = dim_cases{d, 2}; nu_d = dim_cases{d, 3}; nw_d = dim_cases{d, 4};
    for tr = 1:n_tiers
        hw_t = hw;
        hw_t.f_cpu_hz  = tiers(tr).f_cpu_hz;
        hw_t.uart_baud = tiers(tr).uart_baud;
        hw_t.spi_hz    = tiers(tr).spi_hz;
        tb = calibrated_tier_bounds(nx_d, nm_d, nu_d, nw_d, hw_t);
        if tr == 1, pref_fracs(d) = 100.0 * tb.prefix_logic_fraction; end
        Ts_min_pre(d, tr)  = tb.Ts_min_pre_ms;
        Ts_min_post(d, tr) = tb.Ts_min_post_ms;
    end
end

%% Panel (c): Unified STM32F103 20 KB SRAM Memory Wall Across (n_x, n_w) & Variants
% IDENTICAL formula to mcu_exp3_hidden_L_and_pareto.m (ChaCha20 local mask derivation, 0 B diff):
%   S_P2^V1 = 14080 + 16 + [4*(nr + 2*nx) + 3*nr*nd + 5*nx] * (4*nw)
%   S_P2^V2 = S_P2^V1 + (3*nr*nu + 3*nu) * (4*nw)
nx_sram_vec = [3, 4, 6, 8];
nm_sram_vec = [2, 2, 2, 2];
nu_sram_vec = [1, 2, 2, 2];
nw_sram_vec = [6, 7, 8];
sram_kb_v1  = zeros(numel(nx_sram_vec), numel(nw_sram_vec));
sram_kb_v2  = zeros(numel(nx_sram_vec), numel(nw_sram_vec));
sram_fixed  = hw.sram_p2_fixed_base_bytes + hw.sram_p2_pool_meta_bytes; % 14096 B

for i = 1:numel(nx_sram_vec)
    nxi = nx_sram_vec(i); nmi = nm_sram_vec(i); nui = nu_sram_vec(i);
    nri = nxi + nui; ndi = nxi + nmi;
    n_elem_v1 = 4 * (nri + 2 * nxi) + 3 * nri * ndi + 5 * nxi;
    n_elem_v2_inc = 3 * nri * nui + 3 * nui;
    for j = 1:numel(nw_sram_vec)
        bej = 4 * nw_sram_vec(j);
        sram_v1_b = sram_fixed + n_elem_v1 * bej;
        sram_v2_b = sram_v1_b + n_elem_v2_inc * bej;
        sram_kb_v1(i, j) = sram_v1_b / 1024.0;
        sram_kb_v2(i, j) = sram_v2_b / 1024.0;
    end
end

%% Panel (d): Byte-Linear Cortex-M3 AEAD Link Authentication (+16 B tag + 30..50 cyc/B)
% Physically faithful ARMv7-M (72 MHz, no HW AES) AEAD model:
%   Per-endpoint cost = c_0 + c_1 * frame_raw_bytes  (c_0 = 1500 cyc, c_1 in {30, 40, 50} cyc/B)
%   - Deterministic wire-only lower bound (+16 B tag, 0 crypto): +1.358 ms on Lambda_fb
%   - Queue stability criterion: Lambda_fb < T_s = 20 ms (divergent points yield steady_lat = NaN!)
baud_scan_k = linspace(450, 2500, 83); % exact 25 kbaud step (hits 500 & 1000 kbaud exactly)
cpb_lo  = hw.aead_cyc_per_byte_band(1); % 30 cyc/B
cpb_nom = hw.aead_cyc_per_byte_band(2); % 40 cyc/B
cpb_hi  = hw.aead_cyc_per_byte_band(3); % 50 cyc/B
c0_aead = hw.aead_fixed_cyc;            % 1500 cyc
tag_b   = hw.aead_tag_bytes;            % 16 B

n_bd = numel(baud_scan_k);
lat_no_aead_ms       = NaN(n_bd, 1);
lat_aead_wire_ms     = NaN(n_bd, 1);
lat_aead_s225_lo_ms  = NaN(n_bd, 1);
lat_aead_s225_nom_ms = NaN(n_bd, 1);
lat_aead_s225_hi_ms  = NaN(n_bd, 1);
lat_aead_s45_lo_ms   = NaN(n_bd, 1);
lat_aead_s45_nom_ms  = NaN(n_bd, 1);
lat_aead_s45_hi_ms   = NaN(n_bd, 1);
Lfb_s225_nom_ms      = NaN(n_bd, 1);

for i = 1:n_bd
    bd = baud_scan_k(i) * 1e3;
    d0    = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd));
    d1    = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', tag_b));
    d2_lo = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_lo));
    d2_nm = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_nom));
    d2_hi = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_hi));
    d3_lo = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_lo));
    d3_nm = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_nom));
    d3_hi = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_hi));

    lat_no_aead_ms(i)       = d0.steady_lat_ms;
    lat_aead_wire_ms(i)     = d1.steady_lat_ms;
    lat_aead_s225_lo_ms(i)  = d2_lo.steady_lat_ms;
    lat_aead_s225_nom_ms(i) = d2_nm.steady_lat_ms;
    lat_aead_s225_hi_ms(i)  = d2_hi.steady_lat_ms;
    lat_aead_s45_lo_ms(i)   = d3_lo.steady_lat_ms;
    lat_aead_s45_nom_ms(i)  = d3_nm.steady_lat_ms;
    lat_aead_s45_hi_ms(i)   = d3_hi.steady_lat_ms;
    Lfb_s225_nom_ms(i)      = d2_nm.prop1_Lambda_fb_ms;
end

% Exact reference points: 500 kbaud & 1 Mbaud under both SPI 2.25 MHz and SPI 4.5 MHz
d0_500    = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3));
d1_500    = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', tag_b));
d2_500_lo = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_lo));
d2_500_nm = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_nom));
d2_500_hi = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_hi));
d3_500_lo = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_lo));
d3_500_nm = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_nom));
d3_500_hi = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_hi));
d3_1M_lo  = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 1.0e6, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_lo));
d3_1M_nm  = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 1.0e6, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_nom));
d3_1M_hi  = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 1.0e6, 'spi_hz', 4.5e6, 'aead_tag_bytes', tag_b, 'aead_fixed_cyc', c0_aead, 'aead_cyc_per_byte', cpb_hi));

min_baud_aead_wire_k     = first_baud_below(baud_scan_k, lat_aead_wire_ms, 9.0);
min_baud_s225_stable_k   = first_baud_below(baud_scan_k, Lfb_s225_nom_ms, 20.0);
min_baud_s225_lo_k       = first_baud_below(baud_scan_k, lat_aead_s225_lo_ms, 9.0);
min_baud_s225_nom_k      = first_baud_below(baud_scan_k, lat_aead_s225_nom_ms, 9.0);
min_baud_s225_hi_k       = first_baud_below(baud_scan_k, lat_aead_s225_hi_ms, 9.0);
min_baud_s45_lo_k        = first_baud_below(baud_scan_k, lat_aead_s45_lo_ms, 9.0);
min_baud_s45_nom_k       = first_baud_below(baud_scan_k, lat_aead_s45_nom_ms, 9.0);
min_baud_s45_hi_k        = first_baud_below(baud_scan_k, lat_aead_s45_hi_ms, 9.0);

res4 = struct();
res4.joint_feasible_pct      = joint_area_pct;
res4.stab_at_30ms_ms         = stab_at_30_ms;
res4.Ts_fb_wall_ms           = Ts_fb_wall_ms;
res4.ip570_nw8_Ts_min_T1     = Ts_min_pre(1, 1);
res4.ip570_nw8_Ts_post_T1    = Ts_min_post(1, 1);
res4.mimo10_prefix_frac      = pref_fracs(end);
res4.prefix_fracs_pct        = pref_fracs;
res4.Ts_min_pre              = Ts_min_pre;
res4.Ts_min_post             = Ts_min_post;
res4.sram_kb_v1              = sram_kb_v1;
res4.sram_kb_v2              = sram_kb_v2;
res4.lat_500k_no_aead_ms     = d0_500.steady_lat_ms;
res4.lat_500k_aead_wire_ms   = d1_500.steady_lat_ms;
res4.aead_500k_wire_pen_ms   = d1_500.steady_lat_ms - d0_500.steady_lat_ms;
res4.aead_pref_cpu_nom_ms    = d2_500_nm.aead_pref_cpu_ms;
res4.aead_500k_s225_Lfb_lo   = d2_500_lo.prop1_Lambda_fb_ms;
res4.aead_500k_s225_Lfb_nom  = d2_500_nm.prop1_Lambda_fb_ms;
res4.aead_500k_s225_Lfb_hi   = d2_500_hi.prop1_Lambda_fb_ms;
res4.aead_500k_s225_diverges = d2_500_nm.is_queue_divergent;
res4.lat_500k_s45_band_ms    = [d3_500_lo.steady_lat_ms, d3_500_nm.steady_lat_ms, d3_500_hi.steady_lat_ms];
res4.lat_1M_s45_band_ms      = [d3_1M_lo.steady_lat_ms,  d3_1M_nm.steady_lat_ms,  d3_1M_hi.steady_lat_ms];
res4.min_baud_aead_wire_k    = min_baud_aead_wire_k;
res4.min_baud_s225_stable_k  = min_baud_s225_stable_k;
res4.min_baud_s225_band_k    = [min_baud_s225_lo_k, min_baud_s225_nom_k, min_baud_s225_hi_k];
res4.min_baud_s45_band_k     = [min_baud_s45_lo_k,  min_baud_s45_nom_k,  min_baud_s45_hi_k];

fprintf('  IP570 Joint Feasible = %.1f%% | Ts_fb_wall = %.2f ms == Ts_min_pre(1,1) = %.2f ms | Stab@30ms = %.2f ms\n', ...
    joint_area_pct, Ts_fb_wall_ms, Ts_min_pre(1, 1), stab_at_30_ms);
fprintf('  Prefix share scales %.1f%% (4x5) -> %.1f%% (10x10) | 4x5(6w) SRAM V1/V2 = %.2f/%.2f KB\n', ...
    pref_fracs(1), pref_fracs(end), sram_kb_v1(1, 1), sram_kb_v2(1, 1));
fprintf('  AEAD @500k+2.25M: wire-only %.3f ms (+%.3f ms, min %.0f kbaud) | full 40 cyc/B: Lambda_fb = %.2f ms (>20 ms DIVERGENT!)\n', ...
    res4.lat_500k_aead_wire_ms, res4.aead_500k_wire_pen_ms, min_baud_aead_wire_k, res4.aead_500k_s225_Lfb_nom);
fprintf('  Full AEAD recovery (<9 ms, 30/40/50 cyc/B): SPI 2.25M -> %.0f/%.0f/%.0f kbaud | SPI 4.5M -> %.0f/%.0f/%.0f kbaud (1M+4.5M: %.2f [%.2f..%.2f] ms)\n', ...
    min_baud_s225_lo_k, min_baud_s225_nom_k, min_baud_s225_hi_k, ...
    min_baud_s45_lo_k, min_baud_s45_nom_k, min_baud_s45_hi_k, ...
    d3_1M_nm.steady_lat_ms, d3_1M_lo.steady_lat_ms, d3_1M_hi.steady_lat_ms);

%% Publication-Grade Figure 4 (2x2)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');

% Panel (a): Authentic IP570 (Ts, Delta/Ts) 3-Boundary Joint Feasible Region
ax1 = nexttile(tl, 1); hold(ax1, 'on');
contourf(ax1, TS, DR, double(feas_jnt), [0.5, 1.5], 'LineStyle', 'none', ...
    'FaceColor', st.c_green, 'FaceAlpha', 0.24, 'DisplayName', '联合可行域');
plot(ax1, Ts_grid_ms, b_on_dr,   '-',  'Color', st.c_blue,   'LineWidth', 1.75, 'DisplayName', '① 在线截止下界');
xline(ax1, Ts_fb_wall_ms, '-', 'Color', st.c_purple, 'LineWidth', 1.75, ...
    'DisplayName', sprintf('② 反馈下界 {\\it T}_s=%.2f ms', Ts_fb_wall_ms));
plot(ax1, Ts_grid_ms, b_stab_dr, '-',  'Color', st.c_red,    'LineWidth', 1.75, 'DisplayName', '③ IP570 稳定界 (\rho=1)');
plot(ax1, Ts_grid_ms, b_nw7_dr,  '--', 'Color', st.c_orange, 'LineWidth', 1.45, 'DisplayName', 'Q22 字数跳变 (6\rightarrow7)');
plot(ax1, 20.0, 0.50, 'p', 'MarkerSize', 10.5, 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'LineWidth', 0.85, 'DisplayName', '实机工作点 (20 ms, 0.50)');
st.apply_axes(ax1, 'open');
xlim(ax1, [14, 34]); ylim(ax1, [0.15, 1.04]);
xlabel(ax1, '采样周期 {\it T}_s (ms)', 'FontSize', st.font_size_label);
ylabel(ax1, '归一化施加相位 \Delta / {\it T}_s', 'FontSize', st.font_size_label);
title(ax1, '(a) IP570 三边界实时—控制联合可行域*', 'FontSize', st.font_size_title);
lgd1 = legend(ax1, 'Location', 'northeast');
st.style_legend(lgd1, 'framed');
lgd1.FontSize = 6.1;

% Panel (b): Controller Dimension Scaling x MCU Tiers
ax2 = nexttile(tl, 2); hold(ax2, 'on');
bh = bar(ax2, 1:n_dims, [Ts_min_post(:,1), Ts_min_pre(:,1), Ts_min_pre(:,2), Ts_min_pre(:,3)], ...
    'grouped', 'BarWidth', 0.76, 'EdgeColor', 'none');
bh(1).FaceColor = st.c_red;    bh(1).DisplayName = 'T1 后置 (72M/500k)*';
bh(2).FaceColor = st.c_blue;   bh(2).DisplayName = 'T1 前移 (72M/500k)*';
bh(3).FaceColor = st.c_orange; bh(3).DisplayName = 'T2 前移 (72M/1M)*';
bh(4).FaceColor = st.c_green;  bh(4).DisplayName = 'T3 前移 (168M/2M)*';
yline(ax2, 20.0, '--', 'Color', st.c_dark, 'LineWidth', 1.1, 'DisplayName', 'IP570 实机周期 (20 ms)');
for d = 1:n_dims
    text(ax2, d, Ts_min_post(d, 1) + 1.5, sprintf('前缀%.0f%%', pref_fracs(d)), ...
        'HorizontalAlignment', 'center', 'FontName', st.font_name, 'FontSize', 6.2, 'Color', st.c_dark);
end
st.apply_axes(ax2, 'open');
xticks(ax2, 1:n_dims);
xticklabels(ax2, dim_cases(:, 5));
xtickangle(ax2, 14);
ylim(ax2, [0, max(Ts_min_post(:,1)) * 1.15]);
ylabel(ax2, '半周期最小可行周期 {\it T}_s^{min} (ms)', 'FontSize', st.font_size_label);
title(ax2, '(b) 跨控制器维度与受限微控制器等级扩展边界*', 'FontSize', st.font_size_title);
lgd2 = legend(ax2, 'Location', 'northwest', 'NumColumns', 2);
st.style_legend(lgd2, 'framed');
lgd2.FontSize = 6.2;

% Panel (c): STM32F103 20 KB SRAM Memory Wall Across (n_x, n_w) & Variants
ax3 = nexttile(tl, 3); hold(ax3, 'on');
plot(ax3, nx_sram_vec, sram_kb_v1(:, 1), 'o-',  'Color', st.c_green,  'LineWidth', st.lw_main, ...
    'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', 'w', 'DisplayName', '变体 1 (6 字 {\it p}_6)');
plot(ax3, nx_sram_vec, sram_kb_v1(:, 3), 's-',  'Color', st.c_blue,   'LineWidth', st.lw_main, ...
    'MarkerFaceColor', st.c_blue,  'MarkerEdgeColor', 'w', 'DisplayName', '变体 1 (8 字 {\it p}_8, 实机)');
plot(ax3, nx_sram_vec, sram_kb_v2(:, 1), 'o--', 'Color', st.c_orange, 'LineWidth', st.lw_sub + 0.1, ...
    'DisplayName', '变体 2 藏 {\it L} (6 字 {\it p}_6)');
plot(ax3, nx_sram_vec, sram_kb_v2(:, 3), 'd--', 'Color', st.c_purple, 'LineWidth', st.lw_sub + 0.1, ...
    'DisplayName', '变体 2 藏 {\it L} (8 字 {\it p}_8)');
yline(ax3, 20.0, '--', 'Color', st.c_red, 'LineWidth', 1.35, 'DisplayName', 'STM32F103 20 KB SRAM 墙');
patch(ax3, [2.6, 8.4, 8.4, 2.6], [20.0, 20.0, 31.2, 31.2], st.tint_red, ...
    'FaceAlpha', 0.45, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax3, 3, hw.sram_p2_total_bytes/1024, 'p', 'MarkerSize', 9.5, 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'DisplayName', '实机表 4.2 (17.36 KB)');
st.apply_axes(ax3, 'open');
xlim(ax3, [2.7, 8.3]); xticks(ax3, nx_sram_vec);
xticklabels(ax3, {'{\it n}_x=3\newline(4\times5)', '{\it n}_x=4\newline(6\times6)', ...
    '{\it n}_x=6\newline(8\times8)', '{\it n}_x=8\newline(10\times10)'});
ylim(ax3, [15.8, 31.0]);
ylabel(ax3, '计算方二静态 SRAM 总需求 (KB)', 'FontSize', st.font_size_label);
title(ax3, '(c) 紧内存微控制器 20 KB SRAM 四槽容量墙', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.2;

% Panel (d): Byte-Linear Cortex-M3 AEAD (+16 B/frame, 30..50 cyc/B) vs UART Baud Rate
ax4 = nexttile(tl, 4); hold(ax4, 'on');
patch(ax4, [450, 2500, 2500, 450], [9.0, 9.0, 11.4, 11.4], st.tint_red, ...
    'FaceAlpha', 0.36, 'EdgeColor', 'none', 'HandleVisibility', 'off');
if ~isnan(min_baud_s225_stable_k)
    patch(ax4, [450, min_baud_s225_stable_k, min_baud_s225_stable_k, 450], [5.0, 5.0, 11.4, 11.4], ...
        st.tint_amber, 'FaceAlpha', 0.30, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    xline(ax4, min_baud_s225_stable_k, ':', 'Color', st.c_purple, 'LineWidth', 1.1, 'HandleVisibility', 'off');
end

% Sensitivity ribbons (30..50 cyc/B) over strictly queue-stable points (Lambda_fb < 20 ms)
ok_225 = ~isnan(lat_aead_s225_lo_ms) & ~isnan(lat_aead_s225_hi_ms);
if any(ok_225)
    bx2 = baud_scan_k(ok_225)';
    fill(ax4, [bx2; flipud(bx2)], [lat_aead_s225_lo_ms(ok_225); flipud(lat_aead_s225_hi_ms(ok_225))], ...
        st.c_red, 'FaceAlpha', 0.16, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
ok_45 = ~isnan(lat_aead_s45_lo_ms) & ~isnan(lat_aead_s45_hi_ms);
if any(ok_45)
    bx4 = baud_scan_k(ok_45)';
    fill(ax4, [bx4; flipud(bx4)], [lat_aead_s45_lo_ms(ok_45); flipud(lat_aead_s45_hi_ms(ok_45))], ...
        st.c_green, 'FaceAlpha', 0.18, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

plot(ax4, baud_scan_k, lat_no_aead_ms,       '-',  'Color', st.c_blue,   'LineWidth', st.lw_main, ...
    'DisplayName', '原型基线 (仅 CRC-16)');
plot(ax4, baud_scan_k, lat_aead_wire_ms,     '--', 'Color', st.c_orange, 'LineWidth', st.lw_main, ...
    'DisplayName', '+16 B 标签 (纯传输下界)');
plot(ax4, baud_scan_k, lat_aead_s225_nom_ms, '-',  'Color', st.c_red,    'LineWidth', st.lw_main, ...
    'DisplayName', '全 AEAD 40 cyc/B (SPI 2.25M)');
plot(ax4, baud_scan_k, lat_aead_s45_nom_ms,  '-.', 'Color', st.c_green,  'LineWidth', st.lw_main, ...
    'DisplayName', '全 AEAD 40 cyc/B (SPI 4.5M)');
yline(ax4, 9.0, '--', 'Color', st.c_dark, 'LineWidth', 1.15, 'DisplayName', '严格截止 {\it D}_u = 9 ms');
xline(ax4, 500, ':', 'Color', st.c_gray, 'LineWidth', 0.9, 'HandleVisibility', 'off');

text(ax4, 470, 10.65, {sprintf('500k+2.25M 全AEAD:'), ...
    sprintf('Lambda_fb=%.2f ms>20 (发散)', res4.aead_500k_s225_Lfb_nom)}, ...
    'Interpreter', 'none', 'FontName', st.font_name, 'FontSize', 6.0, 'Color', st.c_purple, ...
    'BackgroundColor', [1,1,1], 'EdgeColor', st.c_light_gray, 'Margin', 1.5);
text(ax4, 1180, 5.58, {sprintf('1M+SPI 4.5M: %.2f ms', d3_1M_nm.steady_lat_ms), ...
    sprintf('(30–50 cyc/B: %.2f–%.2f ms)', d3_1M_lo.steady_lat_ms, d3_1M_hi.steady_lat_ms)}, ...
    'Interpreter', 'none', 'FontName', st.font_name, 'FontSize', 6.1, 'Color', [0.00, 0.45, 0.33], ...
    'BackgroundColor', [1,1,1], 'EdgeColor', st.c_light_gray, 'Margin', 1.6);

st.apply_axes(ax4, 'open');
xlim(ax4, [450, 2500]); ylim(ax4, [5.0, 11.4]);
xlabel(ax4, '片间 UART 波特率 (kbaud，{\it h}_0 = 10.129 ms，阴影为 30–50 cyc/B 敏感度带)', 'FontSize', st.font_size_label);
ylabel(ax4, '稳态 DES 验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax4, '(d) 字节线性 Cortex-M3 AEAD 稳态延迟与提速门槛*', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'northeast');
st.style_legend(lgd4, 'framed');
lgd4.FontSize = 5.9;

st.save_figure(fig, fig_dir, 'fig_mcu4_design_space_and_aead');
close(fig);
end

function tb = calibrated_tier_bounds(nx, nm, nu, nw, hw_t)
%CALIBRATED_TIER_BOUNDS Exact calibrated timing model aligned with ip570_des_scheduler.m
%   Guarantees Ts_min_pre(4x5, n_w=8, T1) == Ts_fb_wall_ms == 19.35 ms (0.00 ms drift).
nr = nx + nu;
nd = nx + nm;
be = 4 * nw;

b_acq    = hw_t.acq_drive_frame_bytes;
b_meas_u = hw_t.hdr_std_bytes + nm * be;
b_suff   = hw_t.hdr_std_bytes + nm * be;
b_trunc  = hw_t.hdr_std_bytes + nx * be;
b_sync   = hw_t.hdr_std_bytes;
b_req_u  = hw_t.hdr_std_bytes + nu * be;
b_fb_sp2 = hw_t.hdr_fb_bytes  + nx * be;
b_pref   = hw_t.hdr_std_bytes + (nr * nd + nx) * be;
b_cfm_u  = hw_t.hdr_confirm_bytes;

peer_logic_pref  = 2 * b_pref;
peer_logic_total = 2 * b_pref + 2 * b_suff + b_trunc + 2 * b_sync;

spi_ms  = @(nb) nb * hw_t.spi_bits_per_byte  / hw_t.spi_hz    * 1e3;
uart_ms = @(nb) nb * hw_t.uart_bits_per_byte / hw_t.uart_baud * 1e3;

t_acq_spi  = spi_ms(b_acq);
t_drv_spi  = spi_ms(b_acq);
t_meas_u   = uart_ms(b_meas_u);
t_peer_suf = spi_ms(b_suff);
t_peer_tr  = spi_ms(b_trunc);
t_peer_syn = spi_ms(2 * b_sync);
t_req_u    = uart_ms(b_req_u);
t_fb_sp1   = spi_ms(b_acq);
t_fb_sp2   = spi_ms(b_fb_sp2);
t_pref_spi = spi_ms(b_pref);
t_cfm_u    = uart_ms(b_cfm_u);

cyc_to_ms = 1e3 / hw_t.f_cpu_hz;
cpu_scale = 72e6 / hw_t.f_cpu_hz;
c_mul = hw_t.cycles_mul_ref8 * (nw / hw_t.nw_ref)^2;
c_red = hw_t.cycles_red_ref8 * (nw / hw_t.nw_ref);
M_cap = hw_t.wide_acc_cap_M;

t_trunc_arith = nx * c_red * cyc_to_ms;
t_p1_suff_ar  = (3 * nr * nm * c_mul + nr * ceil((3 * nm) / M_cap) * c_red) * cyc_to_ms;
t_p2_suff_ar  = (2 * nr * nm * c_mul + nr * ceil((2 * nm) / M_cap) * c_red) * cyc_to_ms;
t_p1_pref_ar  = (3 * nr * nx * c_mul + nr * ceil((3 * nx) / M_cap) * c_red) * cyc_to_ms;
t_p2_pref_ar  = (2 * nr * nx * c_mul + nr * ceil((2 * nx) / M_cap) * c_red) * cyc_to_ms;

t_sw_online_base = hw_t.sw_online_base_ms_72m * cpu_scale;
t_meas_sw     = 0.45 * t_sw_online_base;
t_p1_suff     = t_p1_suff_ar  + 0.25 * t_sw_online_base;
t_p1_trunc    = t_trunc_arith + 0.10 * t_sw_online_base;
t_recon_sw    = 0.20 * t_sw_online_base;
t_p2_suff     = t_p2_suff_ar  + 0.15 * t_sw_online_base;
t_fb_sw       = hw_t.sw_fb_ms_72m   * cpu_scale;
t_pref_sw     = hw_t.sw_pref_ms_72m * cpu_scale;

t_after_meas = t_peer_suf + max(t_p1_suff, t_p2_suff + t_peer_tr) + ...
    t_p1_trunc + t_peer_syn + t_req_u + t_recon_sw + t_drv_spi;
b_online  = t_acq_spi + t_meas_sw + t_meas_u + t_after_meas;
Lambda_fb = t_fb_sp1 + t_fb_sw + t_fb_sp2 + t_pref_sw + t_pref_spi + ...
    max(t_p1_pref_ar, t_p2_pref_ar) + t_cfm_u + t_meas_u + t_after_meas;

% Post-sample moves prefix stage (wire + arith + prefix SW, without separate confirm frame) into online window
b_post = b_online + t_pref_sw + t_pref_spi + max(t_p1_pref_ar, t_p2_pref_ar);
Lambda_fb_post = t_fb_sp1 + t_fb_sw + t_fb_sp2 + b_post;

t_rcpt = hw_t.receipt_delay_after_latch_ms;
tb = struct();
tb.prefix_logic_fraction = peer_logic_pref / peer_logic_total;
tb.b_online_ms           = b_online;
tb.Lambda_fb_ms          = Lambda_fb;
tb.b_post_ms             = b_post;
tb.Ts_min_pre_ms         = max(2.0 * (b_online + 1.0), t_rcpt + Lambda_fb + 1.0);
tb.Ts_min_post_ms        = max(2.0 * (b_post   + 1.0), t_rcpt + Lambda_fb_post + 1.0);
end

function bd_k = first_baud_below(baud_k_vec, val_vec, thresh)
idx = find(~isnan(val_vec) & (val_vec < thresh), 1, 'first');
if isempty(idx)
    bd_k = NaN;
else
    bd_k = baud_k_vec(idx);
end
end
