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
        rep_t = protocol_analytics(nx_d, nm_d, nu_d, nw_d, hw_t, 0.050, 0.025, 0.024);
        if tr == 1, pref_fracs(d) = 100 * rep_t.prefix_logic_fraction; end
        Ts_on = 2.0 * (rep_t.b_online_preshift_ms + 1.0);
        Ts_fb = hw_t.receipt_delay_after_latch_ms + rep_t.Lambda_fb_to_O_next_ms + 1.0;
        Ts_min_pre(d, tr)  = max(Ts_on, Ts_fb);
        Ts_min_post(d, tr) = 2.0 * (rep_t.t_online_post_ms + 1.0);
    end
end

%% Panel (c): STM32F103 20 KB SRAM Memory Wall Across Dimension n_x & Word Count n_w
% Anchored to Table tab:resource-budget Party 2 static footprint:
%   Base firmware + stack + DMA/comm buffers = 16480 B;
%   4-slot supplement pool = 4 * (nr + 2*nx) * (4*nw) + 16 B (for IP570: 4*(4+6)*32+16 = 1296 B -> 17776 B!)
%   Plus incremental matrix/state working buffers for larger dimensions: (nr*nd + 3*nx)*(4*nw) - IP570 baseline
nx_sram_vec = [3, 4, 6, 8];
nm_sram_vec = [2, 2, 2, 2];
nu_sram_vec = [1, 2, 2, 2];
nw_sram_vec = [6, 7, 8];
sram_kb_v1  = zeros(numel(nx_sram_vec), numel(nw_sram_vec));
sram_kb_v2  = zeros(numel(nx_sram_vec), numel(nw_sram_vec));

base_work_ip570 = (4 * 5 + 3 * 3) * 32; % IP570 working matrix/state buffers already inside 16480 B
for i = 1:numel(nx_sram_vec)
    nxi = nx_sram_vec(i); nmi = nm_sram_vec(i); nui = nu_sram_vec(i);
    nri = nxi + nui; ndi = nxi + nmi;
    for j = 1:numel(nw_sram_vec)
        bej = 4 * nw_sram_vec(j);
        pool_v1 = 4 * (nri + 2 * nxi) * bej + 16;
        work_v1 = (nri * ndi + 3 * nxi) * bej;
        sram_v1_b = (hw.sram_p2_base_bytes - base_work_ip570) + work_v1 + pool_v1;
        % Variant 2 adds nu columns to prefix matrix & 4-slot local mask buffers (+(nri*nui + nui)*bej*4)
        extra_v2_b = 4 * (nri * nui + nui) * bej;
        sram_kb_v1(i, j) = sram_v1_b / 1024.0;
        sram_kb_v2(i, j) = (sram_v1_b + extra_v2_b) / 1024.0;
    end
end

%% Panel (d): Online AEAD Link Authentication (+16 B tag/frame + crypto) vs UART Baud Rate
% Matches Chapter 4 Table tab:privacy-check & Chapter 6 Sec. 6.2:
%   Online critical path carries 8 inter-chip frames (2 Acq/Drv SPI1 + 2 Prot<->P1 UART +
%   1 peer suffix + 1 peer trunc + 2 peer sync). Adding 16 B AEAD tag per frame:
%   - At 500 kbaud UART & 2.25 MHz SPI:
%     UART 2 frames x 16 B = 32 B -> 0.640 ms; SPI 6 frames x 16 B = 96 B -> 0.341 ms -> total +0.981 ms!
%   - Lightweight AEAD (ChaCha20-Poly1305 / ASCON-128a) on 72 MHz Cortex-M3:
%     ~0.04 ms/frame crypto overhead (8 frames x 2 endpoints on critical path ~0.32 ms; conservative 0.50 ms).
baud_scan_k = linspace(450, 2500, 83); % 450 kbaud .. 2.5 Mbaud
lat_no_aead_ms    = zeros(size(baud_scan_k));
lat_aead_wire_ms  = zeros(size(baud_scan_k));
lat_aead_full_ms  = zeros(size(baud_scan_k));
lat_aead_spi45_ms = zeros(size(baud_scan_k));

% Evaluate actual non-preemptive DES at hardware nominal h_0 = 10.129 ms (T_s = 20 ms, D_u = 9 ms)
for i = 1:numel(baud_scan_k)
    bd = baud_scan_k(i) * 1e3;
    d0 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', 0,  'aead_per_frame_cpu_ms', 0.0));
    d1 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.0));
    d2 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.06));
    d3 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', bd, 'spi_hz', 4.5e6, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.06));
    lat_no_aead_ms(i)    = d0.max_lat_subseq_ms;
    lat_aead_wire_ms(i)  = d1.max_lat_subseq_ms;
    lat_aead_full_ms(i)  = d2.max_lat_subseq_ms;
    lat_aead_spi45_ms(i) = d3.max_lat_subseq_ms;
end

% Exact 500 kbaud baseline vs AEAD & minimum baud thresholds to satisfy D_u = 9 ms
d0_500 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', 0,  'aead_per_frame_cpu_ms', 0.0));
d1_500 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.0));
d2_500 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.06));
d3_500 = ip570_des_scheduler(cfg, hw.meas_h0_ms, 8, struct('uart_baud', 500e3, 'spi_hz', 4.5e6, 'aead_tag_bytes', 16, 'aead_per_frame_cpu_ms', 0.06));

idx_b_wire = find(lat_aead_wire_ms < 9.0, 1, 'first');
idx_b_full = find(lat_aead_full_ms < 9.0, 1, 'first');
min_baud_aead_wire_k = baud_scan_k(idx_b_wire);
if isempty(idx_b_full)
    min_baud_aead_full_k = NaN;
else
    min_baud_aead_full_k = baud_scan_k(idx_b_full);
end
idx_b_spi45 = find(lat_aead_spi45_ms < 9.0, 1, 'first');
min_baud_aead_spi45_k = baud_scan_k(idx_b_spi45);

res4 = struct();
res4.joint_feasible_pct    = joint_area_pct;
res4.stab_at_30ms_ms       = stab_at_30_ms;
res4.ip570_nw8_Ts_min_T1   = Ts_min_pre(1, 1);
res4.ip570_nw8_Ts_post_T1  = Ts_min_post(1, 1);
res4.mimo10_prefix_frac    = pref_fracs(end);
res4.prefix_fracs_pct      = pref_fracs;
res4.Ts_min_pre            = Ts_min_pre;
res4.Ts_min_post           = Ts_min_post;
res4.sram_kb_v1            = sram_kb_v1;
res4.sram_kb_v2            = sram_kb_v2;
res4.lat_500k_no_aead_ms   = d0_500.max_lat_subseq_ms;
res4.lat_500k_aead_wire_ms = d1_500.max_lat_subseq_ms;
res4.lat_500k_aead_full_ms = d2_500.max_lat_subseq_ms;
res4.lat_500k_aead_spi45_ms = d3_500.max_lat_subseq_ms;
res4.aead_500k_wire_pen_ms = d1_500.max_lat_subseq_ms - d0_500.max_lat_subseq_ms;
res4.min_baud_aead_wire_k  = min_baud_aead_wire_k;
res4.min_baud_aead_full_k  = min_baud_aead_full_k;
res4.min_baud_aead_spi45_k = min_baud_aead_spi45_k;

fprintf('  IP570 Joint Feasible Region = %.1f%% | Stability boundary @ Ts=30ms: %.2f ms (Table 4.7: 10.54 ms)\n', ...
    joint_area_pct, stab_at_30_ms);
fprintf('  Prefix share scales %.1f%% (4x5) -> %.1f%% (10x10)\n', pref_fracs(1), pref_fracs(end));
fprintf('  AEAD @ 500 kbaud: no-AEAD %.3f ms -> +16B tag wire %.3f ms (+%.3f ms, breaches 9 ms!) -> full AEAD %.3f ms\n', ...
    res4.lat_500k_no_aead_ms, res4.lat_500k_aead_wire_ms, res4.aead_500k_wire_pen_ms, res4.lat_500k_aead_full_ms);
fprintf('  Min UART baud for <9 ms w/ AEAD: wire-only %.0f kbaud | full+SPI2.25M %.0f kbaud | full+SPI4.5M %.0f kbaud\n', ...
    min_baud_aead_wire_k, min_baud_aead_full_k, min_baud_aead_spi45_k);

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
patch(ax3, [2.6, 8.4, 8.4, 2.6], [20.0, 20.0, 26.5, 26.5], st.tint_red, ...
    'FaceAlpha', 0.45, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax3, 3, hw.sram_p2_total_bytes/1024, 'p', 'MarkerSize', 9.5, 'MarkerFaceColor', st.c_amber, ...
    'MarkerEdgeColor', st.c_dark, 'DisplayName', '实机表 4.2 (17.36 KB)');
st.apply_axes(ax3, 'open');
xlim(ax3, [2.7, 8.3]); xticks(ax3, nx_sram_vec);
xticklabels(ax3, {'{\it n}_x=3\newline(4\times5)', '{\it n}_x=4\newline(6\times6)', ...
    '{\it n}_x=6\newline(8\times8)', '{\it n}_x=8\newline(10\times10)'});
ylim(ax3, [16.3, 26.2]);
ylabel(ax3, '计算方二静态 SRAM 总需求 (KB)', 'FontSize', st.font_size_label);
title(ax3, '(c) 紧内存微控制器 20 KB SRAM 四槽容量墙', 'FontSize', st.font_size_title);
lgd3 = legend(ax3, 'Location', 'northwest');
st.style_legend(lgd3, 'framed');
lgd3.FontSize = 6.2;

% Panel (d): Online AEAD Link Authentication (+16 B/frame) vs UART Baud Rate
ax4 = nexttile(tl, 4); hold(ax4, 'on');
patch(ax4, [450, 2500, 2500, 450], [9.0, 9.0, 11.7, 11.7], st.tint_red, ...
    'FaceAlpha', 0.42, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax4, baud_scan_k, lat_no_aead_ms,    '-',  'Color', st.c_blue,   'LineWidth', st.lw_main, ...
    'DisplayName', '原型基线 (仅 CRC-16)');
plot(ax4, baud_scan_k, lat_aead_wire_ms,  '--', 'Color', st.c_orange, 'LineWidth', st.lw_main, ...
    'DisplayName', '+16 B AEAD 标签 (纯传输)');
plot(ax4, baud_scan_k, lat_aead_full_ms,  '-',  'Color', st.c_red,    'LineWidth', st.lw_main, ...
    'DisplayName', '完整 AEAD (含加解密, SPI 2.25M)');
plot(ax4, baud_scan_k, lat_aead_spi45_ms, '-.', 'Color', st.c_green,  'LineWidth', st.lw_main, ...
    'DisplayName', '完整 AEAD + SPI 4.5 MHz');
yline(ax4, 9.0, '--', 'Color', st.c_dark, 'LineWidth', 1.15, 'DisplayName', '严格截止 {\it D}_u = 9 ms');
xline(ax4, 500, ':', 'Color', st.c_gray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax4, 565, 10.72, {sprintf('500k 完整 AEAD: %.2f ms', res4.lat_500k_aead_full_ms), ...
    sprintf('升 SPI 4.5M: %.2f ms (<9 ms)', res4.lat_500k_aead_spi45_ms)}, ...
    'Interpreter', 'none', 'FontName', st.font_name, 'FontSize', 6.3, 'Color', st.c_red, ...
    'BackgroundColor', [1,1,1], 'EdgeColor', st.c_light_gray, 'Margin', 1.8);
st.apply_axes(ax4, 'open');
xlim(ax4, [450, 2500]); ylim(ax4, [4.7, 11.7]);
xlabel(ax4, '片间 UART 波特率 (kbaud，{\it h}_0 = 10.13 ms 实机回执相位)', 'FontSize', st.font_size_label);
ylabel(ax4, '独立 DES 验收延迟 (ms)', 'FontSize', st.font_size_label);
title(ax4, '(d) 启用在线 AEAD 认证的串口提速门槛核算*', 'FontSize', st.font_size_title);
lgd4 = legend(ax4, 'Location', 'northeast');
st.style_legend(lgd4, 'framed');
lgd4.FontSize = 6.2;

st.save_figure(fig, fig_dir, 'fig_mcu4_design_space_and_aead');
close(fig);
end
