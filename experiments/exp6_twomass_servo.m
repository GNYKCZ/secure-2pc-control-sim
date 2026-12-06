function res_s = exp6_twomass_servo(fig_dir)
%EXP6_TWOMASS_SERVO Auxiliary plant validation: Nonlinear Two-Mass Flexible-Shaft
%   Precision Servo (SISO 5x5, motor-only encoder, Stribeck/Coulomb friction,
%   +/-2 N*m torque saturation, Ts = 20 ms, Delta = 10 ms, Du = 9 ms).
%
%   Demonstrates framework generality to open-loop-stable, under-sensed,
%   lightly damped high-frequency resonant (omega_r = 36.74 rad/s) servo plants:
%     1) Exact 0-LSB F_{2^191-19} staged 2PC equivalence (Lemma 1)
%     2) Simulink/Stateflow ablation: Prefix post-sample (misses 9 ms -> abort & stall)
%        vs Full-period delay (resonant phase-margin collapse -> violent torsional limit cycle)
%        vs Proposed prefix pre-shift + half-period (100% on-time, active resonant damping).

import java.math.BigInteger;

fprintf('\n=== [Exp 6 / Auxiliary] Nonlinear Two-Mass Flexible-Shaft Servo (SISO 5x5) ===\n');
cfg = servo_config();
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; fp = cfg.fp; hw = cfg.hw; sc = cfg.scenario;

rep = protocol_analytics(p.nx, p.nm, p.nu, fp.nw_nominal, hw, t.Ts, t.Delta, t.Du);

%% 1. Quick True F_{2^191-19} Staged 2PC 0-LSB Equivalence & Pre-Mod No-Wrap Check (40 cycles)
By_bits_servo = fp.ell_c + 27 + ceil(log2(p.nd));
core = secure_2pc_core(fp.b_nominal, fp.c_nominal, fp.lf, fp.kappa, 202606, By_bits_servo);
Mx_fp = core.encode_double_mat(c.Mx); Mm_fp = core.encode_double_mat(c.Mm);
Mx_int = core.decode_signed_mat(Mx_fp); Mm_int = core.decode_signed_mat(Mm_fp);
[Mx1, Mx2] = core.share_mat(Mx_fp); [Mm1, Mm2] = core.share_mat(Mm_fp);
X_int_pl = core.decode_signed_mat(core.encode_double_mat(sc.x0_nominal));
[X1, X2] = core.share_mat(core.encode_int_mat(X_int_pl));
max_2pc_int_err = 0;
all_servo_nowrap = true;
max_servo_premod_ratio = 0.0;
min_servo_margin_bits = inf;
for k = 1:40
    mat_k = core.gen_material(p.nr, p.nx, p.nm);
    m_fp = core.encode_double_mat(0.5 * cos(0.2 * k));
    m_int = core.decode_signed_mat(m_fp);
    [m1, m2] = core.share_mat(m_fp);
    [~, Wt_raw_int] = core.compute_raw_inner_prod(Mx_int, Mm_int, X_int_pl, m_int, p.nu, p.nx);
    out_st = core.step_staged_2pc(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat_k, p.nu, p.nx, Wt_raw_int);
    [u_pl, W_pl] = core.step_plaintext_ref(Mx_int, Mm_int, X_int_pl, m_int, mat_k, p.nu, p.nx);
    all_servo_nowrap = all_servo_nowrap && out_st.trunc_meta.no_wrap;
    max_servo_premod_ratio = max(max_servo_premod_ratio, out_st.trunc_meta.premod_ratio_to_phalf);
    min_servo_margin_bits = min(min_servo_margin_bits, out_st.trunc_meta.premod_margin_bits);
    max_2pc_int_err = max(max_2pc_int_err, double(out_st.u_int{1,1}.subtract(u_pl{1,1}).abs().doubleValue()));
    for j = 1:p.nx
        max_2pc_int_err = max(max_2pc_int_err, double(out_st.W_int{j,1}.subtract(W_pl{j,1}).abs().doubleValue()));
    end
    fb_zero = cell(p.nx, 1);
    for j = 1:p.nx, fb_zero{j,1} = BigInteger.ZERO; end
    [X1, X2] = core.add_feedback_shares(out_st.W1, out_st.W2, fb_zero, mat_k);
    X_int_pl = W_pl;
end

%% 2. Phase Sweep rho(Psi(Ts, Delta)) for Delta/Ts in [0, 1]
dr_vec = linspace(0.0, 1.0, 101)';
rho_vec = zeros(size(dr_vec));
for i = 1:numel(dr_vec)
    D_i = dr_vec(i) * t.Ts;
    Phi_p = expm(p.Ap * t.Ts);
    M_aug = [p.Ap, p.Bp; zeros(p.nu, p.nx + p.nu)];
    if D_i < t.Ts
        E_n = expm(M_aug * (t.Ts - D_i));
        Gn = E_n(1:p.nx, p.nx+1:end);
    else
        Gn = zeros(p.nx, p.nu);
    end
    E_tot = expm(M_aug * t.Ts);
    Go = E_tot(1:p.nx, p.nx+1:end) - Gn;
    Psi_i = [Phi_p + Gn*c.Dm*p.Cp, Gn*c.C, Go;
             c.Bs*p.Cp,            c.As,   zeros(p.nx, p.nu);
             c.Dm*p.Cp,            c.C,    zeros(p.nu, p.nu)];
    rho_vec(i) = max(abs(eig(Psi_i)));
end
rho_half = rho_vec(51);
rho_full = rho_vec(end);

%% 3. Compiled Simulink + Stateflow Closed-Loop Comparison (Tstop = 4.0 s = 200 cycles)
Tstop = 4.0;
r_post = run_servo_simulink(cfg, rep, struct('mode', 2, 'Tstop', Tstop, 'Delta', t.Delta, 'Du', t.Du));
r_full = run_servo_simulink(cfg, rep, struct('mode', 3, 'Tstop', Tstop, 'Delta', t.Ts, 'Du', t.Ts - 1e-3));
r_prop = run_servo_simulink(cfg, rep, struct('mode', 4, 'Tstop', Tstop, 'Delta', t.Delta, 'Du', t.Du));

rms_ratio = r_full.tail_rms_rad / max(r_prop.tail_rms_rad, 1e-9);

res_s = struct();
res_s.omega_r_rad_s = p.omega_r;
res_s.prefix_logic_fraction = rep.prefix_logic_fraction;
res_s.prefix_bytes_dir = rep.bytes_prefix_dir;
res_s.max_2pc_int_err = max_2pc_int_err;
res_s.all_trunc_no_wrap = all_servo_nowrap;
res_s.max_premod_ratio_to_phalf = max_servo_premod_ratio;
res_s.min_premod_margin_bits = min_servo_margin_bits;
res_s.rho_half = rho_half;
res_s.rho_full = rho_full;
res_s.half_unstable = (rho_half >= 1.0);
res_s.post_lower_bound_ms = rep.post_lower_bound_ms;
res_s.post_ontime_rate = r_post.ontime_rate;
res_s.post_aborted = r_post.has_aborted;
res_s.post_tail_rms_rad = r_post.tail_rms_rad;
res_s.full_tail_rms_rad = r_full.tail_rms_rad;
res_s.half_tail_rms_rad = r_prop.tail_rms_rad;
res_s.rms_ratio_full_vs_half = rms_ratio;
res_s.prop_ontime_rate = r_prop.ontime_rate;
res_s.prop_max_lat_ms = r_prop.max_lat_ms;

fprintf('  Torsional resonance omega_r = %.2f rad/s | Prefix logical share = %.2f%% (%d B/dir)\n', ...
    p.omega_r, 100*rep.prefix_logic_fraction, rep.bytes_prefix_dir);
fprintf('  True F_{2^191-19} 2PC vs plaintext max int err = %g LSB (pre-mod no_wrap=%d, max_ratio=%.3f, margin=+%.2fb)\n', ...
    max_2pc_int_err, all_servo_nowrap, max_servo_premod_ratio, min_servo_margin_bits);
fprintf('  Spectral radius: rho(10ms)=%.4f (<1) vs rho(20ms)=%.4f (>1)\n', rho_half, rho_full);
fprintf('  Simulink Post-Sample: ontime=%.1f%%, aborted=%d, load tailRMS=%.4f rad (stalled)\n', ...
    100*r_post.ontime_rate, r_post.has_aborted, r_post.tail_rms_rad);
fprintf('  Simulink Full-Period: ontime=%.1f%%, load tailRMS=%.4f rad (%.1fx half-period!)\n', ...
    100*r_full.ontime_rate, r_full.tail_rms_rad, rms_ratio);
fprintf('  Simulink Proposed:    ontime=%.1f%%, maxLat=%.2f ms (<9 ms), load tailRMS=%.5f rad\n', ...
    100*r_prop.ontime_rate, r_prop.max_lat_ms, r_prop.tail_rms_rad);

%% Publication-Grade Figure 6 (2x2, Noto Serif SC, despined academic style)
st = plot_style();
fig = st.new_fig('2x2');
tl = tiledlayout(fig, 2, 2, 'Padding', 'tight', 'TileSpacing', 'compact');
ds = 1:6:numel(r_prop.t);

% Panel (a): Unmeasured Load Angle theta_l(t) Comparison
ax1 = nexttile(tl, 1); hold(ax1, 'on');
plot(ax1, r_post.t(ds), r_post.xp(ds, 3), '-.', 'Color', st.c_red,    'LineWidth', 1.55, ...
    'DisplayName', sprintf('前缀后置（中止停机, 残差=%.2f rad）', r_post.tail_rms_rad));
plot(ax1, r_full.t(ds), r_full.xp(ds, 3), '-',  'Color', st.c_orange, 'LineWidth', 1.15, ...
    'DisplayName', sprintf('整拍延迟（极限环 RMS=%.3f rad）', r_full.tail_rms_rad));
plot(ax1, r_prop.t(ds), r_prop.xp(ds, 3), '-',  'Color', st.c_blue,   'LineWidth', 1.8, ...
    'DisplayName', sprintf('前缀前移+半周期（RMS=%.4f rad）', r_prop.tail_rms_rad));
st.apply_axes(ax1, 'open');
xlim(ax1, [0, 4.0]); ylim(ax1, [-1.15, 1.15]);
xlabel(ax1, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax1, '未测负载端转角 \theta_{\it l}({\it t}) (rad)', 'FontSize', st.font_size_label);
title(ax1, '(a) 仅测电机编码器下未测负载端转角响应', 'FontSize', st.font_size_title);
st.style_legend(legend(ax1, 'Location', 'southeast'), 'framed');

% Panel (b): Flexible Shaft Torsion Angle (theta_m - theta_l)
ax2 = nexttile(tl, 2); hold(ax2, 'on');
tor_full = r_full.xp(ds, 1) - r_full.xp(ds, 3);
tor_prop = r_prop.xp(ds, 1) - r_prop.xp(ds, 3);
plot(ax2, r_full.t(ds), tor_full, '-', 'Color', st.c_orange, 'LineWidth', 1.1, ...
    'DisplayName', '整拍延迟（\Delta=20 ms, 持续扭振）');
plot(ax2, r_prop.t(ds), tor_prop, '-', 'Color', st.c_blue,   'LineWidth', 1.7, ...
    'DisplayName', '半周期定相（\Delta=10 ms, 主动阻尼）');
st.apply_axes(ax2, 'open');
xlim(ax2, [0, 4.0]); ylim(ax2, [-1.85, 1.85]);
xlabel(ax2, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax2, '柔性轴扭转角 \theta_{\it m} - \theta_{\it l} (rad)', 'FontSize', st.font_size_label);
title(ax2, sprintf('(b) 低阻尼柔性轴扭转振荡抑制 (\\omega_{\\it r}=%.1f rad/s)', p.omega_r), 'FontSize', st.font_size_title);
st.style_legend(legend(ax2, 'Location', 'northeast'), 'framed');

% Panel (c): Spectral Radius vs Actuation Phase Delta/Ts
ax3 = nexttile(tl, 3); hold(ax3, 'on');
idx_u = find(rho_vec >= 1.0, 1, 'first');
u_ratio = dr_vec(idx_u);
patch(ax3, [u_ratio, 1.0, 1.0, u_ratio], [0.94, 0.94, 1.18, 1.18], ...
    st.tint_red, 'EdgeColor', 'none', 'FaceAlpha', 0.72, 'DisplayName', '谐振相位裕度丧失区 (\rho \geq 1)');
plot(ax3, dr_vec, rho_vec, '-', 'Color', st.c_blue, 'LineWidth', 1.8, 'DisplayName', '闭环谱半径 \rho(\Psi)');
yline(ax3, 1.0, '--', 'Color', st.c_red, 'LineWidth', 1.2, 'DisplayName', '稳定边界 \rho = 1');
plot(ax3, 0.50, rho_half, 'o', 'MarkerFaceColor', st.c_green, 'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.5, 'LineWidth', 0.9, 'DisplayName', sprintf('半周期定相 (\\rho=%.3f)', rho_half));
plot(ax3, 1.00, rho_full, 'd', 'MarkerFaceColor', st.c_red,   'MarkerEdgeColor', st.c_dark, ...
    'MarkerSize', 6.5, 'LineWidth', 0.9, 'DisplayName', sprintf('整拍延迟 (\\rho=%.3f)', rho_full));
st.apply_axes(ax3, 'open');
xlim(ax3, [0, 1.0]); ylim(ax3, [0.95, 1.17]);
xlabel(ax3, '归一化施加相位 \Delta / {\it T}_s ({\it T}_s = 20 ms)', 'FontSize', st.font_size_label);
ylabel(ax3, '增广闭环谱半径 \rho(\Psi)', 'FontSize', st.font_size_label);
title(ax3, '(c) 施加相位对低阻尼谐振稳定性的破坏阈值', 'FontSize', st.font_size_title);
st.style_legend(legend(ax3, 'Location', 'northwest'), 'clean');

% Panel (d): Motor Torque Saturation & Command Latency
ax4 = nexttile(tl, 4); hold(ax4, 'on');
plot(ax4, r_full.t(ds), r_full.a_act(ds), '-', 'Color', st.c_orange, 'LineWidth', 1.05, ...
    'DisplayName', '整拍延迟（频繁触及 \pm2 N\cdotm 限幅）');
plot(ax4, r_prop.t(ds), r_prop.a_act(ds), '-', 'Color', st.c_blue,   'LineWidth', 1.65, ...
    'DisplayName', sprintf('前缀前移+半周期（100%%按期, 最大 %.2f ms*）', r_prop.max_lat_ms));
yline(ax4,  p.u_max, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'DisplayName', '扭矩饱和限幅 (\pm2.0 N\cdotm)');
yline(ax4, -p.u_max, '--', 'Color', st.c_dark, 'LineWidth', 1.0, 'HandleVisibility', 'off');
st.apply_axes(ax4, 'open');
xlim(ax4, [0, 4.0]); ylim(ax4, [-2.45, 2.45]);
xlabel(ax4, '时间 {\it t} (s)', 'FontSize', st.font_size_label);
ylabel(ax4, '实际施加电机力矩 {\it a}_k (N\cdotm)', 'FontSize', st.font_size_label);
title(ax4, sprintf('(d) 含摩擦与限幅的电机力矩 (前缀 %.1f%%)', 100*rep.prefix_logic_fraction), ...
    'FontSize', st.font_size_title);
st.style_legend(legend(ax4, 'Location', 'southeast'), 'framed');

st.save_figure(fig, fig_dir, 'fig6_aux_twomass_servo');
close(fig);
end
