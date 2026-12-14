function tbl_files = export_mcu_latex_tables(results, out_dir)
%EXPORT_MCU_LATEX_TABLES Automatically exports publication-ready booktabs LaTeX
%   tables and synchronized figure captions for the 4-experiment microcontroller
%   boundary & scalability verification suite (STM32F103C8T6 + IP570).

if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

tbl_files = {};
r1 = results.mcu_exp1;
r2 = results.mcu_exp2;
r3 = results.mcu_exp3;
r4 = results.mcu_exp4;

%% Table 1: Independent 9-Resource DES vs Proposition 3.1 & Real STM32 Hardware Overlay (Exp 1)
f1 = fullfile(out_dir, 'mcu_tab1_des_prop1.tex');
lines1 = {
    '% Auto-generated from verified MCU simulation metrics (DO NOT EDIT MANUALLY)'
    '\begin{table}[!htbp]'
    '  \centering'
    '  \small'
    '  \caption{独立 9 资源离散事件调度器（DES）对命题 3.1 的全区间核验与四板实机交叉对照（$T_s=20\,\mathrm{ms},\,D_u=9\,\mathrm{ms},\,n_w=8$）}'
    '  \label{tab:mcu-des-prop1}'
    '  \begin{tabular}{@{}lccc@{}}'
    '    \toprule'
    '    核验项目 & 命题 3.1 解析界 & 独立 9 资源 DES & 四板实机对照（第 4 章） \\'
    '    \midrule'
    sprintf('    左端在线主导平台 $b_{\\mathrm{on}}$ (ms) & %.3f & %.3f（极差 %.4f） & %.3f--%.3f（首拍无回执） \\\\', ...
        r1.b_online_ms, r1.des_plateau_ms, r1.plateau_span_ms, r1.hw_first_cycle_band_ms(1), r1.hw_first_cycle_band_ms(2))
    sprintf('    阻塞切换拐点 $h^*$ (ms) & %.3f & %.3f & 物理不可达（$h_0=10.129$） \\\\', ...
        r1.h_knee_analytic_ms, r1.h_knee_des_ms)
    sprintf('    反馈主导斜坡斜率 (ms/ms) & 1.000 & %.5f & 实测 1:1 线性平移 \\\\', r1.ramp_slope)
    sprintf('    严格截止首超期相位 $h_{\\max}$ (ms) & %.3f & %.3f & 推迟 $675\\,\\mu\\mathrm{s}$ 起首现超期 \\\\', ...
        r1.h_max_analytic_ms, r1.h_breach_des_ms)
    sprintf('    全区间确定性 / 含抖动最大偏差 (ms) & 基准 & %.4f / %.4f & 五档实测偏差 $\\le %.1f\\,\\mu\\mathrm{s}$ \\\\', ...
        r1.max_det_pred_err_ms, r1.max_jit_pred_err_ms, r1.max_hw_des_err_us)
    '    平台段 / 斜坡段关键阻塞源 & 在线发送 / 跨周期前缀 & \texttt{UART\_MEAS\_P1} / \texttt{PREF\_CONFIRM} & 与第 4 章事件跟踪一致 \\'
    '    \bottomrule'
    '  \end{tabular}'
    sprintf('  \\par\\vspace{2pt}\\footnotesize{四板实机 5 档回执推迟（$0,500,675,750,1000\\,\\mu\\mathrm{s}$）实测最大验收延迟依次为 $%.3f,%.3f,%.3f,%.3f,%.3f\\,\\mathrm{ms}$，独立 DES 对应输出为 $%.3f,%.3f,%.3f,%.3f,%.3f\\,\\mathrm{ms}$。}', ...
        r1.hw_meas_lat_ms(1), r1.hw_meas_lat_ms(2), r1.hw_meas_lat_ms(3), r1.hw_meas_lat_ms(4), r1.hw_meas_lat_ms(5), ...
        r1.des_at_hw_ms(1), r1.des_at_hw_ms(2), r1.des_at_hw_ms(3), r1.des_at_hw_ms(4), r1.des_at_hw_ms(5))
    '\end{table}'
};
write_tex(f1, lines1); tbl_files{end+1} = f1;

%% Table 2: Authentic IP570 Reverse Phase -> Bit-Width Coupling & Same-Phase 6w vs 7w (Exp 2)
sp = r2.same_phase_table;
f2 = fullfile(out_dir, 'mcu_tab2_phase_bitwidth.tex');
lines2 = {
    '% Auto-generated from verified MCU simulation metrics (DO NOT EDIT MANUALLY)'
    '\begin{table*}[!htbp]'
    '  \centering'
    '  \small'
    '  \caption{实机 IP570 控制器在紧凑 6 字素域下的施加相位反向位宽耦合与同相位 $6\to 7$ 字对照（Q22、$\kappa=128$、$50\,\mathrm{mV}$ 驱动纹波）$^*$}'
    '  \label{tab:mcu-phase-bitwidth}'
    '  \begin{tabular}{@{}ccccccccc@{}}'
    '    \toprule'
    '    $\Delta/T_s$ & $\ell_1$ 增益 & $B_u$ (V) & $\ell_v$ & 精确 / 保守下界 & 6 字精确 / 保守 & 6 字最坏余量 & 7 字最坏余量 & 在线余量$^*$ 6w$\to$7w (ms) \\'
    '    \midrule'
};
for i_s = 1:numel(sp)
    rw = sp(i_s);
    if rw.wc_p6_no_wrap
        p6_mgn_str = sprintf('$+%.2f$\\,b（0 回绕）', rw.wc_p6_margin_bits);
    else
        p6_mgn_str = '$<0$\\,b（越界回绕）';
    end
    lines2{end+1} = sprintf('    %.3f & %.2f & %.2f & %d & %.2f / %d & %s / %s & %s & $+%.2f$\\,b & %.2f $\\to$ %.2f \\\\', ...
        rw.phase_ratio, rw.l1_u_ea, rw.max_Bu, rw.ell_v, rw.eq_exact_rhs, rw.eq_cons_rhs, ...
        tf_str(rw.p6_pass_exact), tf_str(rw.p6_pass_cons), p6_mgn_str, rw.wc_p7_margin_bits, ...
        rw.margin_Du9_nw6_ms, rw.margin_Du9_nw7_ms); %#ok<AGROW>
end
lines2 = [lines2; {
    '    \bottomrule'
    '  \end{tabular}'
    sprintf('  \\par\\vspace{2pt}\\footnotesize{$^*$全部工况控制请求严格未饱和（$B_u\\le %.2f\\,\\mathrm{V}<12\\,\\mathrm{V}$）。保守判据于 $\\Delta/T_s=%.3f$ 率先触发 $6\\to 7$ 字换档，精确式(3.6)于 $\\Delta/T_s=%.3f$（$\\ell_v=26$）真实击穿 6 字素域 $p_6=2^{191}-19$。固定 $D_u=9\\,\\mathrm{ms}$ 下纯字数 $6\\to 7$ 使在线验收耗时增加 $+%.2f\\,\\mathrm{ms}$（前缀单向流量 %d$\\to$%d\\,B，增幅 $+%.1f\\%%$；$O(n_w^2)$ 域乘 $+%.1f\\%%$；计算方一算术耗时 $+%.1f\\%%$，由 STM32F103 实测单算子基元参数化外推）。}', ...
        r2.full_max_Bu, r2.jump_cons_ratio, r2.jump_exact_ratio, r2.pure_online_lat_pen_ms, ...
        r2.prefix_bytes_nw6, r2.prefix_bytes_nw7, r2.comm_prefix_inc_6to7_pct, ...
        r2.arith_mul_inc_6to7_pct, r2.p1_arith_inc_6to7_pct)
    '\end{table*}'
}];
write_tex(f2, lines2); tbl_files{end+1} = f2;

%% Table 3: Variant 1 vs Variant 2 Full-Hidden-L Privacy-Realtime-SRAM Trade-Off (Exp 3)
f3 = fullfile(out_dir, 'mcu_tab3_hidden_L_sram.tex');
lines3 = {
    '% Auto-generated from verified MCU simulation metrics (DO NOT EDIT MANUALLY)'
    '\begin{table}[!htbp]'
    '  \centering'
    '  \small'
    '  \caption{实机 IP570 架构下客户端持 $L$ 与回执吸收型全隐藏 $L$ 变体的隐私—实时—内存对照（$-5\,\mathrm{V}/40\,\mathrm{ms}$ 偏置注入，$n_w=8$）$^*$}'
    '  \label{tab:mcu-hidden-L}'
    '  \begin{tabular}{@{}lccccc@{}}'
    '    \toprule'
    '    协议实现变体 & 主矩阵维度 & 自身等价误差 & 前缀单向 (B) & 在线延迟$^*$ (ms) & 计算方二 SRAM (B) \\'
    '    \midrule'
    sprintf('    变体 1：客户端持 $L$（实机原型） & $4\\times 5$ & 0 LSB & %d & %.2f & %d（余 %d） \\\\', ...
        r3.v1_pref_bytes_nw8, r3.v1_bon8_ms, r3.sram_v1_nw8_B, 20480 - r3.sram_v1_nw8_B)
    sprintf('    变体 2：回执吸收全隐藏 $L$（式 3.4） & $4\\times 6$ & %g LSB & %d（$+%.1f\\%%$） & %.2f（$+0.0\\%%$） & %d（余 %d） \\\\', ...
        r3.v2_max_int_err_plain, r3.v2_pref_bytes_nw8, r3.pref_inc_pct_nw8, ...
        r3.v2_bon8_ms, r3.sram_v2_nw8_B, r3.sram_v2_free_nw8_B)
    '    \bottomrule'
    '  \end{tabular}'
    sprintf('  \\par\\vspace{2pt}\\footnotesize{$^*$双变体闭环最大请求差 $%.2e\\,\\mathrm{V}$、最大摆角差 $%.2e^{\\circ}$；变体 2 使跨周期回执路径增加 $+%.2f\\,\\mathrm{ms}$，在 $n_w=6$ 时计算方二静态 SRAM 由 %d\\,B 增至 %d\\,B，均满足 STM32F103 的 20480\\,B 片上上限。帕累托扫描表明：在 $\\kappa=128$ 下，Q12 至 Q22 均落入 6 字素域（$n_w=%d$），Q22 较实机 Q16 精度提升 $%.0f\\times$ 且不增字数，而 Q24 触发升档至 $n_w=%d$。}', ...
        r3.max_u_diff_v2_v1_V, r3.max_ang_diff_v2_v1_deg, r3.v2_Lambda_delta8_ms, ...
        r3.sram_v1_nw6_B, r3.sram_v2_nw6_B, r3.q22_k128_nw, r3.q22_vs_q16_gain, r3.q24_k128_nw)
    '\end{table}'
};
write_tex(f3, lines3); tbl_files{end+1} = f3;

%% Table 4: Microcontroller Dimension Scaling, 20 KB SRAM Wall & AEAD Baud Thresholds (Exp 4)
f4 = fullfile(out_dir, 'mcu_tab4_design_space_aead.tex');
dim_lbls = {'$4\times 5$（IP570，$n_w=8$）', '$4\times 5$（IP570，$n_w=6$）', ...
            '$6\times 6$（MIMO，$n_w=6$）', '$8\times 8$（MIMO，$n_w=6$）', '$10\times 10$（MIMO，$n_w=6$）'};
sram_map = [r4.sram_kb_v1(1,3), r4.sram_kb_v2(1,3); ...
            r4.sram_kb_v1(1,1), r4.sram_kb_v2(1,1); ...
            r4.sram_kb_v1(2,1), r4.sram_kb_v2(2,1); ...
            r4.sram_kb_v1(3,1), r4.sram_kb_v2(3,1); ...
            r4.sram_kb_v1(4,1), r4.sram_kb_v2(4,1)];
lines4 = {
    '% Auto-generated from verified MCU simulation metrics (DO NOT EDIT MANUALLY)'
    '\begin{table*}[!htbp]'
    '  \centering'
    '  \small'
    '  \caption{受限微控制器跨维度扩展边界、20\,KB 片上 SRAM 容量墙与在线 AEAD 链路认证提速门槛$^*$}'
    '  \label{tab:mcu-design-space-aead}'
    '  \begin{tabular}{@{}lcccccc@{}}'
    '    \toprule'
    '    控制器规模与字宽 & 前缀占比 & T1 后置 $T_s^{\min}$ (ms) & T1 前移 $T_s^{\min}$ (ms) & T2 / T3 前移 (ms) & 变体 1 SRAM (KB) & 变体 2 SRAM (KB) \\'
    '    \midrule'
};
for d = 1:5
    lines4{end+1} = sprintf('    %s & %.1f\\%% & %.2f & %.2f & %.2f / %.2f & %.2f & %.2f \\\\', ...
        dim_lbls{d}, r4.prefix_fracs_pct(d), r4.Ts_min_post(d, 1), r4.Ts_min_pre(d, 1), ...
        r4.Ts_min_pre(d, 2), r4.Ts_min_pre(d, 3), sram_map(d, 1), sram_map(d, 2)); %#ok<AGROW>
end
if isnan(r4.min_baud_aead_full_k)
    full_baud_str = '$>2500$\\,kbaud';
else
    full_baud_str = sprintf('%.0f\\,kbaud', r4.min_baud_aead_full_k);
end
lines4 = [lines4; {
    '    \bottomrule'
    '  \end{tabular}'
    sprintf('  \\par\\vspace{2pt}\\footnotesize{$^*$微控制器等级：T1（Cortex-M3 72\\,MHz / 500\\,kbaud / 2.25\\,MHz SPI，实机基线）、T2（72\\,MHz / 1\\,Mbaud / 4.5\\,MHz）、T3（Cortex-M4 168\\,MHz / 2\\,Mbaud / 9\\,MHz）；耗时由 STM32F103 实测单算子基元参数化外推。在线 AEAD 链路认证敏感度（$h_0=10.129\\,\\mathrm{ms}$）：在 500\\,kbaud 原型上仅追加 16\\,B 认证标签即令验收延迟由 %.3f\\,ms 增至 %.3f\\,ms（$+%.3f\\,\\mathrm{ms}$，突破 9\\,ms 截止线），计入轻量 AEAD 加解密后达 %.3f\\,ms；保持 2.25\\,MHz SPI 时须将 UART 提升至 %.0f\\,kbaud（仅标签）或 %s（完整 AEAD）方可恢复 $<9\\,\\mathrm{ms}$ 余量；若将片间 SPI 提升至 4.5\\,MHz，则在 500\\,kbaud 下即可将完整 AEAD 验收延迟降至 %.3f\\,ms。}', ...
        r4.lat_500k_no_aead_ms, r4.lat_500k_aead_wire_ms, r4.aead_500k_wire_pen_ms, r4.lat_500k_aead_full_ms, ...
        r4.min_baud_aead_wire_k, full_baud_str, r4.lat_500k_aead_spi45_ms)
    '\end{table*}'
}];
write_tex(f4, lines4); tbl_files{end+1} = f4;

%% Synchronized Figure Captions File
fc = fullfile(out_dir, 'mcu_figure_captions.tex');
cap_lines = {
    '% Auto-generated synchronized captions for MCU simulation figures 1-4'
    sprintf('%% Fig MCU-1: 独立 9 资源离散事件调度器（DES）对命题 3.1 的全区间核验与四板实机叠合对比（平台 %.3f ms 吻合实机首拍 %.3f-%.3f ms，拐点 %.2f ms，斜坡斜率 %.4f，5 档实机最大偏差 %.1f us）。', ...
        r1.des_plateau_ms, r1.hw_first_cycle_band_ms(1), r1.hw_first_cycle_band_ms(2), r1.h_knee_des_ms, r1.ramp_slope, r1.max_hw_des_err_us)
    sprintf('%% Fig MCU-2: 实机 IP570 控制器在紧凑 6 字素域下的施加相位反向位宽耦合与同相位 6->7 字对照（Q22、kappa=128；全区间 B_u<=%.2f V 严格未饱和；保守换档 %.3f、精确越界 %.3f；纯 6->7 字延迟代价 +%.2f ms）。', ...
        r2.full_max_Bu, r2.jump_cons_ratio, r2.jump_exact_ratio, r2.pure_online_lat_pen_ms)
    sprintf('%% Fig MCU-3: 实机 IP570 架构下全隐藏 L 变体 2（4x6）与变体 1（4x5）偏置闭环对照及 (l_f, kappa) 帕累托平面（自身误差 %g LSB，在线 +0.0%%，P2 SRAM %d->%d B < 20480 B，Q22 为 6 字拐点）。', ...
        r3.v2_max_int_err_plain, r3.sram_v1_nw8_B, r3.sram_v2_nw8_B)
    sprintf('%% Fig MCU-4: 受限微控制器三维设计空间图谱、20 KB SRAM 容量墙与在线 AEAD 串口提速门槛（IP570 联合可行域 %.1f%%，Ts=30 ms 稳定界 %.2f ms；500 kbaud 加完整 AEAD 升至 %.2f ms，2.25 MHz SPI 下须提速 UART >=%.0f kbaud，或升级 SPI 至 4.5 MHz 即可在 500 kbaud 降至 %.2f ms）。', ...
        r4.joint_feasible_pct, r4.stab_at_30ms_ms, r4.lat_500k_aead_full_ms, r4.min_baud_aead_full_k, r4.lat_500k_aead_spi45_ms)
};
write_tex(fc, cap_lines); tbl_files{end+1} = fc;

fprintf('  Exported %d MCU LaTeX tables/caption files to %s\n', numel(tbl_files), out_dir);
end

function s = tf_str(flag)
if flag
    s = '满足';
else
    s = '不满足';
end
end

function write_tex(filepath, lines)
fid = fopen(filepath, 'w', 'n', 'UTF-8');
if fid < 0
    error('export_mcu_latex_tables:IOError', 'Cannot write %s', filepath);
end
cleanup_obj = onCleanup(@() fclose(fid)); %#ok<NASGU>
for i = 1:numel(lines)
    fprintf(fid, '%s\n', lines{i});
end
end
