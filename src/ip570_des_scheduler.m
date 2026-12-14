function des = ip570_des_scheduler(cfg, h_release_ms, N_cycles, opts)
%IP570_DES_SCHEDULER Independent 9-resource non-preemptive discrete-event
%   scheduler calibrated directly to the four-board STM32F103C8T6 + IP570
%   hardware prototype (n_x=3, n_m=2, n_u=1, n_w=8, T_s=20 ms, D_u=9 ms).
%
%   NON-CIRCULAR VERIFICATION OF PROPOSITION 3.1:
%   - Does NOT call max(b_i, h + Lambda_fb - T_s).
%   - Dispatches 25 explicit atomic tasks per cycle across 9 exclusive physical
%     resources (4 Cortex-M3 MCUs + 5 serial links):
%       R1: CPU_ACQ      (Acquisition & Drive STM32F103)
%       R2: CPU_PROT     (Protocol Node STM32F103)
%       R3: CPU_P1       (Computing Party 1 STM32F103)
%       R4: CPU_P2       (Computing Party 2 STM32F103)
%       R5: BUS_SPI_ACQ  (2.25 MHz SPI1: Acq/Drive <-> Protocol)
%       R6: BUS_UART_TX  (500 kbaud USART2 TX: Protocol -> P1)
%       R7: BUS_UART_RX  (500 kbaud USART2 RX: P1 -> Protocol)
%       R8: BUS_SPI_P2   (2.25 MHz SPI2: Protocol <-> P2, shared w/ FB & refill)
%       R9: BUS_SPI_PEER (2.25 MHz full-duplex peer SPI1: P1 <-> P2)
%   - Sweeps the receipt release phase h_release_ms directly across [6.5, 11.5] ms,
%     exposing BOTH the physically unreachable left online-dominated plateau
%     (h < h* ~ 8.21 ms, matching hardware first-cycle 6.414-6.446 ms) AND the
%     right feedback-dominated ramp where all 5 real hardware feedback-scan
%     points (Table tab:feedback-results) reside!

if nargin < 4 || isempty(opts), opts = struct(); end
nw            = get_opt(opts, 'nw', cfg.fp.nw_hw);
jitter_amp_ms = get_opt(opts, 'jitter_amp_ms', 0.0);
jitter_seed   = get_opt(opts, 'jitter_seed', 701);
enable_mat_bg = get_opt(opts, 'enable_mat_bg', true);
Ts_ms         = get_opt(opts, 'Ts_ms', cfg.timing.Ts * 1e3);
Du_ms         = get_opt(opts, 'Du_ms', cfg.timing.Du * 1e3);
aead_tag_b    = get_opt(opts, 'aead_tag_bytes', 0);
aead_fix_cyc  = get_opt(opts, 'aead_fixed_cyc', 0.0);
aead_cpb      = get_opt(opts, 'aead_cyc_per_byte', 0.0);
uart_baud     = get_opt(opts, 'uart_baud', cfg.hw.uart_baud);
spi_hz        = get_opt(opts, 'spi_hz', cfg.hw.spi_hz);
f_cpu_hz      = get_opt(opts, 'f_cpu_hz', cfg.hw.f_cpu_hz);

p  = cfg.plant;
hw = cfg.hw;
be = 4 * nw;
nr = p.nr; nx = p.nx; nm = p.nm; nu = p.nu; nd = p.nd;

%% 1. Deterministic Frame Bytes & Wire Transfer Times [ms] (exact match to Ch. 4)
b_acq_raw    = hw.acq_drive_frame_bytes;                       % 64 B
b_meas_u_raw = hw.hdr_std_bytes + nm * be;                     % 75 B
b_perm_2_raw = hw.hdr_fb_bytes;                                % 19 B
b_suff_raw   = hw.hdr_std_bytes + nm * be;                     % 75 B
b_trunc_raw  = hw.hdr_std_bytes + nx * be;                     % 107 B
b_sync_raw   = hw.hdr_std_bytes;                               % 11 B
b_req_u_raw  = hw.hdr_std_bytes + nu * be;                     % 43 B
b_req_2_raw  = hw.hdr_fb_bytes  + nu * be;                     % 51 B
b_fb_sp2_raw = hw.hdr_fb_bytes  + nx * be;                     % 115 B
b_pref_raw   = hw.hdr_std_bytes + (nr * nd + nx) * be;         % 747 B
b_cfm_u_raw  = hw.hdr_confirm_bytes;                           % 19 B
b_mat_f_raw  = hw.hdr_fb_bytes + 80;                           % 99 B x 4

b_acq    = b_acq_raw    + aead_tag_b;
b_meas_u = b_meas_u_raw + aead_tag_b;
b_perm_2 = b_perm_2_raw + aead_tag_b;
b_suff   = b_suff_raw   + aead_tag_b;
b_trunc  = b_trunc_raw  + aead_tag_b;
b_sync   = b_sync_raw   + aead_tag_b;
b_req_u  = b_req_u_raw  + aead_tag_b;
b_req_2  = b_req_2_raw  + aead_tag_b;
b_fb_sp2 = b_fb_sp2_raw + aead_tag_b;
b_pref   = b_pref_raw   + aead_tag_b;
b_cfm_u  = b_cfm_u_raw  + aead_tag_b;
b_mat_f  = b_mat_f_raw  + aead_tag_b;

spi_ms  = @(nb) nb * hw.spi_bits_per_byte  / spi_hz    * 1e3;
uart_ms = @(nb) nb * hw.uart_bits_per_byte / uart_baud * 1e3;

t_acq_spi  = spi_ms(b_acq);    % 0.2276 ms
t_drv_spi  = spi_ms(b_acq);    % 0.2276 ms
t_meas_u   = uart_ms(b_meas_u);% 1.5000 ms
t_perm_sp2 = spi_ms(b_perm_2); % 0.0676 ms (overlapped with UART)
t_peer_suf = spi_ms(b_suff);   % 0.2667 ms
t_peer_tr  = spi_ms(b_trunc);  % 0.3804 ms
t_peer_syn = spi_ms(2 * b_sync); % 0.0782 ms
t_req_u    = uart_ms(b_req_u); % 0.8600 ms
t_req_sp2  = spi_ms(b_req_2);  % 0.1813 ms (overlapped with UART)
t_fb_sp1   = spi_ms(b_acq);    % 0.2276 ms (M -> G receipt SPI1)
t_fb_sp2   = spi_ms(b_fb_sp2); % 0.4089 ms
t_pref_spi = spi_ms(b_pref);   % 2.6560 ms
t_cfm_u    = uart_ms(b_cfm_u); % 0.3800 ms
t_mat_frag = spi_ms(b_mat_f);  % 0.3520 ms per non-preemptive fragment

%% 2. Calibrated Compute, Firmware Software Service & Byte-Linear AEAD Times [ms]
% Calibrated to TWO hardware measurements in Chapter 4:
%   (a) First-cycle online latency (no prior feedback): 6.414 - 6.446 ms (anchor 6.430 ms)
%   (b) Empirical feedback->O_{k+1} aggregate path (Table tab:feedback-results): 18.218 ms
cyc_to_ms = 1e3 / f_cpu_hz;
cpu_scale = 72e6 / f_cpu_hz;
c_mul = hw.cycles_mul_ref8 * (nw / hw.nw_ref)^2;
c_red = hw.cycles_red_ref8 * (nw / hw.nw_ref);

% Byte-linear single-endpoint AEAD crypto time [ms] (0 when both params are 0):
%   One encrypt or one decrypt on a frame of raw length nb bytes (header AD + payload).
if aead_fix_cyc > 0 || aead_cpb > 0
    aead_one = @(nb) (aead_fix_cyc + aead_cpb * nb) * cyc_to_ms;
else
    aead_one = @(nb) 0.0;
end

% Arithmetic times from STM32F103 measured primitives (Table tab:arithmetic)
t_trunc_arith = nx * c_red * cyc_to_ms;                                      % 0.0924 ms @ nw=8
t_p1_suff_ar  = (3 * nr * nm * c_mul + nr * c_red) * cyc_to_ms;              % 1.1453 ms @ nw=8
t_p2_suff_ar  = (2 * nr * nm * c_mul + nr * c_red) * cyc_to_ms;              % 0.8046 ms @ nw=8
t_p1_pref_ar  = (3 * nr * nx * c_mul + nr * c_red) * cyc_to_ms;              % 1.6563 ms @ nw=8
t_p2_pref_ar  = (2 * nr * nx * c_mul + nr * c_red) * cyc_to_ms;              % 1.1453 ms @ nw=8

% Online software framing, polling & interrupt overheads (calibrated so first-cycle = 6.430 ms)
% AEAD crypto placed on exact executing endpoints (serial enc/dec for uni, parallel enc/dec for full-duplex peer SPI):
t_sw_online_base = hw.sw_online_base_ms_72m * cpu_scale;
t_meas_sw     = 0.45 * t_sw_online_base + 2.0 * aead_one(b_acq_raw) + aead_one(b_meas_u_raw);
t_p1_suff_sw  = 0.25 * t_sw_online_base + aead_one(b_meas_u_raw) + 2.0 * aead_one(b_suff_raw);
t_p1_trunc_sw = 0.10 * t_sw_online_base + aead_one(b_trunc_raw) + 2.0 * aead_one(b_sync_raw) + aead_one(b_req_u_raw);
t_recon_sw    = 0.20 * t_sw_online_base + aead_one(b_req_u_raw) + 2.0 * aead_one(b_acq_raw);

t_p1_suff  = t_p1_suff_ar  + t_p1_suff_sw;
t_p1_trunc = t_trunc_arith + t_p1_trunc_sw;
t_p2_suff  = t_p2_suff_ar  + 0.15 * t_sw_online_base + aead_one(b_perm_2_raw) + 2.0 * aead_one(b_suff_raw) + aead_one(b_trunc_raw);
t_p2_trunc = t_trunc_arith + 0.05 * t_sw_online_base + 2.0 * aead_one(b_sync_raw) + aead_one(b_req_2_raw);

% Cross-cycle feedback + prefix preparation overhead calibrated to hardware Lambda_fb = 18.218 ms
t_fb_sw      = hw.sw_fb_ms_72m   * cpu_scale + 2.0 * aead_one(b_acq_raw) + aead_one(b_fb_sp2_raw);
t_pref_sw    = hw.sw_pref_ms_72m * cpu_scale + aead_one(b_fb_sp2_raw) + aead_one(b_pref_raw); % P2 dec(fb) + parallel enc(pref)
t_p1_pref    = t_p1_pref_ar + aead_one(b_pref_raw) + 2.0 * aead_one(b_cfm_u_raw);             % parallel dec(pref) + enc/dec(confirm)
t_p2_pref    = t_p2_pref_ar + aead_one(b_pref_raw);                                           % parallel dec(pref)

%% 3. Build Per-Cycle Task Graph (NO Closed-Form Envelope Formulas!)
res_names = {'CPU_ACQ', 'CPU_PROT', 'CPU_P1', 'CPU_P2', ...
             'BUS_SPI_ACQ', 'BUS_UART_TX', 'BUS_UART_RX', 'BUS_SPI_P2', 'BUS_SPI_PEER'};

rng_st = mod(abs(jitter_seed) * 1664525 + 1013904223, 2147483647);

max_tasks = N_cycles * 27;
t_name  = cell(max_tasks, 1);
t_cyc   = zeros(max_tasks, 1);
t_prio  = zeros(max_tasks, 1); % 1=online, 2=feedback, 3=prefix, 4=bg material
t_dur   = zeros(max_tasks, 1);
t_rel   = -inf(max_tasks, 1);
t_preds = cell(max_tasks, 1);
t_res   = cell(max_tasks, 1);
n_tasks = 0;

    function id = add_task(name, cyc, prio, dur, rel, preds, res_vec)
        n_tasks = n_tasks + 1;
        id = n_tasks;
        t_name{id}  = name;
        t_cyc(id)   = cyc;
        t_prio(id)  = prio;
        t_dur(id)   = dur;
        t_rel(id)   = rel;
        t_preds{id} = preds;
        t_res{id}   = res_vec;
    end

id_drv      = zeros(N_cycles, 1);
id_pref_cfm = zeros(N_cycles, 1);
id_pref_p1  = zeros(N_cycles, 1);
id_pref_p2  = zeros(N_cycles, 1);

for k = 0:(N_cycles - 1)
    s_k = k * Ts_ms;
    rng_st = mod(rng_st * 1103515245 + 12345, 2147483647);
    jit_k = jitter_amp_ms * ((rng_st / 2147483647.0) * 2.0 - 1.0);

    % --- Online critical path for cycle k (released at s_k) ---
    i_acq = add_task('ACQ_READ_SPI',   k, 1, t_acq_spi, s_k, [], [1, 5]);
    i_mpr = add_task('PROT_MEAS_PREP', k, 1, t_meas_sw, -inf, i_acq, 2);

    % Per Chapter 4 Sec. 4.2.1 firmware state machine:
    % For k >= 1, protocol node waits for next-cycle prefix confirm before sending UART meas frame
    if k == 0
        u_preds = i_mpr;
        p1_extra = [];
        p2_extra = [];
    else
        u_preds = [i_mpr, id_pref_cfm(k)];
        p1_extra = id_pref_p1(k);
        p2_extra = id_pref_p2(k);
    end

    i_um1  = add_task('UART_MEAS_P1',   k, 1, t_meas_u,   -inf, u_preds, 6);
    i_sm2  = add_task('SPI_PERM_P2',    k, 1, t_perm_sp2, -inf, u_preds, 8);
    i_psf  = add_task('PEER_SUFF_SPI',  k, 1, t_peer_suf, -inf, [i_um1, i_sm2], 9);
    i_p1s  = add_task('P1_SUFF_COMP',   k, 1, max(0.05, t_p1_suff + jit_k), -inf, [i_psf, p1_extra], 3);
    i_p2s  = add_task('P2_SUFF_COMP',   k, 1, t_p2_suff,  -inf, [i_psf, p2_extra], 4);
    i_ptr  = add_task('PEER_TRUNC_SPI', k, 1, t_peer_tr,  -inf, i_p2s, 9);
    i_p1tr = add_task('P1_TRUNC_COMP',  k, 1, t_p1_trunc, -inf, [i_p1s, i_ptr], 3);
    i_p2tr = add_task('P2_TRUNC_COMP',  k, 1, t_p2_trunc, -inf, i_p2s, 4);
    i_psy  = add_task('PEER_SYNC_SPI',  k, 1, t_peer_syn, -inf, [i_p1tr, i_p2tr], 9);
    i_ur1  = add_task('UART_REQ_P1',    k, 1, t_req_u,    -inf, i_psy, 7);
    i_sr2  = add_task('SPI_REQ_P2',     k, 1, t_req_sp2,  -inf, i_psy, 8);
    i_rec  = add_task('PROT_RECON_U',   k, 1, t_recon_sw, -inf, [i_ur1, i_sr2], 2);
    i_drv  = add_task('DRV_WRITE_SPI',  k, 1, t_drv_spi,  -inf, i_rec, [1, 5]);
    id_drv(k+1) = i_drv;

    % --- Cross-cycle feedback & next-cycle prefix (released at s_k + h_release_ms) ---
    if k < N_cycles - 1
        h_k = s_k + h_release_ms;
        i_fb1  = add_task('FB_ACQ_SPI1',       k,   2, t_fb_sp1,   h_k,  i_drv, [1, 5]);
        i_fbsw = add_task('FB_PROT_COMPUTE',   k,   2, t_fb_sw,    -inf, [i_fb1, i_rec], 2);
        i_fb2  = add_task('FB_SPI_P2',         k,   2, t_fb_sp2,   -inf, i_fbsw, 8);
        i_ppr  = add_task('PREF_PREP',         k+1, 3, t_pref_sw,  -inf, [i_fb2, i_p1tr, i_p2tr], [3, 4]);
        i_pspi = add_task('PREF_PEER_SPI',     k+1, 3, t_pref_spi, -inf, i_ppr, 9);
        i_pp1  = add_task('PREF_ARITH_P1',     k+1, 3, t_p1_pref,    -inf, i_pspi, 3);
        i_pp2  = add_task('PREF_ARITH_P2',     k+1, 3, t_p2_pref,    -inf, i_pspi, 4);
        i_pcfm = add_task('PREF_CONFIRM_UART', k+1, 3, t_cfm_u,    -inf, [i_pp1, i_pp2], 7);
        id_pref_p1(k+1)  = i_pp1;
        id_pref_p2(k+1)  = i_pp2;
        id_pref_cfm(k+1) = i_pcfm;

        % Low-priority non-preemptive 4-fragment background material refill on SPI2
        if enable_mat_bg
            prev_m = i_fb2;
            for f_i = 1:4
                prev_m = add_task(sprintf('MAT_REFILL_F%d', f_i), k, 4, t_mat_frag, -inf, prev_m, 8);
            end
        end
    end
end

t_name  = t_name(1:n_tasks);
t_cyc   = t_cyc(1:n_tasks);
t_prio  = t_prio(1:n_tasks);
t_dur   = t_dur(1:n_tasks);
t_rel   = t_rel(1:n_tasks);
t_preds = t_preds(1:n_tasks);
t_res   = t_res(1:n_tasks);

%% 4. Event-Driven Non-Preemptive Priority Dispatcher
start_ms     = NaN(n_tasks, 1);
end_ms       = NaN(n_tasks, 1);
cause_type   = cell(n_tasks, 1);
cause_id     = zeros(n_tasks, 1);
cause_res_id = zeros(n_tasks, 1);

res_free      = zeros(1, 9);
res_last_task = zeros(1, 9);

indeg = zeros(n_tasks, 1);
succs = cell(n_tasks, 1);
for i = 1:n_tasks
    ps = t_preds{i};
    indeg(i) = numel(ps);
    for q = 1:numel(ps)
        succs{ps(q)}(end+1) = i;
    end
end
ready = find(indeg == 0);

for step_cnt = 1:n_tasks
    n_r = numel(ready);
    est = zeros(n_r, 1);
    pri = zeros(n_r, 1);
    for idx_r = 1:n_r
        v = ready(idx_r);
        t_dep = t_rel(v);
        ps = t_preds{v};
        if ~isempty(ps)
            t_dep = max(t_dep, max(end_ms(ps)));
        end
        est(idx_r) = max(t_dep, max(res_free(t_res{v})));
        pri(idx_r) = t_prio(v);
    end

    min_est = min(est);
    cands   = find(est <= min_est + 1e-12);
    [~, best_sub] = min(pri(cands));
    pick_idx = cands(best_sub);
    v = ready(pick_idx);
    ready(pick_idx) = [];

    t_s = t_rel(v);
    c_type = 'EXT'; c_id = 0; c_res = 0;
    ps = t_preds{v};
    for q = 1:numel(ps)
        u = ps(q);
        if end_ms(u) > t_s + 1e-12
            t_s = end_ms(u); c_type = 'PRED'; c_id = u; c_res = 0;
        end
    end
    rv = t_res{v};
    for q = 1:numel(rv)
        r_i = rv(q);
        if res_free(r_i) > t_s + 1e-12
            t_s = res_free(r_i); c_type = 'RES'; c_id = res_last_task(r_i); c_res = r_i;
        end
    end

    start_ms(v)     = t_s;
    end_ms(v)       = t_s + t_dur(v);
    cause_type{v}   = c_type;
    cause_id(v)     = c_id;
    cause_res_id(v) = c_res;

    for q = 1:numel(rv)
        res_free(rv(q))      = end_ms(v);
        res_last_task(rv(q)) = v;
    end

    sc_v = succs{v};
    for q = 1:numel(sc_v)
        w = sc_v(q);
        indeg(w) = indeg(w) - 1;
        if indeg(w) == 0
            ready(end+1) = w; %#ok<AGROW>
        end
    end
end

%% 5. Extract Per-Cycle Command Acceptance Latency & Critical Blocker Attribution
t_Ok_ms     = end_ms(id_drv);
s_k_ms      = (0:N_cycles-1)' * Ts_ms;
lat_ms      = t_Ok_ms - s_k_ms;
ontime_mask = (lat_ms < Du_ms);

blocking_tasks = cell(N_cycles, 1);
blocking_res   = cell(N_cycles, 1);
root_trigger   = cell(N_cycles, 1);

for k = 1:N_cycles
    cur = id_drv(k);
    blk_task = 'UART_MEAS_P1';
    blk_res  = 'BUS_UART_TX';
    while true
        ct  = cause_type{cur};
        cid = cause_id(cur);
        if strcmp(ct, 'EXT')
            if strcmp(t_name{cur}, 'FB_ACQ_SPI1')
                root_trigger{k} = 'H_prev (Feedback)';
            else
                root_trigger{k} = 's_k (Sampling)';
            end
            break;
        elseif strcmp(ct, 'RES')
            blk_task = sprintf('%s@%s', t_name{cid}, res_names{cause_res_id(cur)});
            blk_res  = res_names{cause_res_id(cur)};
            cur = cid;
        else
            if strcmp(t_name{cur}, 'UART_MEAS_P1') && strcmp(t_name{cid}, 'PREF_CONFIRM_UART')
                blk_task = 'PREF_CONFIRM_UART@BUS_UART_RX';
                blk_res  = 'BUS_UART_RX';
            end
            cur = cid;
        end
    end
    blocking_tasks{k} = blk_task;
    blocking_res{k}   = blk_res;
end

if N_cycles >= 2
    sub_lat = lat_ms(2:end);
    [max_lat_sub, idx_worst] = max(sub_lat);
    worst_k = idx_worst + 1;
else
    max_lat_sub = lat_ms(1);
    worst_k = 1;
end

% Independent analytical DAG path lengths (for cross-check reporting only, NOT used in dispatcher)
t_online_stage_after_meas = t_peer_suf + max(t_p1_suff, t_p2_suff + t_peer_tr) + ...
    t_p1_trunc + t_peer_syn + t_req_u + t_recon_sw + t_drv_spi;
b_online_analytic = t_acq_spi + t_meas_sw + t_meas_u + t_online_stage_after_meas;
Lambda_fb_analytic = t_fb_sp1 + t_fb_sw + t_fb_sp2 + t_pref_sw + t_pref_spi + ...
    max(t_p1_pref, t_p2_pref) + t_cfm_u + t_meas_u + t_online_stage_after_meas;
is_q_div = (Lambda_fb_analytic >= Ts_ms);

des = struct();
des.h_release_ms        = h_release_ms;
des.N_cycles            = N_cycles;
des.lat_ms              = lat_ms;
des.ontime_mask         = ontime_mask;
des.ontime_rate         = mean(ontime_mask);
if N_cycles >= 2
    des.ontime_rate_subseq = mean(ontime_mask(2:end));
else
    des.ontime_rate_subseq = des.ontime_rate;
end
des.first_lat_ms        = lat_ms(1);
des.max_lat_ms          = max(lat_ms);
des.max_lat_subseq_ms   = max_lat_sub;
des.is_queue_divergent  = is_q_div;
if is_q_div
    des.steady_lat_ms = NaN;
else
    des.steady_lat_ms = max_lat_sub;
end
des.aead_pref_cpu_ms    = 2.0 * aead_one(b_pref_raw); % 747 B full-duplex enc+dec critical-path cost
des.worst_blocking_task = blocking_tasks{worst_k};
des.worst_blocking_res  = blocking_res{worst_k};
des.worst_root_trigger  = root_trigger{worst_k};
des.prop1_b_online_ms   = b_online_analytic;
des.prop1_Lambda_fb_ms  = Lambda_fb_analytic;
des.prop1_knee_h_ms     = Ts_ms + b_online_analytic - Lambda_fb_analytic;
des.prop1_max_h_ms      = Ts_ms + Du_ms - Lambda_fb_analytic;
if is_q_div
    des.prop1_pred_ms = NaN;
else
    des.prop1_pred_ms = max(b_online_analytic, h_release_ms + Lambda_fb_analytic - Ts_ms);
end
des.n_tasks_executed    = n_tasks;
end

function v = get_opt(s, f, default_v)
if isfield(s, f)
    v = s.(f);
else
    v = default_v;
end
end
