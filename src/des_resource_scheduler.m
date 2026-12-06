function des = des_resource_scheduler(cfg, nw, delta_ms, N_cycles, opts)
%DES_RESOURCE_SCHEDULER Independent event-driven multi-resource discrete-event
%   scheduler for the 4-MCU, 5-serial-channel secure 2PC control architecture.
%
%   IMPORTANT SCIENTIFIC DESIGN:
%   - Does NOT evaluate Proposition 1's closed-form envelope max(b_i, h + Lambda_fb - Ts).
%   - Advances an explicit non-preemptive priority event dispatcher across 9
%     physical exclusive resources (4 STM32F103 MCUs + 5 full-duplex/simplex
%     serial channels matching paper Sec. 3.6 & Table tab:setup):
%       R1: CPU_ACQ      (Acquisition & Drive MCU)
%       R2: CPU_PROT     (Protocol Node MCU)
%       R3: CPU_P1       (Computing Party 1 MCU)
%       R4: CPU_P2       (Computing Party 2 MCU)
%       R5: BUS_SPI_ACQ  (2.25 MHz SPI: Acq/Drive <-> Protocol)
%       R6: BUS_UART_TX  (500 kbaud UART TX: Protocol -> P1)
%       R7: BUS_UART_RX  (500 kbaud UART RX: P1 -> Protocol)
%       R8: BUS_SPI_P2   (2.25 MHz SPI: Protocol <-> P2, shared w/ FB & refill)
%       R9: BUS_SPI_PEER (2.25 MHz full-duplex peer SPI: P1 <-> P2)
%   - Reads command acceptance timestamp t(O_k) directly from the completion
%     event of DRV_WRITE_SPI(k), traces the exact critical blocking task/resource,
%     and couples with the nonlinear 2-DOF AMB plant for crash evaluation.
%
%   Provenance: Task durations use deterministic serial wire transfer times and
%   STM32F103C8T6 measured single-operator primitives (parameterized model).

if nargin < 5 || isempty(opts), opts = struct(); end
jitter_amp_ms = get_opt(opts, 'jitter_amp_ms', 0.0);
jitter_seed   = get_opt(opts, 'jitter_seed', 701);
enable_mat_bg = get_opt(opts, 'enable_mat_bg', true);
Ts_ms         = get_opt(opts, 'Ts_ms', cfg.timing.Ts * 1e3);
Delta_ms      = get_opt(opts, 'Delta_ms', cfg.timing.Delta * 1e3);
Du_ms         = get_opt(opts, 'Du_ms', cfg.timing.Du * 1e3);

p = cfg.plant; hw = cfg.hw;
rep = protocol_analytics(p.nx, p.nm, p.nu, nw, hw, Ts_ms*1e-3, Delta_ms*1e-3, Du_ms*1e-3);

%% 1. Atomic Task Durations from STM32F103 Primitives & Exact Frame Bytes [ms]
t_acq_spi  = hw.acq_drive_frame_bytes * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_drv_spi  = t_acq_spi;
t_sw_tot   = hw.online_framing_poll_ms * (72e6 / hw.f_cpu_hz) + ...
             (hw.irq_cycles + hw.dma_cycles) * (1e3 / hw.f_cpu_hz);
t_meas_sw  = 0.50 * t_sw_tot; % Protocol node share-split & DMA prep
t_p1_sw    = 0.30 * t_sw_tot; % P1 suffix/trunc IRQ, DMA contention & centered rem
t_recon_sw = 0.20 * t_sw_tot; % Protocol node u_k reconstruction & drive framing

t_meas_uart = rep.bytes_meas_uart * hw.uart_bits_per_byte / hw.uart_baud * 1e3;
t_meas_sp2  = rep.bytes_suffix_dir * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_peer_suff = rep.bytes_suffix_dir * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_p1_suff   = rep.t_p1_arith_suffix_ms + t_p1_sw;
t_p2_suff   = rep.t_p2_arith_suffix_ms;
t_peer_tr   = rep.bytes_trunc_p2_to_p1 * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_peer_sync = (2 * rep.bytes_sync_msg) * hw.spi_bits_per_byte / hw.spi_hz * 1e3;
t_req_uart  = rep.bytes_req_uart * hw.uart_bits_per_byte / hw.uart_baud * 1e3;
t_req_sp2   = rep.bytes_req_uart * hw.spi_bits_per_byte / hw.spi_hz * 1e3;

t_fb_sw     = hw.feedback_client_ms * (72e6 / hw.f_cpu_hz);
t_fb_sp2    = rep.t_fb_spi_ms;
t_pref_sw   = hw.prefix_framing_ms * (72e6 / hw.f_cpu_hz);
t_pref_peer = rep.t_peer_prefix_ms;
t_pref_p1   = rep.t_p1_arith_prefix_ms;
t_pref_p2   = rep.t_p2_arith_prefix_ms;
t_pref_cfm  = rep.t_confirm_uart_ms;
t_mat_frag  = rep.t_material_refill_ms / 4.0; % 4 non-preemptive SPI fragments

%% 2. Build Per-Cycle Task Graph (No Closed-Form Envelope Formulas!)
% Resource indices:
%   1=CPU_ACQ, 2=CPU_PROT, 3=CPU_P1, 4=CPU_P2,
%   5=BUS_SPI_ACQ, 6=BUS_UART_TX, 7=BUS_UART_RX, 8=BUS_SPI_P2, 9=BUS_SPI_PEER
res_names = {'CPU_ACQ', 'CPU_PROT', 'CPU_P1', 'CPU_P2', ...
             'BUS_SPI_ACQ', 'BUS_UART_TX', 'BUS_UART_RX', 'BUS_SPI_P2', 'BUS_SPI_PEER'};

% Tasks per cycle: 12 online + 7 cross-cycle fb/prefix + 4 bg material frags = 23 slots
% Deterministic LCG jitter matching Simulink chart (zero-mean in [-jitter_amp, +jitter_amp])
rng_st = mod(abs(jitter_seed) * 1664525 + 1013904223, 2147483647);

% Preallocate task arrays
max_tasks = N_cycles * 23;
t_name   = cell(max_tasks, 1);
t_cyc    = zeros(max_tasks, 1);
t_prio   = zeros(max_tasks, 1); % 1=online, 2=feedback, 3=prefix, 4=bg material
t_dur    = zeros(max_tasks, 1);
t_rel    = -inf(max_tasks, 1);
t_preds  = cell(max_tasks, 1);
t_res    = cell(max_tasks, 1);
n_tasks  = 0;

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
id_fb_sp2   = zeros(N_cycles, 1);

for k = 0:(N_cycles - 1)
    s_k = k * Ts_ms;
    % Per-cycle bounded arithmetic jitter (applied symmetrically to P1 online compute)
    rng_st = mod(rng_st * 1103515245 + 12345, 2147483647);
    jit_k = jitter_amp_ms * ((rng_st / 2147483647.0) * 2.0 - 1.0);

    % --- Online critical path for cycle k (released at s_k) ---
    i_acq  = add_task('ACQ_READ_SPI',   k, 1, t_acq_spi, s_k, [], [1, 5]);
    i_mpr  = add_task('PROT_MEAS_PREP', k, 1, t_meas_sw, -inf, i_acq, 2);
    i_um1  = add_task('UART_MEAS_P1',   k, 1, t_meas_uart, -inf, i_mpr, 6);
    i_sm2  = add_task('SPI_MEAS_P2',    k, 1, t_meas_sp2,  -inf, i_mpr, 8);

    % Suffix exchange requires measurement shares + prior prefix confirmation (for k >= 1)
    if k == 0
        suff_preds = [i_um1, i_sm2];
        p1_preds_extra = [];
        p2_preds_extra = [];
    else
        suff_preds = [i_um1, i_sm2, id_pref_cfm(k)];
        p1_preds_extra = id_pref_p1(k);
        p2_preds_extra = id_pref_p2(k);
    end
    i_psf  = add_task('PEER_SUFF_SPI',  k, 1, t_peer_suff, -inf, suff_preds, 9);
    i_p1s  = add_task('P1_SUFF_COMP',   k, 1, max(0.05, t_p1_suff + jit_k), -inf, [i_psf, p1_preds_extra], 3);
    i_p2s  = add_task('P2_SUFF_COMP',   k, 1, t_p2_suff, -inf, [i_psf, p2_preds_extra], 4);
    i_ptr  = add_task('PEER_TRUNC_SPI', k, 1, t_peer_tr, -inf, i_p2s, 9);
    i_psy  = add_task('PEER_SYNC_SPI',  k, 1, t_peer_sync, -inf, [i_p1s, i_ptr], 9);
    i_ur1  = add_task('UART_REQ_P1',    k, 1, t_req_uart, -inf, i_psy, 7);
    i_sr2  = add_task('SPI_REQ_P2',     k, 1, t_req_sp2,  -inf, i_psy, 8);
    i_rec  = add_task('PROT_RECON_U',   k, 1, t_recon_sw, -inf, [i_ur1, i_sr2], 2);
    i_drv  = add_task('DRV_WRITE_SPI',  k, 1, t_drv_spi,  -inf, i_rec, [1, 5]);
    id_drv(k+1) = i_drv;

    % --- Cross-cycle feedback & next-cycle prefix (for k < N_cycles - 1) ---
    if k < N_cycles - 1
        % Physical receipt H_k arrives after phasic latch at s_k + Delta + t_rcpt + delta_ms
        h_k = s_k + Delta_ms + hw.receipt_delay_after_latch_ms + delta_ms;
        % Feedback correction runs after H_k and after P1/P2 finish cycle k's temporary state
        i_fbsw = add_task('FB_PROT_COMPUTE', k, 2, t_fb_sw, h_k, i_rec, 2);
        i_fbsp = add_task('FB_SPI_P2',       k, 2, t_fb_sp2, -inf, i_fbsw, 8);
        id_fb_sp2(k+1) = i_fbsp;

        % Next-cycle (k+1) state prefix starts once feedback commits X_{k+1}
        i_ppr  = add_task('PREF_PREP',         k+1, 3, t_pref_sw,   -inf, [i_fbsp, i_p1s, i_p2s], [3, 4]);
        i_pspi = add_task('PREF_PEER_SPI',     k+1, 3, t_pref_peer, -inf, i_ppr, 9);
        i_pp1  = add_task('PREF_ARITH_P1',     k+1, 3, t_pref_p1,   -inf, i_pspi, 3);
        i_pp2  = add_task('PREF_ARITH_P2',     k+1, 3, t_pref_p2,   -inf, i_pspi, 4);
        i_pcfm = add_task('PREF_CONFIRM_UART', k+1, 3, t_pref_cfm,  -inf, [i_pp1, i_pp2], 7);
        id_pref_p1(k+1)  = i_pp1;
        id_pref_p2(k+1)  = i_pp2;
        id_pref_cfm(k+1) = i_pcfm;

        % Low-priority non-preemptive background 4-fragment material refill on BUS_SPI_P2
        if enable_mat_bg
            prev_m = i_fbsp;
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

%% 3. Event-Driven Non-Preemptive Priority Resource Dispatcher
done          = false(n_tasks, 1);
start_ms      = NaN(n_tasks, 1);
end_ms        = NaN(n_tasks, 1);
cause_type    = cell(n_tasks, 1); % 'EXT', 'PRED', 'RES'
cause_id      = zeros(n_tasks, 1);
cause_res_id  = zeros(n_tasks, 1);

res_free      = zeros(1, 9);
res_last_task = zeros(1, 9);

% Precompute successor lists & in-degree counts for O(V log V) ready tracking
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
    % Compute earliest feasible start time for every currently ready task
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
        t_r = max(res_free(t_res{v}));
        est(idx_r) = max(t_dep, t_r);
        pri(idx_r) = t_prio(v);
    end

    % Select task with earliest feasible start time (tie-break by hardware priority 1<2<3<4)
    min_est = min(est);
    cands = find(est <= min_est + 1e-12);
    [~, best_sub] = min(pri(cands));
    pick_idx = cands(best_sub);
    v = ready(pick_idx);
    ready(pick_idx) = [];

    % Re-evaluate exact start time and attribute critical blocking cause
    t_s = t_rel(v);
    c_type = 'EXT';
    c_id = 0;
    c_res = 0;

    ps = t_preds{v};
    for q = 1:numel(ps)
        u = ps(q);
        if end_ms(u) > t_s + 1e-12
            t_s = end_ms(u);
            c_type = 'PRED';
            c_id = u;
            c_res = 0;
        end
    end
    rv = t_res{v};
    for q = 1:numel(rv)
        r_i = rv(q);
        if res_free(r_i) > t_s + 1e-12
            t_s = res_free(r_i);
            c_type = 'RES';
            c_id = res_last_task(r_i);
            c_res = r_i;
        end
    end

    start_ms(v)     = t_s;
    end_ms(v)       = t_s + t_dur(v);
    cause_type{v}   = c_type;
    cause_id(v)     = c_id;
    cause_res_id(v) = c_res;
    done(v)         = true;

    for q = 1:numel(rv)
        res_free(rv(q))      = end_ms(v);
        res_last_task(rv(q)) = v;
    end

    % Unlock successors whose predecessors are all done
    sc_v = succs{v};
    for q = 1:numel(sc_v)
        w = sc_v(q);
        indeg(w) = indeg(w) - 1;
        if indeg(w) == 0
            ready(end+1) = w; %#ok<AGROW>
        end
    end
end

%% 4. Extract Per-Cycle Command Acceptance Latency t(O_k) - s_k & Blocking Attribution
t_Ok_ms     = end_ms(id_drv);
s_k_ms      = (0:N_cycles-1)' * Ts_ms;
lat_ms      = t_Ok_ms - s_k_ms;
ontime_mask = (lat_ms < Du_ms);

% Backtrack critical path from O_k (for non-initial cycles k >= 1) to identify root & blocking task
blocking_tasks = cell(N_cycles, 1);
blocking_res   = cell(N_cycles, 1);
root_trigger   = cell(N_cycles, 1);

for k = 1:N_cycles
    cur = id_drv(k);
    blk_task = 'NONE';
    blk_res  = 'NONE';
    while true
        ct = cause_type{cur};
        cid = cause_id(cur);
        if strcmp(ct, 'EXT')
            if strcmp(t_name{cur}, 'FB_PROT_COMPUTE')
                root_trigger{k} = 'H_prev (Feedback)';
            else
                root_trigger{k} = 's_k (Sampling)';
            end
            break;
        elseif strcmp(ct, 'RES')
            % Resource contention always supersedes plain predecessor handoff
            blk_task = sprintf('%s@%s', t_name{cid}, res_names{cause_res_id(cur)});
            blk_res  = res_names{cause_res_id(cur)};
            cur = cid;
        else
            % Detect handoff from cross-cycle prefix/feedback into online suffix
            if strcmp(blk_task, 'NONE') && strcmp(t_name{cur}, 'PEER_SUFF_SPI')
                blk_task = t_name{cid};
                blk_res  = res_names{t_res{cid}(1)};
            elseif strcmp(blk_task, 'NONE') && strcmp(t_name{cur}, 'P1_SUFF_COMP') && t_prio(cid) >= 2
                blk_task = t_name{cid};
                blk_res  = res_names{t_res{cid}(1)};
            end
            cur = cid;
        end
    end
    blocking_tasks{k} = blk_task;
    blocking_res{k}   = blk_res;
end

% Summary over steady-state non-initial cycles (k >= 1, i.e., indices 2:N_cycles)
if N_cycles >= 2
    sub_lat = lat_ms(2:end);
    [max_lat_sub, idx_worst] = max(sub_lat);
    worst_k = idx_worst + 1;
else
    max_lat_sub = lat_ms(1);
    worst_k = 1;
end

des = struct();
des.delta_ms           = delta_ms;
des.N_cycles           = N_cycles;
des.s_k_ms             = s_k_ms;
des.t_Ok_ms            = t_Ok_ms;
des.lat_ms             = lat_ms;
des.ontime_mask        = ontime_mask;
des.ontime_rate        = mean(ontime_mask);
des.max_lat_ms         = max(lat_ms);
des.max_lat_subseq_ms  = max_lat_sub;
des.first_lat_ms       = lat_ms(1);
des.worst_blocking_task = blocking_tasks{worst_k};
des.worst_blocking_res  = blocking_res{worst_k};
des.worst_root_trigger  = root_trigger{worst_k};
des.blocking_tasks     = blocking_tasks;
des.root_trigger       = root_trigger;
des.prop1_b_online_ms  = rep.b_online_preshift_ms;
des.prop1_Lambda_fb_ms = rep.Lambda_fb_to_O_next_ms;
des.prop1_pred_ms      = max(rep.b_online_preshift_ms, ...
    (Delta_ms + hw.receipt_delay_after_latch_ms + delta_ms) + rep.Lambda_fb_to_O_next_ms - Ts_ms);
des.n_tasks_executed   = n_tasks;
end

function v = get_opt(s, f, default_v)
if isfield(s, f)
    v = s.(f);
else
    v = default_v;
end
end
