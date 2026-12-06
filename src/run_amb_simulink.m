function sim_res = run_amb_simulink(cfg, rep, opts)
%RUN_AMB_SIMULINK Executes the compiled Simulink + Stateflow closed-loop model
%   (amb_secure_2pc_closedloop.slx) with clean SimulationInput overrides and
%   extracts structured continuous & cycle-level metrics.
%
%   opts fields (all optional with clean defaults):
%     mode            : 1=sync_wait, 2=prefix_post, 3=full_period, 4=proposed_preshift
%     Tstop           : simulation duration [s] (default 3.84 s = 160 cycles)
%     x0              : initial plant state [4x1]
%     X0              : initial observer state [4x1]
%     Delta           : phasic actuation delay [s]
%     Du              : strict command acceptance deadline [s]
%     fb_enable       : 1 or 0 (feedback correction L*(a_k - u_k))
%     fault_enable    : 1 or 0 (X-axis 4-step bias fault)
%     noise_std       : sensor noise std [mm]
%     noise_seed      : integer seed
%     skew_y_s        : Y-channel sampling skew [s]
%     jitter_amp_ms   : half-range compute jitter [ms]
%     jitter_seed     : integer seed

if nargin < 3
    opts = struct();
end

p = cfg.plant; t = cfg.timing; c = cfg.ctrl; hw = cfg.hw; sc = cfg.scenario;

mode          = get_opt(opts, 'mode', 4);
Tstop         = get_opt(opts, 'Tstop', 3.84);
x0            = get_opt(opts, 'x0', sc.x0_nominal);
X0            = get_opt(opts, 'X0', zeros(p.nx, 1));
Delta         = get_opt(opts, 'Delta', t.Delta);
Du            = get_opt(opts, 'Du', t.Du);
fb_enable     = get_opt(opts, 'fb_enable', 1);
fault_enable  = get_opt(opts, 'fault_enable', 0);
noise_std     = get_opt(opts, 'noise_std', sc.noise_std_mm);
noise_seed    = get_opt(opts, 'noise_seed', 1001);
skew_y_s      = get_opt(opts, 'skew_y_s', 0.0);
jitter_amp_ms   = get_opt(opts, 'jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3);
jitter_seed     = get_opt(opts, 'jitter_seed', 42);
rcpt_delay_ms   = get_opt(opts, 'rcpt_delay_ms', hw.receipt_delay_after_latch_ms);
pool_slots      = get_opt(opts, 'pool_slots', hw.pool_slots);
phasic_latch_en = get_opt(opts, 'phasic_latch_en', 1);
online_pre_ms   = get_opt(opts, 'online_pre_ms', rep.b_online_preshift_ms);
Lambda_fb_ms    = get_opt(opts, 'Lambda_fb_ms', rep.Lambda_fb_to_O_next_ms);

model_name = 'amb_secure_2pc_closedloop';
if ~bdIsLoaded(model_name)
    root_dir = fileparts(fileparts(mfilename('fullpath')));
    load_system(fullfile(root_dir, 'models', [model_name, '.slx']));
end

simIn = Simulink.SimulationInput(model_name);
vars = {
    'sim_dt',               t.sim_dt;
    'sim_Tstop',            Tstop;
    'sim_Ts',               t.Ts;
    'sim_Delta',            Delta;
    'sim_Du',               Du;
    'sim_mode',             mode;
    'sim_fb_enable',        double(fb_enable);
    'sim_x0',               x0(:);
    'sim_X0',               X0(:);
    'sim_C',                c.C;
    'sim_Dm',               c.Dm;
    'sim_As',               c.As;
    'sim_Bs',               c.Bs;
    'sim_L',                c.L;
    'sim_i_max',            p.i_max;
    'sim_lf',               cfg.fp.lf;
    'sim_t_online_pre_ms',  online_pre_ms;
    'sim_t_online_post_ms', rep.t_online_post_ms;
    'sim_t_online_sync_ms', rep.t_online_sync_ms;
    'sim_Lambda_fb_ms',     Lambda_fb_ms;
    'sim_rcpt_delay_ms',    rcpt_delay_ms;
    'sim_jitter_amp_ms',    jitter_amp_ms;
    'sim_jitter_seed',      jitter_seed;
    'sim_max_consec_miss',  t.max_consec_miss;
    'sim_pool_slots',       pool_slots;
    'sim_phasic_latch_en',  double(phasic_latch_en);
    'sim_fault_enable',     double(fault_enable);
    'sim_fault_k1',         sc.fault_k_start;
    'sim_fault_k2',         sc.fault_k_end;
    'sim_fault_bias_ix',    sc.fault_bias_ix;
    'sim_skew_y',           skew_y_s;
    'sim_noise_var',        noise_std^2;
    'sim_noise_seed',       noise_seed;
    'Kem_m',                p.Kem_over_m;
    'I0',                   p.I0;
    'g0',                   p.g0;
    'r_back',               p.r_back;
    'd0',                   p.d0;
    'Og',                   p.Omega_g;
};
for i = 1:size(vars, 1)
    simIn = simIn.setVariable(vars{i, 1}, vars{i, 2}, 'Workspace', model_name);
end

out = sim(simIn);

time_s   = out.tout(:);
N_t      = numel(time_s);
xp       = to_NxD(out.yout.getElement(1).Values.Data, N_t); % [N x 4]
crashed  = to_NxD(out.yout.getElement(2).Values.Data, N_t); % [N x 1]
a_act    = to_NxD(out.yout.getElement(3).Values.Data, N_t); % [N x 2]
u_req    = to_NxD(out.yout.getElement(4).Values.Data, N_t); % [N x 2]
lat_ms   = to_NxD(out.yout.getElement(5).Values.Data, N_t); % [N x 1]
ontime   = to_NxD(out.yout.getElement(6).Values.Data, N_t); % [N x 1]
aborted  = to_NxD(out.yout.getElement(7).Values.Data, N_t); % [N x 1]
inv_vec  = to_NxD(out.yout.getElement(8).Values.Data, N_t); % [N x 3]
p_stats  = to_NxD(out.yout.getElement(9).Values.Data, N_t); % [N x 4]

% Extract per-cycle summary just before each phasic latch
n_cycles = floor(Tstop / t.Ts);
cyc_lat_ms = NaN(n_cycles, 1);
cyc_ontime = zeros(n_cycles, 1);
cyc_aborted = zeros(n_cycles, 1);
cyc_t_ms = ((0:n_cycles-1)' * t.Ts) * 1e3;

for k = 0:(n_cycles - 1)
    t_probe = k * t.Ts + min(Du, t.Ts - 2*t.sim_dt) + 2*t.sim_dt;
    idx = find(time_s >= t_probe, 1, 'first');
    if ~isempty(idx)
        cyc_lat_ms(k+1)  = lat_ms(idx);
        cyc_ontime(k+1)  = ontime(idx);
        cyc_aborted(k+1) = aborted(idx);
    end
end

idx_crash = find(crashed > 0.5, 1, 'first');
has_crashed = ~isempty(idx_crash);
if has_crashed
    t_crash_s = time_s(idx_crash);
else
    t_crash_s = NaN;
end

idx_abort = find(aborted > 0.5, 1, 'first');
has_aborted = ~isempty(idx_abort);
if has_aborted
    t_abort_s = time_s(idx_abort);
else
    t_abort_s = NaN;
end

% Tail-half RMS (second half of simulation, valid only if not crashed)
idx_tail = time_s >= (0.5 * Tstop);
if ~has_crashed
    pos_tail = xp(idx_tail, [1, 3]);
    tail_rms_mm = sqrt(mean(pos_tail(:).^2));
    tail_peak_mm = max(abs(pos_tail(:)));
else
    tail_rms_mm = NaN;
    tail_peak_mm = p.r_back;
end

% On-time delivery rate over all planned cycles (matches paper definition: aborted cycles count as missed!)
n_ontime = sum(cyc_ontime > 0.5 & cyc_aborted < 0.5);
ontime_rate = n_ontime / n_cycles;

sim_res = struct();
sim_res.mode = mode;
sim_res.t = time_s;
sim_res.xp = xp;
sim_res.a_act = a_act;
sim_res.u_req = u_req;
sim_res.crashed_sig = crashed;
sim_res.has_crashed = has_crashed;
sim_res.t_crash_s = t_crash_s;
sim_res.has_aborted = has_aborted;
sim_res.t_abort_s = t_abort_s;
sim_res.tail_rms_mm = tail_rms_mm;
sim_res.tail_peak_mm = tail_peak_mm;
sim_res.peak_disp_mm = max(max(abs(xp(:, [1, 3]))));
sim_res.n_cycles = n_cycles;
sim_res.cyc_t_ms = cyc_t_ms;
sim_res.cyc_lat_ms = cyc_lat_ms;
sim_res.cyc_ontime = cyc_ontime;
sim_res.n_ontime = n_ontime;
sim_res.ontime_rate = ontime_rate;
if any(cyc_aborted < 0.5)
    sim_res.max_lat_ms = max(cyc_lat_ms(cyc_aborted < 0.5));
else
    sim_res.max_lat_ms = max(cyc_lat_ms);
end
sim_res.min_margin_ms = Du * 1e3 - sim_res.max_lat_ms;
sim_res.inv_vec = inv_vec;
sim_res.Kmin = p_stats(end, 1:3);
sim_res.pool_underflow = (max(p_stats(:, 4)) > 0.5);

end

function M = to_NxD(raw, N_t)
if ndims(raw) == 3
    % Simulink stores [D x 1 x N_t] for column-vector signals
    M = squeeze(raw);
    if size(M, 1) ~= N_t && size(M, 2) == N_t
        M = M.';
    end
elseif size(raw, 1) ~= N_t && size(raw, 2) == N_t
    M = raw.';
else
    M = raw;
end
if isvector(M)
    M = M(:);
end
end

function val = get_opt(s, field, default_val)
if isfield(s, field)
    val = s.(field);
else
    val = default_val;
end
end
