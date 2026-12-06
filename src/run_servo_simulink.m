function sim_res = run_servo_simulink(cfg, rep, opts)
%RUN_SERVO_SIMULINK Executes the compiled Simulink + Stateflow model for the
%   Nonlinear Two-Mass Flexible-Shaft Precision Servo (SISO 5x5).

if nargin < 3, opts = struct(); end
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; hw = cfg.hw; sc = cfg.scenario;

mode       = get_opt(opts, 'mode', 4);
Tstop      = get_opt(opts, 'Tstop', 4.0);
Delta      = get_opt(opts, 'Delta', t.Delta);
Du         = get_opt(opts, 'Du', t.Du);
x0         = get_opt(opts, 'x0', sc.x0_nominal);
X0         = get_opt(opts, 'X0', sc.x0_nominal);
noise_std  = get_opt(opts, 'noise_std', sc.noise_std_rad);
noise_seed = get_opt(opts, 'noise_seed', 3001);

model_name = 'servo_secure_2pc_closedloop';
if ~bdIsLoaded(model_name)
    root_dir = fileparts(fileparts(mfilename('fullpath')));
    load_system(fullfile(root_dir, 'models', [model_name, '.slx']));
end

simIn = Simulink.SimulationInput(model_name);
vars = {
    'sim_dt', t.sim_dt; 'sim_Tstop', Tstop; 'sim_Ts', t.Ts; 'sim_Delta', Delta; 'sim_Du', Du;
    'sim_mode', mode; 'sim_x0', x0(:); 'sim_X0', X0(:);
    'sim_C', c.C; 'sim_Dm', c.Dm; 'sim_As', c.As; 'sim_Bs', c.Bs; 'sim_L', c.L;
    'sim_u_max', p.u_max; 'sim_lf', cfg.fp.lf;
    'sim_t_online_pre_ms', rep.b_online_preshift_ms;
    'sim_t_online_post_ms', rep.t_online_post_ms;
    'sim_Lambda_fb_ms', rep.Lambda_fb_to_O_next_ms;
    'sim_rcpt_delay_ms', hw.receipt_delay_after_latch_ms;
    'sim_jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3;
    'sim_jitter_seed', 77; 'sim_max_consec_miss', t.max_consec_miss;
    'sim_noise_var', noise_std^2; 'sim_noise_seed', noise_seed;
    'Jm', p.Jm; 'Jl', p.Jl; 'Ks', p.Ks; 'Ds', p.Ds; 'bm', p.bm; 'bl', p.bl;
    'Tc_m', p.Tc_m; 'Ts_m', p.Ts_m; 'Tc_l', p.Tc_l; 'Ts_l', p.Ts_l; 'w_st', p.w_st; 'w_eps', p.w_eps;
};
for i = 1:size(vars, 1)
    simIn = simIn.setVariable(vars{i, 1}, vars{i, 2}, 'Workspace', model_name);
end

out = sim(simIn);
time_s  = out.tout(:);
N_t     = numel(time_s);
xp      = to_NxD(out.yout.getElement(1).Values.Data, N_t);
a_act   = to_NxD(out.yout.getElement(2).Values.Data, N_t);
u_req   = to_NxD(out.yout.getElement(3).Values.Data, N_t);
lat_ms  = to_NxD(out.yout.getElement(4).Values.Data, N_t);
ontime  = to_NxD(out.yout.getElement(5).Values.Data, N_t);
aborted = to_NxD(out.yout.getElement(6).Values.Data, N_t);

n_cycles = floor(Tstop / t.Ts);
cyc_lat_ms = NaN(n_cycles, 1);
cyc_ontime = zeros(n_cycles, 1);
cyc_aborted = zeros(n_cycles, 1);
for k = 0:(n_cycles - 1)
    t_probe = k * t.Ts + min(Du, t.Ts - 2*t.sim_dt) + 2*t.sim_dt;
    idx = find(time_s >= t_probe, 1, 'first');
    if ~isempty(idx)
        cyc_lat_ms(k+1)  = lat_ms(idx);
        cyc_ontime(k+1)  = ontime(idx);
        cyc_aborted(k+1) = aborted(idx);
    end
end

idx_tail = time_s >= (0.5 * Tstop);
th_l_tail = xp(idx_tail, 3);
tail_rms_rad = sqrt(mean(th_l_tail.^2));
tail_peak_rad = max(abs(th_l_tail));
n_ontime = sum(cyc_ontime > 0.5 & cyc_aborted < 0.5);

sim_res = struct();
sim_res.t = time_s;
sim_res.xp = xp;
sim_res.a_act = a_act;
sim_res.u_req = u_req;
sim_res.cyc_lat_ms = cyc_lat_ms;
sim_res.ontime_rate = n_ontime / n_cycles;
sim_res.has_aborted = any(aborted > 0.5);
if any(cyc_aborted < 0.5)
    sim_res.max_lat_ms = max(cyc_lat_ms(cyc_aborted < 0.5));
else
    sim_res.max_lat_ms = max(cyc_lat_ms);
end
sim_res.tail_rms_rad = tail_rms_rad;
sim_res.tail_peak_rad = tail_peak_rad;
end

function M = to_NxD(raw, N_t)
if ndims(raw) == 3
    M = squeeze(raw);
    if size(M, 1) ~= N_t && size(M, 2) == N_t, M = M.'; end
elseif size(raw, 1) ~= N_t && size(raw, 2) == N_t
    M = raw.';
else
    M = raw;
end
if isvector(M), M = M(:); end
end

function val = get_opt(s, field, default_val)
if isfield(s, field), val = s.(field); else, val = default_val; end
end
