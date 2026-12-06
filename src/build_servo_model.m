function model_path = build_servo_model(force_rebuild)
%BUILD_SERVO_MODEL Programmatically builds and saves the Simulink + Stateflow
%   closed-loop model for the auxiliary Nonlinear Two-Mass Flexible-Shaft
%   Precision Servo (SISO 5x5): models/servo_secure_2pc_closedloop.slx.

if nargin < 1
    force_rebuild = true;
end

root_dir = fileparts(fileparts(mfilename('fullpath')));
models_dir = fullfile(root_dir, 'models');
if ~exist(models_dir, 'dir')
    mkdir(models_dir);
end

model_name = 'servo_secure_2pc_closedloop';
model_path = fullfile(models_dir, [model_name, '.slx']);

if ~force_rebuild && exist(model_path, 'file')
    return;
end

if bdIsLoaded(model_name)
    close_system(model_name, 0);
end

%% 1. Create Simulink Model & Fixed-Step RK4 Solver
new_system(model_name);
open_system(model_name, 'loadonly');

set_param(model_name, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'sim_dt', ...
    'StartTime', '0.0', ...
    'StopTime', 'sim_Tstop', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SignalLogging', 'off', ...
    'LimitDataPoints', 'off', ...
    'SFSimEnableDebug', 'off');

%% 2. Top-Level Blocks
add_block('simulink/Sources/Clock', [model_name, '/SimClock'], ...
    'Position', [40, 85, 80, 115]);

add_block('simulink/Sources/Random Number', [model_name, '/EncoderNoise'], ...
    'Position', [40, 225, 80, 265], ...
    'Mean', '0', ...
    'Variance', 'sim_noise_var', ...
    'Seed', 'sim_noise_seed', ...
    'SampleTime', 'sim_Ts');

plant_sub = [model_name, '/Nonlinear_TwoMass_Servo_Plant'];
build_servo_plant_sub(plant_sub);
set_param(plant_sub, 'Position', [580, 100, 770, 210]);

add_block('simulink/Signal Routing/Selector', [model_name, '/SelectMotorAngle'], ...
    'Position', [150, 190, 195, 220], 'InputPortWidth', '4', 'Indices', '[1]');
add_block('simulink/Math Operations/Add', [model_name, '/AddEncNoise'], ...
    'Position', [240, 200, 270, 240], 'Inputs', '++');

chart_blk = [model_name, '/ThreeNode_DES_Scheduler_SISO'];
build_servo_stateflow_chart(chart_blk);
set_param(chart_blk, 'Position', [330, 75, 510, 265]);

out_specs = {
    'Out_xp',      1, [840, 145, 870, 159];
    'Out_a_act',   2, [580, 275, 610, 289];
    'Out_u_req',   3, [580, 315, 610, 329];
    'Out_lat_ms',  4, [580, 355, 610, 369];
    'Out_ontime',  5, [580, 395, 610, 409];
    'Out_aborted', 6, [580, 435, 610, 449];
};
for i = 1:size(out_specs, 1)
    add_block('simulink/Sinks/Out1', [model_name, '/', out_specs{i, 1}], ...
        'Port', num2str(out_specs{i, 2}), 'Position', out_specs{i, 3});
end

%% 3. Wire Connections
add_line(model_name, 'SimClock/1', 'ThreeNode_DES_Scheduler_SISO/1', 'autorouting', 'on');
add_line(model_name, 'Nonlinear_TwoMass_Servo_Plant/1', 'SelectMotorAngle/1', 'autorouting', 'on');
add_line(model_name, 'Nonlinear_TwoMass_Servo_Plant/1', 'Out_xp/1', 'autorouting', 'on');
add_line(model_name, 'SelectMotorAngle/1', 'AddEncNoise/1', 'autorouting', 'on');
add_line(model_name, 'EncoderNoise/1', 'AddEncNoise/2', 'autorouting', 'on');
add_line(model_name, 'AddEncNoise/1', 'ThreeNode_DES_Scheduler_SISO/2', 'autorouting', 'on');

add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/1', 'Nonlinear_TwoMass_Servo_Plant/1', 'autorouting', 'on');
add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/1', 'Out_a_act/1', 'autorouting', 'on');
add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/2', 'Out_u_req/1', 'autorouting', 'on');
add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/3', 'Out_lat_ms/1', 'autorouting', 'on');
add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/4', 'Out_ontime/1', 'autorouting', 'on');
add_line(model_name, 'ThreeNode_DES_Scheduler_SISO/5', 'Out_aborted/1', 'autorouting', 'on');

%% 4. Default Model Workspace Variables
cfg = servo_config();
rep = protocol_analytics(cfg.plant.nx, cfg.plant.nm, cfg.plant.nu, ...
    cfg.fp.nw_nominal, cfg.hw, cfg.timing.Ts, cfg.timing.Delta, cfg.timing.Du);
mws = get_param(model_name, 'ModelWorkspace');
assign_servo_defaults(mws, cfg, rep);

save_system(model_name, model_path);
close_system(model_name, 0);
fprintf('[build_servo_model] Saved Simulink model: %s\n', model_path);

end

function build_servo_plant_sub(sub_path)
add_block('simulink/Ports & Subsystems/Subsystem', sub_path);
Simulink.SubSystem.deleteContents(sub_path);

add_block('simulink/Sources/In1', [sub_path, '/tau_m'], 'Position', [40, 120, 70, 134]);
add_block('simulink/Continuous/Integrator', [sub_path, '/ServoIntegrator'], ...
    'Position', [360, 110, 395, 145], 'InitialCondition', 'sim_x0');

fn_blk = [sub_path, '/TwoMass_Nonlinear_ODE'];
add_block('simulink/User-Defined Functions/MATLAB Function', fn_blk, ...
    'Position', [150, 95, 295, 175]);
add_block('simulink/Sinks/Out1', [sub_path, '/x_p'], 'Port', '1', 'Position', [470, 120, 500, 134]);

rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', fn_blk);
em.Script = strjoin({ ...
    'function dx = servo_ode_fn(x, tau_m, Jm, Jl, Ks, Ds, bm, bl, Tc_m, Ts_m, Tc_l, Ts_l, w_st, w_eps)', ...
    '% Continuous-time nonlinear two-mass flexible-shaft servo with Stribeck/Coulomb friction', ...
    'thm = x(1); wm = x(2); thl = x(3); wl = x(4);', ...
    'tfm = bm * wm + (Tc_m + (Ts_m - Tc_m) * exp(-(wm / w_st)^2)) * tanh(wm / w_eps);', ...
    'tfl = bl * wl + (Tc_l + (Ts_l - Tc_l) * exp(-(wl / w_st)^2)) * tanh(wl / w_eps);', ...
    't_shaft = Ks * (thm - thl) + Ds * (wm - wl);', ...
    'dx = [wm; (tau_m - t_shaft - tfm) / Jm; wl; (t_shaft - tfl) / Jl];', ...
    'end'}, newline);

pnames = {'Jm', 'Jl', 'Ks', 'Ds', 'bm', 'bl', 'Tc_m', 'Ts_m', 'Tc_l', 'Ts_l', 'w_st', 'w_eps'};
for k = 1:numel(pnames)
    d = em.find('-isa', 'Stateflow.Data', 'Name', pnames{k});
    d.Scope = 'Parameter';
end

add_line(sub_path, 'ServoIntegrator/1',       'TwoMass_Nonlinear_ODE/1', 'autorouting', 'on');
add_line(sub_path, 'tau_m/1',                 'TwoMass_Nonlinear_ODE/2', 'autorouting', 'on');
add_line(sub_path, 'TwoMass_Nonlinear_ODE/1', 'ServoIntegrator/1', 'autorouting', 'on');
add_line(sub_path, 'ServoIntegrator/1',       'x_p/1', 'autorouting', 'on');
end

function build_servo_stateflow_chart(chart_path)
add_block('sflib/Chart', chart_path);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', chart_path);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = 'sim_dt';

    function add_d(name, scope, sz, init_val)
        d = Stateflow.Data(ch);
        d.Name = name;
        d.Scope = scope;
        d.DataType = 'double';
        if ~isempty(sz), d.Props.Array.Size = sz; end
        if nargin >= 4 && ~isempty(init_val), d.Props.InitialValue = init_val; end
    end

add_d('t_now',  'Input', '1');
add_d('m_meas', 'Input', '1');

add_d('a_act',   'Output', '1', '0');
add_d('u_req',   'Output', '1', '0');
add_d('lat_ms',  'Output', '1', '0');
add_d('ontime',  'Output', '1', '1');
add_d('aborted', 'Output', '1', '0');

plist = {
    'sim_Ts', '1'; 'sim_Delta', '1'; 'sim_Du', '1'; 'sim_dt', '1'; 'sim_mode', '1';
    'sim_X0', '[4 1]'; 'sim_C', '[1 4]'; 'sim_Dm', '1'; 'sim_As', '[4 4]';
    'sim_Bs', '[4 1]'; 'sim_L', '[4 1]'; 'sim_u_max', '1'; 'sim_lf', '1';
    'sim_t_online_pre_ms', '1'; 'sim_t_online_post_ms', '1'; 'sim_Lambda_fb_ms', '1';
    'sim_rcpt_delay_ms', '1'; 'sim_jitter_amp_ms', '1'; 'sim_jitter_seed', '1';
    'sim_max_consec_miss', '1';
};
for i = 1:size(plist, 1), add_d(plist{i,1}, 'Parameter', plist{i,2}); end

llist = {
    'k_cycle', '1', '0'; 's_k', '1', '0'; 'X_state', '[4 1]', '[0;0;0;0]';
    'W_temp', '[4 1]', '[0;0;0;0]'; 'W_raw', '[4 1]', '[0;0;0;0]';
    'u_curr', '1', '0'; 'u_pending', '1', '0'; 'a_prev', '1', '0'; 'a_sat', '1', '0';
    't_accept', '1', '0'; 'h_prev_ms', '1', '0'; 'post_backlog_ms', '1', '0';
    'consec_miss', '1', '0'; 'rng_state', '1', '1'; 'sc', '1', '1';
    'm_q', '1', '0'; 'X_q', '[4 1]', '[0;0;0;0]'; 'C_q', '[1 4]', 'zeros(1,4)';
    'Dm_q', '1', '0'; 'As_q', '[4 4]', 'zeros(4,4)'; 'Bs_q', '[4 1]', 'zeros(4,1)';
    'fb_term', '[4 1]', '[0;0;0;0]'; 'u_rnd', '1', '0'; 'jit_ms', '1', '0';
    'fb_branch', '1', '0';
};
for i = 1:size(llist, 1), add_d(llist{i,1}, 'Local', llist{i,2}, llist{i,3}); end

sInit = Stateflow.State(ch); sInit.Name = 'INIT'; sInit.Position = [40, 40, 180, 90];
sInit.LabelString = strjoin({ ...
    'INIT', 'entry:', ...
    '  X_state = sim_X0;', '  a_prev = 0;', '  a_act = 0;', '  u_pending = 0;', ...
    '  k_cycle = 0;', '  s_k = 0;', '  consec_miss = 0;', '  aborted = 0;', ...
    '  post_backlog_ms = 0;', '  h_prev_ms = 0;', ...
    '  rng_state = mod(abs(sim_jitter_seed)*1664525 + 1013904223, 2147483647);'}, newline);

sWait = Stateflow.State(ch); sWait.Name = 'WAIT_SAMPLE'; sWait.Position = [270, 40, 200, 90];
sWait.LabelString = 'WAIT_SAMPLE';

sOn = Stateflow.State(ch); sOn.Name = 'ONLINE_EXEC'; sOn.Position = [520, 40, 270, 160];
sOn.LabelString = strjoin({ ...
    'ONLINE_EXEC', 'entry:', ...
    '  sc = 2^sim_lf;', ...
    '  m_q = round(m_meas * sc) / sc;', ...
    '  X_q = round(X_state * sc) / sc;', ...
    '  C_q = round(sim_C * sc) / sc;', ...
    '  Dm_q = round(sim_Dm * sc) / sc;', ...
    '  As_q = round(sim_As * sc) / sc;', ...
    '  Bs_q = round(sim_Bs * sc) / sc;', ...
    '  u_curr = C_q * X_q + Dm_q * m_q;', ...
    '  W_raw = As_q * X_q + Bs_q * m_q;', ...
    '  W_temp = round(W_raw * sc) / sc;', ...
    '  u_req = u_curr;', ...
    '  rng_state = mod(rng_state * 1103515245 + 12345, 2147483647);', ...
    '  u_rnd = (rng_state / 2147483647.0) * 2.0 - 1.0;', ...
    '  jit_ms = sim_jitter_amp_ms * u_rnd;', ...
    '  if sim_mode == 2', ...
    '      lat_ms = sim_t_online_post_ms + post_backlog_ms + jit_ms;', ...
    '      post_backlog_ms = post_backlog_ms + 0.58;', ...
    '  elseif sim_mode == 3', ...
    '      lat_ms = sim_t_online_pre_ms + jit_ms;', ...
    '  else', ...
    '      if k_cycle == 0', ...
    '          lat_ms = sim_t_online_pre_ms + jit_ms;', ...
    '      else', ...
    '          fb_branch = h_prev_ms + sim_Lambda_fb_ms - sim_Ts * 1e3;', ...
    '          lat_ms = max(sim_t_online_pre_ms, fb_branch) + jit_ms;', ...
    '      end', ...
    '  end', ...
    '  t_accept = s_k + lat_ms * 1e-3;'}, newline);

sLatch = Stateflow.State(ch); sLatch.Name = 'WAIT_LATCH'; sLatch.Position = [520, 250, 270, 110];
sLatch.LabelString = strjoin({ ...
    'WAIT_LATCH', 'entry:', ...
    '  if t_accept < (s_k + sim_Du)', ...
    '      ontime = 1;', '      consec_miss = 0;', '      u_pending = u_curr;', ...
    '  else', ...
    '      ontime = 0;', '      consec_miss = consec_miss + 1;', '      u_pending = a_prev;', ...
    '  end'}, newline);

sFb = Stateflow.State(ch); sFb.Name = 'FEEDBACK_PREP'; sFb.Position = [270, 250, 200, 120];
sFb.LabelString = strjoin({ ...
    'FEEDBACK_PREP', 'entry:', ...
    '  a_sat = max(-sim_u_max, min(sim_u_max, u_pending));', ...
    '  a_act = a_sat;', '  a_prev = a_sat;', ...
    '  h_prev_ms = sim_Delta * 1e3 + sim_rcpt_delay_ms;', ...
    '  sc = 2^sim_lf;', ...
    '  fb_term = round((sim_L * (a_sat - u_curr)) * sc) / sc;', ...
    '  X_state = W_temp + fb_term;', ...
    '  k_cycle = k_cycle + 1;', '  s_k = k_cycle * sim_Ts;'}, newline);

sAb = Stateflow.State(ch); sAb.Name = 'SAFE_ABORT'; sAb.Position = [40, 250, 180, 100];
sAb.LabelString = strjoin({'SAFE_ABORT', 'entry:', '  aborted = 1;', '  ontime = 0;', '  a_act = 0;', '  u_req = 0;'}, newline);

tD = Stateflow.Transition(ch); tD.Destination = sInit; tD.DestinationOClock = 9; tD.SourceEndpoint = [15, 85];
t0 = Stateflow.Transition(ch); t0.Source = sInit; t0.Destination = sWait;
t1 = Stateflow.Transition(ch); t1.Source = sWait; t1.Destination = sOn; t1.LabelString = '[t_now >= (s_k - 0.25 * sim_dt)]';
t2 = Stateflow.Transition(ch); t2.Source = sOn;   t2.Destination = sLatch; t2.LabelString = '[t_now >= (min(t_accept, s_k + sim_Du) - 0.25 * sim_dt)]';
tA = Stateflow.Transition(ch); tA.Source = sLatch; tA.Destination = sAb; tA.LabelString = '[consec_miss >= sim_max_consec_miss]'; tA.ExecutionOrder = 1;
t3 = Stateflow.Transition(ch); t3.Source = sLatch; t3.Destination = sFb; t3.LabelString = '[t_now >= (s_k + min(sim_Delta, sim_Ts - 2.0 * sim_dt) - 0.25 * sim_dt)]'; t3.ExecutionOrder = 2;
t4 = Stateflow.Transition(ch); t4.Source = sFb; t4.Destination = sWait;
end

function assign_servo_defaults(mws, cfg, rep)
p = cfg.plant; t = cfg.timing; c = cfg.ctrl; hw = cfg.hw; sc = cfg.scenario;
vars = {
    'sim_dt', t.sim_dt; 'sim_Tstop', 4.0; 'sim_Ts', t.Ts; 'sim_Delta', t.Delta; 'sim_Du', t.Du;
    'sim_mode', 4; 'sim_x0', sc.x0_nominal; 'sim_X0', sc.x0_nominal;
    'sim_C', c.C; 'sim_Dm', c.Dm; 'sim_As', c.As; 'sim_Bs', c.Bs; 'sim_L', c.L;
    'sim_u_max', p.u_max; 'sim_lf', cfg.fp.lf;
    'sim_t_online_pre_ms', rep.b_online_preshift_ms;
    'sim_t_online_post_ms', rep.t_online_post_ms;
    'sim_Lambda_fb_ms', rep.Lambda_fb_to_O_next_ms;
    'sim_rcpt_delay_ms', hw.receipt_delay_after_latch_ms;
    'sim_jitter_amp_ms', 0.5 * hw.jitter_range_us * 1e-3;
    'sim_jitter_seed', 77; 'sim_max_consec_miss', t.max_consec_miss;
    'sim_noise_var', sc.noise_std_rad^2; 'sim_noise_seed', 3001;
    'Jm', p.Jm; 'Jl', p.Jl; 'Ks', p.Ks; 'Ds', p.Ds; 'bm', p.bm; 'bl', p.bl;
    'Tc_m', p.Tc_m; 'Ts_m', p.Ts_m; 'Tc_l', p.Tc_l; 'Ts_l', p.Ts_l; 'w_st', p.w_st; 'w_eps', p.w_eps;
};
for i = 1:size(vars, 1)
    mws.assignin(vars{i, 1}, vars{i, 2});
end
end
