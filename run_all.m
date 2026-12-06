function report = run_all()
%RUN_ALL Master automated entry point for the Secure 2PC Dynamic Control
%   MATLAB/Simulink Closed-Loop Simulation Suite.
%
%   Executes:
%     1. Path configuration & programmatic Simulink/Stateflow model generation
%     2. Core Plant (2-DOF Coupled AMB, MIMO 6x6): Exp 1 through Exp 5
%     3. Auxiliary Plant (Two-Mass Flexible-Shaft Servo, SISO 5x5) if present
%     4. Automated checkcode + quantitative PASS/FAIL assertions -> outputs/metrics.json

t_start = tic;
root_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(root_dir, 'config'), ...
        fullfile(root_dir, 'src'), ...
        fullfile(root_dir, 'experiments'), ...
        fullfile(root_dir, 'tests'));

fig_dir = fullfile(root_dir, 'outputs', 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

fprintf('===========================================================================\n');
fprintf(' Secure 2PC Dynamic Control - MATLAB/Simulink Closed-Loop Verification Suite\n');
fprintf(' MATLAB %s | Workspace: %s\n', version, root_dir);
fprintf('===========================================================================\n');

%% 1. Build Simulink + Stateflow Models Programmatically
build_models(true);

%% 2. Core Plant: 2-DOF Coupled Active Magnetic Bearing (MIMO 6x6)
cfg = amb_config();
results = struct();
results.exp1 = exp1_protocol_equivalence(cfg, fig_dir);
results.exp2 = exp2_closedloop_ablation(cfg, fig_dir);
results.exp3 = exp3_feedback_and_mc(cfg, fig_dir);
results.exp4 = exp4_phase_bitwidth_coupling(cfg, fig_dir);
results.exp5 = exp5_feasibility_atlas(cfg, fig_dir);

%% 3. Auxiliary Plant: Two-Mass Flexible-Shaft Servo (SISO 5x5) if installed
if exist('exp6_twomass_servo', 'file') == 2
    results.servo = exp6_twomass_servo(fig_dir);
end

%% 4. Automated Assertions & metrics.json Export
report = verify_all(results, root_dir);

% Cleanly close loaded Simulink models without saving transient dirty flags
loaded_mdls = {'amb_secure_2pc_closedloop', 'servo_secure_2pc_closedloop'};
for i = 1:numel(loaded_mdls)
    if bdIsLoaded(loaded_mdls{i})
        close_system(loaded_mdls{i}, 0);
    end
end

fprintf('Total elapsed wall time: %.2f s\n', toc(t_start));
end
