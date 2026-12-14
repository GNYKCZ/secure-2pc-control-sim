function [results, report] = run_mcu_suite()
%RUN_MCU_SUITE Master entry point for the 4-experiment microcontroller-boundary
%   & scalability verification suite anchored directly to the four-board
%   STM32F103C8T6 + WHEELTEC IP570 hardware prototype.
%
%   Usage (batch / CLI):
%       matlab -batch "run_mcu_suite"
%
%   Outputs:
%     - outputs/figures/fig_mcu1_des_prop1_full_regime.{pdf,png}
%     - outputs/figures/fig_mcu2_phase_bitwidth_coupling.{pdf,png}
%     - outputs/figures/fig_mcu3_hidden_L_and_pareto.{pdf,png}
%     - outputs/figures/fig_mcu4_design_space_and_aead.{pdf,png}
%     - outputs/tables/mcu_tab1_des_prop1.tex .. mcu_tab4_design_space_aead.tex
%     - outputs/tables/mcu_figure_captions.tex
%     - outputs/mcu_metrics.json

t_start = tic;
root_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(root_dir, 'config'));
addpath(fullfile(root_dir, 'src'));
addpath(fullfile(root_dir, 'experiments'));
addpath(fullfile(root_dir, 'tests'));

fig_dir = fullfile(root_dir, 'outputs', 'figures');
tbl_dir = fullfile(root_dir, 'outputs', 'tables');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
if ~exist(tbl_dir, 'dir'), mkdir(tbl_dir); end

fprintf('======================================================================\n');
fprintf('  STM32F103C8T6 + IP570 Microcontroller-Boundary Verification Suite\n');
fprintf('  Root: %s\n', root_dir);
fprintf('======================================================================\n');

cfg = ip570_config();

results = struct();
results.config_name = cfg.name;
results.mcu_exp1 = mcu_exp1_des_prop1_full_regime(cfg, fig_dir);
results.mcu_exp2 = mcu_exp2_phase_bitwidth_coupling(cfg, fig_dir);
results.mcu_exp3 = mcu_exp3_hidden_L_and_pareto(cfg, fig_dir);
results.mcu_exp4 = mcu_exp4_design_space_and_aead(cfg, fig_dir);

fprintf('\n=== [EXPORT] Generating Synchronized Booktabs LaTeX Tables ===\n');
results.latex_tables = export_mcu_latex_tables(results, tbl_dir);

report = verify_mcu_suite(results, root_dir);
elapsed_s = toc(t_start);

fprintf('\n======================================================================\n');
fprintf('  ALL %d/%d MCU SUITE ASSERTIONS PASSED in %.1f s!\n', ...
    report.n_pass, report.n_total, elapsed_s);
fprintf('  Figures : %s\n', fig_dir);
fprintf('  Tables  : %s\n', tbl_dir);
fprintf('  Metrics : %s\n', fullfile(root_dir, 'outputs', 'mcu_metrics.json'));
fprintf('======================================================================\n');
end
