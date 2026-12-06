function cfg = amb_config()
%AMB_CONFIG Configuration for the 2-DOF Coupled Active Magnetic Bearing (MIMO 6x6).
%   Defines the nonlinear physical model, nominal zero-delay LQG controller,
%   fixed-point / pseudo-Mersenne finite-field parameters, and deterministic
%   serial-link / STM32F103-primitive parameterized timing constants.
%
%   Academic rigor note:
%   - Frame byte sizes, prefix traffic fractions, serial transfer lower bounds,
%     field multiplication/reduction counts, and word counts n_w follow exact
%     deterministic protocol formulas aligned with the reference paper.
%   - Compute timing extrapolation uses measured STM32F103 single-operator
%     primitives as a parameterized model evaluation (NOT new board-level measurements).

cfg = struct();
cfg.name = '2-DOF Coupled Active Magnetic Bearing (MIMO 6x6)';
cfg.short_name = 'AMB_2DOF';

%% 1. Physical Nonlinear Model Parameters (units: mm, mm/s, A, s)
p = struct();
p.g0 = 5.0;                     % Nominal air gap [mm]
p.r_back = 2.5;                 % Backup bearing touchdown hard boundary [mm]
p.I0 = 4.0;                     % Bias current [A]
p.i_max = 3.0;                  % Control current saturation limit [A]
p.kx_over_m = 180.0;            % Linearized negative stiffness k_x/m [s^-2]
p.Omega_g = 15.0;               % Gyroscopic X-Y cross-coupling [rad/s]
p.d0 = 0.3;                     % Structural viscous damping [s^-1]
p.Kem_over_m = p.kx_over_m * (p.g0^3) / (4.0 * p.I0^2); % 351.5625 mm^3/(A^2*s^2)
p.ki_over_m = 4.0 * p.Kem_over_m * p.I0 / (p.g0^2);     % 225.0 mm/(A*s^2)

% Continuous-time linearized model around equilibrium (x=0, i=0):
% State x_p = [x; x_dot; y; y_dot], input a = [i_x; i_y], meas m = [x; y]
p.Ap = [0,           1,      0,           0;
        p.kx_over_m, -p.d0,  0,           p.Omega_g;
        0,           0,      0,           1;
        0,           -p.Omega_g, p.kx_over_m, -p.d0];
p.Bp = [0,            0;
        p.ki_over_m,  0;
        0,            0;
        0,            p.ki_over_m];
p.Cp = [1, 0, 0, 0;
        0, 0, 1, 0];
p.nx = 4;
p.nm = 2;
p.nu = 2;
p.nr = p.nx + p.nu;             % Main matrix rows = 6
p.nd = p.nx + p.nm;             % Main matrix inner-product cols = 6
cfg.plant = p;

%% 2. Sampling & Phasic Actuation Timing (seconds)
t = struct();
t.Ts = 0.024;                   % Baseline sampling period: 24 ms
t.Delta = 0.012;                % Half-period phasic actuation: 12 ms
t.Du = 0.011;                   % Strict command acceptance deadline: 11 ms (< Delta)
t.T_abort = 2.0 * t.Ts;         % Public timeout abort threshold (consecutive missed commands)
t.max_consec_miss = 2;          % Public consecutive-miss abort count
t.sim_dt = 5e-5;                % Simulink RK4 fixed step: 50 us (resolves 65 us jitter & 0.65 ms skew)
cfg.timing = t;

%% 3. Nominal Zero-Delay LQG Controller (Eq. baseline-controller & Eq. staged-state)
sys_d = c2d(ss(p.Ap, p.Bp, p.Cp, zeros(p.nm, p.nu)), t.Ts);
Phi = sys_d.A;
Gamma = sys_d.B;

Qc = diag([400.0, 0.1, 400.0, 0.1]);
Rc = eye(2);
Qo = diag([1e-3, 5.0, 1e-3, 5.0]);
Ro = 0.1 * eye(2);

Kc = dlqr(Phi, Gamma, Qc, Rc);
[~, P_est] = dlqr(Phi', p.Cp', Qo, Ro);
Kf = P_est * p.Cp' / (p.Cp * P_est * p.Cp' + Ro);

% Current-estimator dynamic controller:
%   u_k     = C * X_k + D_m * m_k
%   X_{k+1} = A * X_k + B_m * m_k + L * a_k
% Staged decoupled rewrite:
%   W_k     = A_s * X_k + B_s * m_k,  A_s = A + L*C,  B_s = B_m + L*D_m
%   X_{k+1} = W_k + L * (a_k - u_k)
ctrl = struct();
ctrl.Phi = Phi;
ctrl.Gamma = Gamma;
ctrl.Qc = Qc;
ctrl.Rc = Rc;
ctrl.Qo = Qo;
ctrl.Ro = Ro;
ctrl.Kc = Kc;
ctrl.Kf = Kf;
ctrl.A = Phi * (eye(p.nx) - Kf * p.Cp);
ctrl.Bm = Phi * Kf;
ctrl.L = Gamma;
ctrl.C = -Kc * (eye(p.nx) - Kf * p.Cp);
ctrl.Dm = -Kc * Kf;
ctrl.As = ctrl.A + ctrl.L * ctrl.C;
ctrl.Bs = ctrl.Bm + ctrl.L * ctrl.Dm;
ctrl.Mx = [ctrl.C; ctrl.As];    % State-prefix column block (6 x 4)
ctrl.Mm = [ctrl.Dm; ctrl.Bs];   % Measurement-suffix column block (6 x 2)
ctrl.M_main = [ctrl.Mx, ctrl.Mm]; % Full staged main matrix (6 x 6)
cfg.ctrl = ctrl;

%% 4. Fixed-Point & Pseudo-Mersenne Finite-Field Configuration
fp = struct();
fp.lf = 25;                     % Compact high-precision Q25 format (2^25 scale)
fp.lf_fb = 30;                  % High-precision feedback gain L encoding (Q30, matching paper)
fp.kappa = 128;                 % Statistical security parameter (TVD <= 2^-128 per scalar)
fp.w0 = 32;                     % 32-bit processor machine word width
fp.max_coeff = max(abs(ctrl.M_main(:)));
fp.ell_c = ceil(log2(fp.max_coeff * 2^fp.lf)); % 30 bits for Q25

% Verified pseudo-Mersenne primes p = 2^b - c for 32-bit words n_w = 5..9
fp.prime_table = struct( ...
    'nw',    {5,    6,    7,    8,    9}, ...
    'b',     {159,  191,  223,  255,  287}, ...
    'c',     {91,   19,   235,  19,   33}, ...
    'label', {'2^{159}-91', '2^{191}-19', '2^{223}-235', '2^{255}-19', '2^{287}-33'} ...
);
% Nominal half-period prime: 6-word p = 2^191 - 19 (floor(log2 p) = 190)
fp.nw_nominal = 6;
fp.b_nominal = 191;
fp.c_nominal = 19;
cfg.fp = fp;

%% 5. Deterministic Protocol Framing & STM32F103-Primitive Parameterized Timing Model
hw = struct();
hw.provenance_note = ['Parameterized timing evaluation extrapolated from measured ', ...
    'STM32F103C8T6 single-operator primitives (NOT new board-level hardware measurement).'];
hw.is_parameterized_extrapolation = true;

% Serial link physical parameters matching the reference paper Table tab:setup
hw.f_cpu_hz = 72e6;             % 72 MHz Cortex-M3 reference clock
hw.uart_baud = 500e3;           % 500 kbaud UART (8N1 = 10 bits/byte)
hw.uart_bits_per_byte = 10;
hw.spi_hz = 2.25e6;             % 2.25 MHz SPI (8 bits/byte)
hw.spi_bits_per_byte = 8;

% Deterministic protocol frame header/trailer overheads (verified exact against paper)
hw.hdr_std_bytes = 11;          % Standard frame: header + cycle ID + CRC-16 = 11 B
hw.hdr_fb_bytes = 19;           % Feedback correction frame overhead (19 + nx*be = 115 B for IP570)
hw.hdr_confirm_bytes = 19;      % Prefix ready confirmation frame (UART P1 -> Client = 19 B)
hw.acq_drive_frame_bytes = 64;  % Acquisition & Drive SPI frames: 2 x 64 B

% Measured STM32F103C8T6 single-operator arithmetic primitives at n_w_ref = 8 (Table tab:arithmetic):
%   Dedicated reduction (100 mults + 100 reductions): 528,305 cycles
%   Fused wide-acc kernel (100 mults + 20 reductions): 350,962 cycles
%   => c_red(8) = (528305 - 350962)/80 = 2216.8 cycles (scales O(n_w))
%   => c_mul(8) = (350962 - 20*2216.8)/100 = 3066.3 cycles (scales O(n_w^2))
hw.nw_ref = 8;
hw.cycles_mul_ref8 = 3066.3;    % Schoolbook 8-word multiplication cycles
hw.cycles_red_ref8 = 2216.8;    % 8-word pseudo-Mersenne folding reduction cycles
hw.wide_acc_cap_M = 10;         % Wide-accumulator max fused products before fold (paper Sec. 3.6)

% Non-arithmetic online software/framing/IRQ/DMA overhead calibrated to Table tab:online-budget:
%   IRQ (68,524 cyc = 0.952 ms) + DMA contention (90,174 cyc = 1.252 ms) + online framing/poll (~1.65 ms)
hw.irq_cycles = 68524;
hw.dma_cycles = 90174;
hw.online_framing_poll_ms = 1.65;
hw.prefix_framing_ms = 0.85;
hw.feedback_client_ms = 0.65;   % Client receipt decoding + L*(a-u) + share generation + SPI send prep
hw.receipt_delay_after_latch_ms = 0.40; % Physical receipt H_k arrival delay after latch U_k
hw.jitter_range_us = 65.0;      % Measured Cortex-M3 input-dependent arithmetic jitter range (64.7 us)
hw.pool_slots = 4;              % Four-slot one-time material buffer pool
cfg.hw = hw;

%% 6. Disturbance, Non-Ideality, and Experiment Scenario Parameters
sc = struct();
sc.x0_nominal = [0.4; 0.0; -0.3; 0.0];     % Exp 1 & Exp 2 initial offset [mm, mm/s]
sc.x0_saturation = [1.8; 0.0; 0.9; 0.0];   % Exp 3a large initial condition causing deep current saturation
sc.x0_fault = [0.2; 0.0; -0.1; 0.0];       % Exp 3b initial condition before X-axis bias fault
sc.fault_k_start = 20;                     % Fault start cycle index (t = 0.48 s)
sc.fault_k_end = 23;                       % Fault end cycle index (4 consecutive cycles = 96 ms)
sc.fault_bias_ix = -2.5;                   % X-axis actuator current bias fault [A]
sc.noise_std_mm = 0.005;                   % Position sensor RMS noise [mm]
sc.skew_y_ms = 0.65;                       % Y-channel sampling skew [ms] (within 0.5-0.75 ms spec)
sc.mc_runs = 40;                           % Exp 3c Monte Carlo trial count

% Exp 4 reverse bit-width coupling bounded disturbance & initial set (Eq. unsaturated-output & state-envelope)
sc.exp4_xi0_bar = [0.05; 0.5; 0.05; 0.5; 0.05; 0.5; 0.05; 0.5; 0.1; 0.1];
sc.exp4_eps_u_bar = 2^(-2 * fp.lf) * ones(p.nu, 1);
sc.exp4_eps_a_bar = 5e-3 * ones(p.nu, 1);              % 5 mA drive/DAC ripple bound
sc.exp4_eX_bar = 1.5 * 2^(-fp.lf) * ones(p.nx, 1);     % Protocol 2 + feedback rounding bound (< 1.5 LSB)
cfg.scenario = sc;

end
