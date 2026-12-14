function cfg = ip570_config()
%IP570_CONFIG Authentic WHEELTEC IP570 cart-pole + STM32F103C8T6 Profile 52
%   hardware-anchored configuration for the 4-experiment microcontroller
%   boundary & scalability verification suite.
%
%   Provenance:
%   - Continuous-time plant (Ac, Bc, Cp): WHEELTEC IP570 vendor upright nominal
%     model (SHA-256 db8b238180a7cf55cc36fa5e314907216a50c37e4256a43f4f6402efc92ac971).
%   - Frozen 3-state reduced-order controller (matrix_q16, correction_q30,
%     observer_j_q16): live four-board STM32F103 Profile 52 session
%     (SHA-256 2c0e9ae1a334f4ba342d6de4ea0e5c8c4c35f0842b060edef51103dc499e74f2).
%   - Hardware timing, memory, and feedback-sweep reference numbers: Thesis
%     Chapter 4 (Tables tab:setup, tab:resource-budget, tab:arithmetic,
%     tab:online-budget, tab:feedback-results).

cfg = struct();
cfg.name       = 'WHEELTEC IP570 Cart-Pole on 4x STM32F103C8T6 (Profile 52)';
cfg.short_name = 'IP570_STM32';

%% 1. Continuous-Time Upright Linearized Plant (units: m, m/s, rad, rad/s, V)
% State x_p = [p; p_dot; theta; theta_dot], input a = voltage [V], meas m = [p; theta]
p = struct();
p.Ac = [ ...
    0.0,   1.0,                 0.0,                0.0; ...
    0.0, -67.68759971112304,   -1.9188313339914869, 0.0; ...
    0.0,   0.0,                 0.0,                1.0; ...
    0.0, 190.06721654625395,   32.906553967532176,  0.0  ...
];
p.Bc = [0.0; 5.251624115518165; 0.0; -14.746594387209354];
p.Cp = [1.0, 0.0, 0.0, 0.0; ...
        0.0, 0.0, 1.0, 0.0];
p.Ap = p.Ac;
p.Bp = p.Bc;

p.n_phys = 4;               % Physical plant state dimension
p.nx     = 3;               % Reduced-order controller state dim: [z_v; z_w; a_{k-1}]
p.nm     = 2;               % Sensor measurements: [p_k; theta_k]
p.nu     = 1;               % Single voltage actuator
p.nr     = p.nx + p.nu;     % Main matrix rows = 4
p.nd     = p.nx + p.nm;     % Main matrix cols = 5 (Variant 1)
p.u_max  = 12.0;            % PWM actuator voltage limit [V]
p.rail_limit_m   = 0.25;    % Physical track half-stroke [m]
p.angle_limit_deg = 20.0;   % Linearization validity / stop angle [deg]
cfg.plant = p;

%% 2. Sampling & Fixed-Phase Actuation Timing (seconds)
t = struct();
t.Ts              = 0.020;  % Nominal sampling period: 20 ms
t.Delta           = 0.010;  % Nominal half-period phasic actuation: 10 ms
t.Du              = 0.009;  % Strict command acceptance deadline: 9 ms (1 ms guard)
t.T_abort         = 0.020;  % Public 20 ms no-command timeout abort threshold
t.max_consec_miss = 2;
cfg.timing = t;

%% 3. Frozen Hardware Controller (Exact Q16 Main Matrix & Q30 Correction Gain)
ctrl = struct();
% Firmware row order in L1-controller.json: rows 1..3 = W_k = [As, Bs], row 4 = u_k = [C, Dm]
% Note: row 3 == row 4 identically (state 3 records u_k, corrected by L_3=1.0 to a_k).
ctrl.matrix_q16 = [ ...
       64748,    12466,    165,    -257830,     359584; ...
      -76701,    -7290,   -494,    -328330,   -1761115; ...
     7574263,  2540139,  -7938,  127336794,   66774485; ...
     7574263,  2540139,  -7938,  127336794,   66774485  ...
];
ctrl.correction_q30 = [5046938; -17422918; 1073741824];
ctrl.observer_j_q16 = [1522334, -10620; -1378084, 1210508];

M_fw = ctrl.matrix_q16 / 2^16;
ctrl.As = M_fw(1:3, 1:3);
ctrl.Bs = M_fw(1:3, 4:5);
ctrl.C  = M_fw(4,   1:3);
ctrl.Dm = M_fw(4,   4:5);
ctrl.L  = ctrl.correction_q30 / 2^30;
ctrl.J  = ctrl.observer_j_q16 / 2^16;

% Base un-decoupled matrices (Eq. baseline-controller): A = As - L*C, Bm = Bs - L*Dm
ctrl.A  = ctrl.As - ctrl.L * ctrl.C;
ctrl.Bm = ctrl.Bs - ctrl.L * ctrl.Dm;

% Paper canonical row ordering [u_k; W_k] (Eq. prefix-share):
%   Mx = [C; As] (4x3), Mm = [Dm; Bs] (4x2), M_main = [Mx, Mm] (4x5)
ctrl.Mx     = [ctrl.C; ctrl.As];
ctrl.Mm     = [ctrl.Dm; ctrl.Bs];
ctrl.M_main = [ctrl.Mx, ctrl.Mm];

% Variant 2 (Eq. hidden-L-staged): [u_k; W_k] = [C, C*L; As, As*L] * [W_{k-1}; a_{k-1}-u_{k-1}] + [Dm; Bs]*m_k
ctrl.Mx_v2     = [ctrl.C, ctrl.C * ctrl.L; ctrl.As, ctrl.As * ctrl.L]; % 4 x 4
ctrl.Mm_v2     = ctrl.Mm;                                              % 4 x 2 (unchanged!)
ctrl.M_main_v2 = [ctrl.Mx_v2, ctrl.Mm_v2];                             % 4 x 6
cfg.ctrl = ctrl;

%% 4. Fixed-Point & Candidate Pseudo-Mersenne Prime Directory (b = 32*n_w - 1)
fp = struct();
fp.lf_hw      = 16;          % Hardware prototype Q16 format (in 8-word 2^255-19)
fp.lf_tight   = 22;          % Tight 6-word Pareto knee Q22 for Exp 2 reverse coupling
fp.lf_fb      = 30;          % Q30 feedback gain precision
fp.kappa      = 128;         % Statistical security parameter (TVD <= 2^-128 per scalar)
fp.w0         = 32;          % 32-bit Cortex-M3 machine word width
fp.max_coeff  = max(abs(ctrl.M_main(:)));              % 1943.0052795410156
fp.ell_c_q16  = ceil(log2(fp.max_coeff * 2^fp.lf_hw));    % 27
fp.ell_c_q22  = ceil(log2(fp.max_coeff * 2^fp.lf_tight)); % 33

fp.prime_table = struct( ...
    'nw',    {5,    6,    7,    8,    9}, ...
    'b',     {159,  191,  223,  255,  287}, ...
    'c',     {91,   19,   235,  19,   33}, ...
    'label', {'2^{159}-91', '2^{191}-19', '2^{223}-235', '2^{255}-19', '2^{287}-33'} ...
);
fp.nw_hw      = 8;           % Hardware prototype: 2^255 - 19
fp.nw_tight   = 6;           % Compact 6-word prime: 2^191 - 19
cfg.fp = fp;

%% 5. STM32F103C8T6 Hardware Primitives & Measured Calibration Anchors
hw = struct();
hw.provenance_note = ['Deterministic frame bytes, field operation counts, and wire times ', ...
    'match Chapter 4 STM32F103C8T6 firmware; cross-word / cross-tier compute timings ', ...
    'are parameterized model evaluations from Table tab:arithmetic measured primitives.'];
hw.is_parameterized_extrapolation = true;

% Hardware platform & serial links (Table tab:setup)
hw.f_cpu_hz           = 72e6;
hw.sram_total_bytes   = 20480;   % 20 KB nominal SRAM per STM32F103C8T6
hw.flash_total_bytes  = 65536;   % 64 KB nominal Flash per STM32F103C8T6
hw.uart_baud          = 500e3;   % 500 kbaud USART2 (Prot <-> P1)
hw.uart_bits_per_byte = 10;      % 8N1
hw.spi_hz             = 2.25e6;  % 2.25 MHz SPI1 / SPI2
hw.spi_bits_per_byte  = 8;

% Exact protocol frame headers (Chapter 4 Sec. 4.2.1)
hw.hdr_std_bytes         = 11;   % Peer SPI1 & standard UART (9 B header + 2 B CRC-16)
hw.hdr_fb_bytes          = 19;   % SPI2 extended framing (115 B feedback = 19 + 3*32)
hw.hdr_confirm_bytes     = 19;   % Prefix ready confirm UART frame (P1 -> Prot)
hw.acq_drive_frame_bytes = 64;   % Acq/Drive <-> Prot SPI1 frames (2 x 64 B)

% Measured STM32F103 single-op primitives at n_w_ref = 8 (Table tab:arithmetic):
%   Dedicated: 528,305 cyc (100 mul + 100 red); Fused: 350,962 cyc (100 mul + 20 red)
hw.nw_ref          = 8;
hw.cycles_mul_ref8 = 3066.3;     % O(n_w^2) schoolbook field mul cycles
hw.cycles_red_ref8 = 2216.8;     % O(n_w) pseudo-Mersenne folding cycles
hw.wide_acc_cap_M  = 10;         % 17-word wide accumulator capacity
hw.irq_cycles      = 68524;      % 0.952 ms normal IRQ overhead (Table tab:online-budget)
hw.dma_cycles      = 90174;      % 1.252 ms DMA bus contention budget (Table tab:online-budget)
hw.online_framing_poll_ms = 1.65;
hw.prefix_framing_ms      = 0.85;
hw.feedback_client_ms     = 0.65;
hw.receipt_delay_after_latch_ms = 0.129; % Hardware measured 10.003 + 0.126 - 10.000 = 0.129 ms
hw.jitter_range_cycles    = 4655;        % Exact Table tab:arithmetic measured range (64.65 us)
hw.jitter_range_us        = hw.jitter_range_cycles / hw.f_cpu_hz * 1e6; % 64.653 us (half = 32.33 us)
hw.pool_slots             = 4;

% Calibrated STM32F103 firmware software service anchors (72 MHz) shared by DES & Exp 4:
%   - Online non-arithmetic software overhead calibrated to first-cycle median 6.430 ms
%   - Cross-cycle feedback + prefix software overhead calibrated to Lambda_fb = 18.218 ms
hw.sw_online_base_ms_72m  = 2.0322;
hw.sw_fb_ms_72m           = 4.4170;
hw.sw_pref_ms_72m         = 3.1844;

% Byte-linear Cortex-M3 AEAD CPU model (ChaCha20-Poly1305 / ASCON-128a, no HW AES):
%   Per-endpoint cost = aead_fixed_cyc + aead_cyc_per_byte * frame_payload_bytes
hw.aead_tag_bytes         = 16;
hw.aead_fixed_cyc         = 1500;          % Per-frame init/finalization overhead [cycles]
hw.aead_cyc_per_byte_nom  = 40;            % Nominal Cortex-M3 byte rate [cycles/B]
hw.aead_cyc_per_byte_band = [30, 40, 50];  % Sensitivity band [optimistic, nominal, conservative]

% Real Table tab:resource-budget static SRAM breakdown on STM32F103 [bytes]
% Unified ChaCha20-local-derivation formula shared by Exp 3 & Exp 4 (0 B discrepancy):
%   S_P2^V1 = 14080 + 16 + [4*(nr + 2*nx) + 3*nr*nd + 5*nx] * (4*nw)
%   S_P2^V2 = S_P2^V1 + (3*nr*nu + 3*nu) * (4*nw)
%   At IP570 (nr=4, nx=3, nd=5, nu=1, nw=8): 14096 + (40 + 75)*32 = 17776 B (exact Table 4.2!)
hw.sram_p2_pool_bytes       = 1296;   % 4 slots * (nr+2*nx)*32 + 16 B pool metadata on Party 2
hw.sram_p2_pool_meta_bytes  = 16;
hw.sram_p2_total_bytes      = 17776;  % Highest-memory node (Party 2); exact Table tab:resource-budget
hw.sram_p2_base_bytes       = hw.sram_p2_total_bytes - hw.sram_p2_pool_bytes; % 16480 B
hw.sram_p2_work_ip570_bytes = (3 * p.nr * p.nd + 5 * p.nx) * (4 * fp.nw_hw);  % 75*32 = 2400 B
hw.sram_p2_fixed_base_bytes = hw.sram_p2_base_bytes - hw.sram_p2_work_ip570_bytes; % 14080 B
hw.sram_p1_total_bytes      = 17616;
hw.sram_prot_total_bytes    = 14400;

% Real Chapter 4 hardware feedback-scan measurements (Table tab:feedback-results, N=768/level)
% Used ONLY for non-circular overlay comparison on DES curves!
hw.meas_first_cycle_min_ms = 6.414;
hw.meas_first_cycle_max_ms = 6.446;
hw.meas_fb_gen_ms          = 10.003;
hw.meas_tx_intrinsic_ms    = 0.126;
hw.meas_h0_ms              = hw.meas_fb_gen_ms + hw.meas_tx_intrinsic_ms; % 10.129 ms
hw.meas_agg_path_ms        = 18.218;  % Empirical M-send -> O_{k+1} max path
hw.meas_delta_us           = [0, 500, 675, 750, 1000]';
hw.meas_max_lat_ms         = [8.346, 8.840, 9.013, 9.092, 9.347]';
hw.meas_p99_lat_ms         = [8.331, 8.824, 8.996, 9.078, 9.333]';
hw.meas_miss_pct           = [0.00, 0.00, 0.39, 25.26, 76.43]';
hw.meas_refill_mean_ms     = 3.358;   % Sec. 4.4.3 4094-refill measured mean
cfg.hw = hw;

%% 6. Scenario Parameters for Exp 2 & Exp 3 (Authentic IP570 Operating Regime)
sc = struct();
sc.theta0_deg        = 0.5;           % Nominal initial angle matching Table tab:timing-control
sc.x0_nominal        = [0.0; 0.0; deg2rad(sc.theta0_deg); 0.0];
sc.eps_a_ripple_v    = 0.050;         % 50 mV H-bridge PWM drive ripple (0.42% of 12 V)
sc.noise_pos_std_m   = 1e-4;          % 0.1 mm encoder quantization/noise
sc.noise_ang_std_rad = deg2rad(0.02); % 0.02 deg 15-pt ADC angle RMS noise
% Disturbance matching Chapter 4 Sec. 4.5.3 (-5 V for 2 cycles = 40 ms)
sc.dist_k_start      = 25;
sc.dist_k_end        = 26;
sc.dist_bias_v       = -5.0;
cfg.scenario = sc;

end
