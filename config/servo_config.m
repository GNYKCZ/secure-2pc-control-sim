function cfg = servo_config()
%SERVO_CONFIG Configuration for the auxiliary plant:
%   Nonlinear Two-Mass Flexible-Shaft Precision Servo (SISO 5x5).
%   Only the motor-side encoder is measured (nm = 1), with a 4th-order observer
%   (nx = 4) and scalar motor torque input (nu = 1), giving a 5x5 main matrix.
%   Includes Stribeck/Coulomb nonlinear friction and +/- 2.0 N*m torque saturation.

cfg = struct();
cfg.name = 'Nonlinear Two-Mass Flexible-Shaft Precision Servo (SISO 5x5)';
cfg.short_name = 'SERVO_2MASS';

%% 1. Physical Nonlinear Parameters (SI units: kg*m^2, N*m/rad, rad, s)
p = struct();
p.Jm = 0.005;                   % Motor inertia [kg*m^2]
p.Jl = 0.010;                   % Load inertia [kg*m^2]
p.Ks = 4.5;                     % Flexible shaft torsional stiffness [N*m/rad]
p.Ds = 0.008;                   % Flexible shaft viscous damping [N*m*s/rad]
p.bm = 0.002;                   % Motor viscous friction [N*m*s/rad]
p.bl = 0.001;                   % Load viscous friction [N*m*s/rad]
p.Tc_m = 0.012; p.Ts_m = 0.020; % Motor Coulomb / static Stribeck friction [N*m]
p.Tc_l = 0.008; p.Ts_l = 0.013; % Load Coulomb / static Stribeck friction [N*m]
p.w_st = 0.30;                  % Stribeck characteristic velocity [rad/s]
p.w_eps = 0.02;                 % Smooth tanh zero-crossing width [rad/s]
p.u_max = 2.0;                  % Motor torque saturation limit [N*m]
p.omega_r = sqrt(p.Ks * (1/p.Jm + 1/p.Jl)); % ~36.74 rad/s (5.85 Hz) torsional resonance

% Linearized plant around equilibrium (state x_p = [th_m; w_m; th_l; w_l], m = th_m)
p.Ap = [0,             1,                   0,             0;
        -p.Ks/p.Jm,   -(p.Ds+p.bm)/p.Jm,    p.Ks/p.Jm,     p.Ds/p.Jm;
        0,             0,                   0,             1;
        p.Ks/p.Jl,     p.Ds/p.Jl,          -p.Ks/p.Jl,    -(p.Ds+p.bl)/p.Jl];
p.Bp = [0; 1/p.Jm; 0; 0];
p.Cp = [1, 0, 0, 0];
p.nx = 4;
p.nm = 1;
p.nu = 1;
p.nr = p.nx + p.nu; % 5
p.nd = p.nx + p.nm; % 5
cfg.plant = p;

%% 2. Sampling & Phasic Actuation Timing (matches paper IP570 period)
t = struct();
t.Ts = 0.020;                   % 20 ms sampling period
t.Delta = 0.010;                % 10 ms half-period phasic actuation
t.Du = 0.009;                   % 9 ms strict command acceptance deadline
t.max_consec_miss = 2;
t.sim_dt = 5e-5;                % 50 us RK4 fixed step
cfg.timing = t;

%% 3. Nominal Zero-Delay LQG Controller (Eq. baseline-controller & staged-state)
sys_d = c2d(ss(p.Ap, p.Bp, p.Cp, 0), t.Ts);
Phi = sys_d.A;
Gamma = sys_d.B;

Qc = diag([5.0, 0.01, 40.0, 0.02]);
Rc = 0.2;
Qo = Gamma * 0.2 * Gamma' + 1e-5 * eye(4);
Ro = 1e-4;

Kc = dlqr(Phi, Gamma, Qc, Rc);
[~, P_est] = dlqr(Phi', p.Cp', Qo, Ro);
Kf = P_est * p.Cp' / (p.Cp * P_est * p.Cp' + Ro);

ctrl = struct();
ctrl.Phi = Phi;
ctrl.Gamma = Gamma;
ctrl.Kc = Kc;
ctrl.Kf = Kf;
ctrl.A = Phi * (eye(p.nx) - Kf * p.Cp);
ctrl.Bm = Phi * Kf;
ctrl.L = Gamma;
ctrl.C = -Kc * (eye(p.nx) - Kf * p.Cp);
ctrl.Dm = -Kc * Kf;
ctrl.As = ctrl.A + ctrl.L * ctrl.C;
ctrl.Bs = ctrl.Bm + ctrl.L * ctrl.Dm;
ctrl.Mx = [ctrl.C; ctrl.As];    % 5 x 4
ctrl.Mm = [ctrl.Dm; ctrl.Bs];   % 5 x 1
ctrl.M_main = [ctrl.Mx, ctrl.Mm]; % 5 x 5
cfg.ctrl = ctrl;

%% 4. Finite-Field & Hardware Baseline (reuses identical STM32F103 parameterized primitives)
amb_ref = amb_config();
fp = amb_ref.fp;
fp.max_coeff = max(abs(ctrl.M_main(:)));
fp.ell_c = ceil(log2(fp.max_coeff * 2^fp.lf));
cfg.fp = fp;
cfg.hw = amb_ref.hw;

%% 5. Scenario Parameters
sc = struct();
sc.x0_nominal = [0.5; 0.0; 0.5; 0.0]; % Initial 0.5 rad angular offset on motor & load
sc.noise_std_rad = 1.0e-3;            % Motor encoder quantization/noise std [rad]
cfg.scenario = sc;

end
