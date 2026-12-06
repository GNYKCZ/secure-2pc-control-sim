function res = phasic_discretization(cfg, Ts, Delta)
%PHASIC_DISCRETIZATION Exact phasic actuation discretization (Eq. delayed-plant
%   to Eq. state-envelope) and reverse modulus bit-width coupling check.
%
%   Given sampling period Ts and actuation phase Delta in [0, Ts], computes:
%     - Exact augmented closed-loop matrix Psi(Ts, Delta)
%     - Spectral radius rho(Psi) and continuous decay rate alpha = -ln(rho)/Ts
%     - Disturbance sensitivity matrix G_eta and l1 amplification gain
%     - Componentwise unsaturated request check (Eq. unsaturated-output)
%     - Componentwise full-horizon state envelope B_xi(Ts, Delta) (Eq. state-envelope)
%     - Back-calculated operand exponent ell_v, required modulus bits, and
%       32-bit pseudo-Mersenne machine word count n_w (Eq. modulus-bit-budget).

p = cfg.plant;
c = cfg.ctrl;
fp = cfg.fp;
sc = cfg.scenario;

nx = p.nx;
nu = p.nu;

%% 1. Exact Zero-Order Hold Phasic Discretization: [0, Delta) holds a_{k-1}, [Delta, Ts) holds a_k
Phi_p = expm(p.Ap * Ts);
M_aug = [p.Ap, p.Bp; zeros(nu, nx + nu)];

if Delta < Ts
    E_new = expm(M_aug * (Ts - Delta));
    Gamma_n = E_new(1:nx, nx+1:end);
else
    Gamma_n = zeros(nx, nu);
end
E_tot = expm(M_aug * Ts);
Gamma_tot = E_tot(1:nx, nx+1:end);
Gamma_o = Gamma_tot - Gamma_n;

% Augmented state xi_k = [x_{p,k}; X_k; a_{k-1}] of dimension (2*nx + nu)
Psi = [Phi_p + Gamma_n * c.Dm * p.Cp,  Gamma_n * c.C,  Gamma_o;
       c.Bs * p.Cp,                    c.As,           zeros(nx, nu);
       c.Dm * p.Cp,                    c.C,            zeros(nu, nu)];

% Request matrix u_k = F_u * xi_k + eps_{u,k}
F_u = [c.Dm * p.Cp, c.C, zeros(nu, nu)];

% Perturbation matrix G_eta for eta_k = [eps_{u,k}; eps_{a,k}; e_{X,k}]
G_eta = [Gamma_n,        Gamma_n,  zeros(nx, nx);
         zeros(nx, nu),  c.L,      eye(nx);
         eye(nu),        eye(nu),  zeros(nu, nx)];

eigvals = eig(Psi);
rho = max(abs(eigvals));
alpha = -log(max(rho, 1e-15)) / Ts;

res = struct();
res.Ts = Ts;
res.Delta = Delta;
res.Delta_ratio = Delta / Ts;
res.Phi_p = Phi_p;
res.Gamma_n = Gamma_n;
res.Gamma_o = Gamma_o;
res.Psi = Psi;
res.F_u = F_u;
res.G_eta = G_eta;
res.rho = rho;
res.alpha = alpha;
res.is_stable = (rho < 1.0);

%% 2. Full-Horizon Componentwise Envelope B_xi(Ts, Delta) & Reverse Bit-Width Budget
n_xi = size(Psi, 1);
n_eta = size(G_eta, 2);

if rho < 0.9996
    xi0_bar = sc.exp4_xi0_bar;
    eta_bar = [sc.exp4_eps_u_bar; sc.exp4_eps_a_bar; sc.exp4_eX_bar];
    eps_u_bar = sc.exp4_eps_u_bar;

    S_eta = zeros(n_xi, n_eta);
    S_u_eta = zeros(nu, n_eta);
    sup_xi0 = zeros(n_xi, 1);
    sup_u0 = zeros(nu, 1);

    P_pow = eye(n_xi);
    max_iter = 10000;
    for k = 0:max_iter
        sup_xi0 = max(sup_xi0, abs(P_pow) * xi0_bar);
        sup_u0  = max(sup_u0,  abs(F_u * P_pow) * xi0_bar);
        S_eta   = S_eta   + abs(P_pow * G_eta);
        S_u_eta = S_u_eta + abs(F_u * P_pow * G_eta);
        P_pow = P_pow * Psi;
        if max(abs(P_pow(:))) < 1e-12
            break;
        end
    end

    B_xi = sup_xi0 + S_eta * eta_bar;
    B_u  = sup_u0  + S_u_eta * eta_bar + eps_u_bar;

    % Operands entering main matrix [X_k; m_k = C_p * x_{p,k}]
    B_X = B_xi(nx+1 : 2*nx);
    B_m = abs(p.Cp) * B_xi(1:nx);
    max_operand = max([B_X; B_m]);

    % l1 disturbance amplification gain from actuation error eps_a to main-matrix operands
    idx_eps_a = (nu + 1) : (2 * nu);
    S_X_epsa = S_eta(nx+1 : 2*nx, idx_eps_a);
    S_m_epsa = abs(p.Cp) * S_eta(1:nx, idx_eps_a);
    l1_gain_eps_a = max(sum([S_X_epsa; S_m_epsa], 2));
    l1_gain_u_eps_a = max(sum(S_u_eta(:, idx_eps_a), 2));

    % Operand bit exponent ell_v (Eq. modulus-bit-budget)
    ell_v_exact = log2(max_operand * 2^fp.lf);
    ell_v = ceil(ell_v_exact);

    % Conservative integer sufficient condition: floor(log2 p) >= ell_c + ell_v + ceil(log2 nd) + kappa + 2
    nd_bits = ceil(log2(p.nd));
    min_floor_log2_p = fp.ell_c + ell_v + nd_bits + fp.kappa + 2;
    % Exact Eq. (4) criterion with integer ell_v (paper Sec. 3.2):
    %   log2(p) > ell_c + ell_v + ceil(log2 nd) + kappa + 1 + log2(1 + 2^-kappa)
    min_log2_p_exact_int = fp.ell_c + ell_v + nd_bits + fp.kappa + 1 + log2(1 + 2^(-fp.kappa));
    % Continuous lower bound with real ell_v_exact
    min_log2_p_exact = fp.ell_c + ell_v_exact + nd_bits + fp.kappa + 1 + log2(1 + 2^(-fp.kappa));

    % Select smallest 32-bit pseudo-Mersenne prime under CONSERVATIVE integer rule
    nw_sel = NaN;
    prime_label = 'exceeds_table';
    for idx_p = 1:numel(fp.prime_table)
        if (fp.prime_table(idx_p).b - 1) >= min_floor_log2_p
            nw_sel = fp.prime_table(idx_p).nw;
            prime_label = fp.prime_table(idx_p).label;
            break;
        end
    end

    % Select smallest 32-bit pseudo-Mersenne prime under EXACT inequality Eq. (4)
    nw_exact_sel = NaN;
    prime_label_exact = 'exceeds_table';
    for idx_p = 1:numel(fp.prime_table)
        log2_p_cand = fp.prime_table(idx_p).b + log2(1.0 - fp.prime_table(idx_p).c * 2^(-fp.prime_table(idx_p).b));
        if log2_p_cand > min_log2_p_exact_int
            nw_exact_sel = fp.prime_table(idx_p).nw;
            prime_label_exact = fp.prime_table(idx_p).label;
            break;
        end
    end

    res.B_xi = B_xi;
    res.B_u = B_u;
    res.max_B_u = max(B_u);
    res.is_unsaturated = all(B_u < p.i_max);
    res.max_operand = max_operand;
    res.l1_gain_eps_a = l1_gain_eps_a;
    res.l1_gain_u_eps_a = l1_gain_u_eps_a;
    res.ell_v_exact = ell_v_exact;
    res.ell_v = ell_v;
    res.min_floor_log2_p = min_floor_log2_p;
    res.min_log2_p_exact_int = min_log2_p_exact_int;
    res.min_log2_p_exact = min_log2_p_exact;
    res.nw = nw_sel;
    res.nw_exact = nw_exact_sel;
    res.prime_label = prime_label;
    res.prime_label_exact = prime_label_exact;
else
    res.B_xi = NaN(n_xi, 1);
    res.B_u = NaN(nu, 1);
    res.max_B_u = NaN;
    res.is_unsaturated = false;
    res.max_operand = NaN;
    res.l1_gain_eps_a = NaN;
    res.l1_gain_u_eps_a = NaN;
    res.ell_v_exact = NaN;
    res.ell_v = NaN;
    res.min_floor_log2_p = NaN;
    res.min_log2_p_exact_int = NaN;
    res.min_log2_p_exact = NaN;
    res.nw = NaN;
    res.nw_exact = NaN;
    res.prime_label = 'unstable';
    res.prime_label_exact = 'unstable';
end

end
