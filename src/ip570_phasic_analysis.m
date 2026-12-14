function res = ip570_phasic_analysis(cfg, Ts, Delta, lf_override, eps_a_override, tol_override)
%IP570_PHASIC_ANALYSIS Exact reduced-order 7-state phasic actuation discretization
%   (Eq. delayed-plant to Eq. state-envelope) and reverse modulus bit-width check
%   for the authentic WHEELTEC IP570 Profile 52 controller.
%
%   Because the frozen 3rd-order controller state X_k = [z_v; z_w; a_{k-1}] already
%   explicitly stores the previous applied voltage a_{k-1} in component X_{k,3},
%   the minimal-dimension augmented closed-loop state is xi_k = [x_{p,k}; X_k] in R^7
%   (matching Chapter 3 Sec. 3.6.1 & Chapter 4 Table tab:timing-control).

import java.math.BigInteger;

p  = cfg.plant;
c  = cfg.ctrl;
fp = cfg.fp;
sc = cfg.scenario;

if nargin < 4 || isempty(lf_override)
    lf = fp.lf_tight;
else
    lf = lf_override;
end
if nargin < 5 || isempty(eps_a_override)
    eps_a_v = sc.eps_a_ripple_v;
else
    eps_a_v = eps_a_override;
end
if nargin < 6 || isempty(tol_override)
    pow_tol = 1e-11;
    max_k   = 22000;
else
    pow_tol = tol_override;
    max_k   = 8000;
end

%% 1. Exact ZOH Phasic Discretization: [0, Delta) holds a_{k-1}, [Delta, Ts) holds a_k
gen = zeros(p.n_phys + p.nu);
gen(1:p.n_phys, 1:p.n_phys) = p.Ac;
gen(1:p.n_phys, p.n_phys + 1) = p.Bc;

F_tot = expm(gen * Ts);
Phi_p = F_tot(1:p.n_phys, 1:p.n_phys);
Gamma_tot = F_tot(1:p.n_phys, p.n_phys + 1);

if Delta < Ts
    F_new = expm(gen * (Ts - Delta));
    Gamma_n = F_new(1:p.n_phys, p.n_phys + 1);
else
    Gamma_n = zeros(p.n_phys, p.nu);
end
Gamma_o = Gamma_tot - Gamma_n;

% Minimal 7-state augmented closed-loop matrix Psi(Ts, Delta):
%   x_{p,k+1} = (Phi_p + Gamma_n*Dm*Cp)*x_{p,k} + (Gamma_n*C + Gamma_o*e3')*X_k
%   X_{k+1}   = Bs*Cp*x_{p,k} + As*X_k
e3 = [0.0, 0.0, 1.0];
Psi = [Phi_p + Gamma_n * c.Dm * p.Cp,  Gamma_n * c.C + Gamma_o * e3; ...
       c.Bs * p.Cp,                    c.As];

% Pre-saturation request map u_k = F_u * xi_k + eps_{u,k}
F_u = [c.Dm * p.Cp, c.C];

% Disturbance matrix G_eta for eta_k = [eps_{u,k}; eps_{a,k}; e_{X,k}] in R^5
G_eta = [Gamma_n,        Gamma_n,  zeros(p.n_phys, p.nx); ...
         zeros(p.nx, 1), c.L,      eye(p.nx)];

eigvals = eig(Psi);
rho = max(abs(eigvals));
alpha = -log(max(rho, 1e-15)) / Ts;

res = struct();
res.Ts          = Ts;
res.Delta       = Delta;
res.Delta_ratio = Delta / Ts;
res.Phi_p       = Phi_p;
res.Gamma_n     = Gamma_n;
res.Gamma_o     = Gamma_o;
res.Psi         = Psi;
res.F_u         = F_u;
res.G_eta       = G_eta;
res.rho         = rho;
res.alpha       = alpha;
res.is_stable   = (rho < 1.0);
res.lf          = lf;

%% 2. Full-Horizon Componentwise Envelope B_xi(Ts, Delta) & Reverse Bit-Width Budget
n_xi  = size(Psi, 1);
n_eta = size(G_eta, 2);

if rho < 0.9998
    % Exact nominal initial augmented state xi_0 = [x0; z0] matching run_vendor_fixed.py
    x0 = sc.x0_nominal;
    z0 = [x0([2, 4]) - c.J * x0([1, 3]); 0.0];
    xi0 = [x0; z0];

    eps_u_bar = 2^(-2 * lf);
    eX_bar    = 1.5 * 2^(-lf) * ones(p.nx, 1);
    eta_bar   = [eps_u_bar; eps_a_v; eX_bar];

    S_eta   = zeros(n_xi, n_eta);
    S_u_eta = zeros(p.nu, n_eta);
    sup_xi0 = zeros(n_xi, 1);
    sup_u0  = zeros(p.nu, 1);

    P_pow = eye(n_xi);
    for k = 0:max_k
        sup_xi0 = max(sup_xi0, abs(P_pow * xi0));
        sup_u0  = max(sup_u0,  abs(F_u * P_pow * xi0));
        S_eta   = S_eta   + abs(P_pow * G_eta);
        S_u_eta = S_u_eta + abs(F_u * P_pow * G_eta);
        P_pow   = P_pow * Psi;
        if max(abs(P_pow(:))) < pow_tol
            break;
        end
    end

    B_xi = sup_xi0 + S_eta * eta_bar;
    B_u  = sup_u0  + S_u_eta * eta_bar + eps_u_bar;

    % Operands entering main matrix M_main = [Mx, Mm]: [X_k; m_k = Cp*x_{p,k}]
    B_X = B_xi(p.n_phys + 1 : end);
    B_m = abs(p.Cp) * B_xi(1:p.n_phys);
    max_operand = max([B_X; B_m]);

    % l1 disturbance amplification gains (reproduces Ch. 4: 5.622 -> 156.03!)
    l1_u_eps_a = S_u_eta(1, 2);
    l1_u_eX    = sum(S_u_eta(1, 3:5));
    S_op_eps_a = [S_eta(p.n_phys + 1 : end, 2); abs(p.Cp) * S_eta(1:p.n_phys, 2)];
    l1_op_eps_a = max(S_op_eps_a);

    % Bit-width budget (Eq. modulus-bit-budget & Eq. modulus-bit-suff)
    ell_c       = ceil(log2(fp.max_coeff * 2^lf));
    ell_v_exact = log2(max_operand * 2^lf);
    ell_v       = ceil(ell_v_exact);
    nd_bits     = ceil(log2(p.nd)); % ceil(log2 5) = 3

    min_floor_log2_p     = ell_c + ell_v + nd_bits + fp.kappa + 2;
    min_log2_p_exact_int = ell_c + ell_v + nd_bits + fp.kappa + 1 + log2(1 + 2^(-fp.kappa));
    min_log2_p_exact     = ell_c + ell_v_exact + nd_bits + fp.kappa + 1 + log2(1 + 2^(-fp.kappa));

    % Select smallest prime in candidate directory b = 32*n_w - 1 (Conservative)
    nw_cons = NaN;
    prime_cons = 'exceeds_table';
    for idx_p = 1:numel(fp.prime_table)
        if (fp.prime_table(idx_p).b - 1) >= min_floor_log2_p
            nw_cons    = fp.prime_table(idx_p).nw;
            prime_cons = fp.prime_table(idx_p).label;
            break;
        end
    end

    % Exact BigInteger check of (p - 1) >= 2 * (2^kappa + 1) * 2^(ell_c + ell_v + nd_bits)
    two_bi       = BigInteger.valueOf(2);
    By_int_bi    = two_bi.pow(ell_c + ell_v + nd_bits);
    rhs_exact_bi = two_bi.pow(fp.kappa).add(BigInteger.ONE).multiply(By_int_bi).shiftLeft(1);
    nw_exact     = NaN;
    prime_exact  = 'exceeds_table';
    for idx_p = 1:numel(fp.prime_table)
        p_cand_bi = two_bi.pow(fp.prime_table(idx_p).b).subtract(BigInteger.valueOf(fp.prime_table(idx_p).c));
        if p_cand_bi.subtract(BigInteger.ONE).compareTo(rhs_exact_bi) >= 0
            nw_exact    = fp.prime_table(idx_p).nw;
            prime_exact = fp.prime_table(idx_p).label;
            break;
        end
    end

    res.B_xi                 = B_xi;
    res.B_u                  = B_u;
    res.max_B_u              = max(B_u);
    res.is_unsaturated       = all(B_u < p.u_max);
    res.max_operand          = max_operand;
    res.l1_u_eps_a           = l1_u_eps_a;
    res.l1_u_eX              = l1_u_eX;
    res.l1_op_eps_a          = l1_op_eps_a;
    res.ell_c                = ell_c;
    res.ell_v_exact          = ell_v_exact;
    res.ell_v                = ell_v;
    res.By_bits              = ell_c + ell_v + nd_bits;
    res.min_floor_log2_p     = min_floor_log2_p;
    res.min_log2_p_exact_int = min_log2_p_exact_int;
    res.min_log2_p_exact     = min_log2_p_exact;
    res.nw                   = nw_cons;
    res.nw_exact             = nw_exact;
    res.prime_label          = prime_cons;
    res.prime_label_exact    = prime_exact;
else
    res.B_xi                 = NaN(n_xi, 1);
    res.B_u                  = NaN(p.nu, 1);
    res.max_B_u              = NaN;
    res.is_unsaturated       = false;
    res.max_operand          = NaN;
    res.l1_u_eps_a           = NaN;
    res.l1_u_eX              = NaN;
    res.l1_op_eps_a          = NaN;
    res.ell_c                = NaN;
    res.ell_v_exact          = NaN;
    res.ell_v                = NaN;
    res.By_bits              = NaN;
    res.min_floor_log2_p     = NaN;
    res.min_log2_p_exact_int = NaN;
    res.min_log2_p_exact     = NaN;
    res.nw                   = NaN;
    res.nw_exact             = NaN;
    res.prime_label          = 'unstable';
    res.prime_label_exact    = 'unstable';
end

end
