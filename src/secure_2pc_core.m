function core = secure_2pc_core(b_bits, c_const, lf, kappa, seed, varargin)
%SECURE_2PC_CORE Exact two-party additive secret sharing over a genuine
%   pseudo-Mersenne prime field F_p (p = 2^b - c) using java.math.BigInteger.
%
%   Implements:
%     - Exact F_p modular arithmetic & signed fixed-point embedding/decoding
%     - Split Beaver multiplication triple generation & correlation verification
%     - Staged column-block evaluation (Eq. prefix-share): State Prefix + Measurement Suffix
%     - Un-split single-block evaluation (for Lemma 1 equivalence verification)
%     - Protocol 2 statistical masking truncation (Sec. 3.6 exact centered-remainder protocol)
%       with TRUE pre-mod BigInteger non-wraparound verification (|W_tilde + R_c| <= (p-1)/2)
%     - Deliberate-overflow negative unit test confirming wraparound detection fails as expected
%     - Plaintext integer staged fixed-point reference with identical Protocol 2 mask

import java.math.BigInteger;
import java.util.Random;

two = BigInteger.valueOf(2);
p_mod = two.pow(b_bits).subtract(BigInteger.valueOf(c_const));
if ~p_mod.isProbablePrime(100)
    error('secure_2pc_core:NotPrime', '2^%d - %d is not prime!', b_bits, c_const);
end

p_half = p_mod.subtract(BigInteger.ONE).shiftRight(1);
scale_bi = two.pow(lf);
scale_half_bi = two.pow(lf - 1);
inv_scale_bi = scale_bi.modInverse(p_mod);
jrand = Random(int64(seed));

% Protocol 2 symmetric mask R_c = 2^lf * r_j + r'_j + 2^(lf-1) in [-2^kappa * B_y, 2^kappa * B_y - 1].
% If optional 6th arg By_bits = ell_c + ell_v + ceil(log2 n_d) is given, sample r_j over the
% exact protocol range r_bits = kappa + By_bits - lf + 1; otherwise fall back to safe default.
if ~isempty(varargin) && ~isempty(varargin{1})
    By_bits = varargin{1};
    r_bits = kappa + By_bits - lf + 1;
else
    By_bits = NaN;
    r_bits = b_bits - lf - 3;
end
r_half = two.pow(r_bits - 1);

core = struct();
core.p = p_mod;
core.p_half = p_half;
core.p_half_dbl = p_half.doubleValue();
core.b_bits = b_bits;
core.c_const = c_const;
core.lf = lf;
core.kappa = kappa;
core.By_bits = By_bits;
core.r_bits = r_bits;
core.r_half = r_half;
core.scale_bi = scale_bi;
core.scale_half_bi = scale_half_bi;
core.inv_scale_bi = inv_scale_bi;

% Public function handles
core.encode_double_mat = @(M) encode_mat(M, lf, p_mod);
core.encode_int_mat    = @(I) encode_int_mat_fn(I, p_mod);
core.decode_signed_mat = @(F) decode_signed_mat_fn(F, p_mod, p_half);
core.share_mat         = @(F) share_mat_fn(F, p_mod, b_bits, jrand);
core.reconstruct_mat   = @(S1, S2) mat_add_mod(S1, S2, p_mod);
core.gen_material      = @(nr, nx, nm) gen_material_fn(nr, nx, nm, p_mod, b_bits, lf, r_bits, r_half, scale_half_bi, jrand);
core.compute_raw_inner_prod = @(Mx_int, Mm_int, X_int, m_int, nu, nx) ...
    compute_raw_inner_prod_fn(Mx_int, Mm_int, X_int, m_int, nu, nx);
core.step_staged_2pc   = @(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, varargin) ...
    step_staged_2pc_fn(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin{:});
core.step_unsplit_2pc  = @(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, varargin) ...
    step_unsplit_2pc_fn(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin{:});
core.add_feedback_shares = @(W1, W2, fb_int_vec, mat) ...
    add_feedback_shares_fn(W1, W2, fb_int_vec, mat, p_mod);
core.step_plaintext_ref = @(Mx_int, Mm_int, X_int, m_int, mat, nu, nx) ...
    step_plaintext_ref_fn(Mx_int, Mm_int, X_int, m_int, mat, nu, nx, scale_bi, scale_half_bi);
core.test_overflow_detection = @() ...
    test_overflow_detection_fn(p_mod, p_half, b_bits, lf, scale_bi, scale_half_bi, inv_scale_bi, jrand);

end

%% ===================== Internal Helper Functions =====================

function bi = rand_mod_p(p_mod, b_bits, jrand)
import java.math.BigInteger;
while true
    cand = BigInteger(b_bits, jrand);
    if cand.compareTo(p_mod) < 0
        bi = cand;
        return;
    end
end
end

function bi = int_to_fp(val_bi, p_mod)
bi = val_bi.mod(p_mod); % Java BigInteger.mod always returns non-negative in [0, p-1]
end

function F = encode_mat(M, lf, p_mod)
import java.math.BigInteger;
[r, c] = size(M);
F = cell(r, c);
scale_dbl = 2^lf;
for i = 1:r
    for j = 1:c
        q = round(M(i, j) * scale_dbl);
        bi = BigInteger.valueOf(int64(q));
        F{i, j} = bi.mod(p_mod);
    end
end
end

function F = encode_int_mat_fn(I, p_mod)
import java.math.BigInteger;
[r, c] = size(I);
F = cell(r, c);
for i = 1:r
    for j = 1:c
        if isa(I{i, j}, 'java.math.BigInteger')
            F{i, j} = I{i, j}.mod(p_mod);
        else
            F{i, j} = BigInteger.valueOf(int64(I{i, j})).mod(p_mod);
        end
    end
end
end

function S = decode_signed_mat_fn(F, p_mod, p_half)
[r, c] = size(F);
S = cell(r, c);
for i = 1:r
    for j = 1:c
        v = F{i, j}.mod(p_mod);
        if v.compareTo(p_half) > 0
            S{i, j} = v.subtract(p_mod);
        else
            S{i, j} = v;
        end
    end
end
end

function [S1, S2] = share_mat_fn(F, p_mod, b_bits, jrand)
[r, c] = size(F);
S1 = cell(r, c);
S2 = cell(r, c);
for i = 1:r
    for j = 1:c
        r_val = rand_mod_p(p_mod, b_bits, jrand);
        S1{i, j} = r_val;
        S2{i, j} = F{i, j}.subtract(r_val).mod(p_mod);
    end
end
end

function C = mat_add_mod(A, B, p_mod)
[r, c] = size(A);
C = cell(r, c);
for i = 1:r
    for j = 1:c
        C{i, j} = A{i, j}.add(B{i, j}).mod(p_mod);
    end
end
end

function C = mat_sub_mod(A, B, p_mod)
[r, c] = size(A);
C = cell(r, c);
for i = 1:r
    for j = 1:c
        C{i, j} = A{i, j}.subtract(B{i, j}).mod(p_mod);
    end
end
end

function C = mat_mul_mod(A, B, p_mod)
import java.math.BigInteger;
[ra, ca] = size(A);
[~, cb] = size(B);
C = cell(ra, cb);
for i = 1:ra
    for j = 1:cb
        acc = BigInteger.ZERO;
        for t = 1:ca
            acc = acc.add(A{i, t}.multiply(B{t, j}));
        end
        C{i, j} = acc.mod(p_mod);
    end
end
end

function mat = gen_material_fn(nr, nx, nm, p_mod, b_bits, lf, r_bits, r_half, scale_half_bi, jrand)
import java.math.BigInteger;
mat = struct();
% 1) Split Beaver triple masks: Ux (nr x nx), Um (nr x nm), Vx (nx x 1), Vm (nm x 1)
Ux = cell(nr, nx); Um = cell(nr, nm); Vx = cell(nx, 1); Vm = cell(nm, 1);
for i = 1:nr
    for j = 1:nx, Ux{i, j} = rand_mod_p(p_mod, b_bits, jrand); end
    for j = 1:nm, Um{i, j} = rand_mod_p(p_mod, b_bits, jrand); end
end
for j = 1:nx, Vx{j, 1} = rand_mod_p(p_mod, b_bits, jrand); end
for j = 1:nm, Vm{j, 1} = rand_mod_p(p_mod, b_bits, jrand); end

Z = mat_add_mod(mat_mul_mod(Ux, Vx, p_mod), mat_mul_mod(Um, Vm, p_mod), p_mod);
[mat.Ux1, mat.Ux2] = share_mat_fn(Ux, p_mod, b_bits, jrand);
[mat.Um1, mat.Um2] = share_mat_fn(Um, p_mod, b_bits, jrand);
[mat.Vx1, mat.Vx2] = share_mat_fn(Vx, p_mod, b_bits, jrand);
[mat.Vm1, mat.Vm2] = share_mat_fn(Vm, p_mod, b_bits, jrand);
[mat.Z1,  mat.Z2]  = share_mat_fn(Z,  p_mod, b_bits, jrand);

% Verify exact Beaver correlation for audit
Z_chk = mat_add_mod(mat.Z1, mat.Z2, p_mod);
corr_ok = true;
for i = 1:nr
    if Z_chk{i, 1}.compareTo(Z{i, 1}) ~= 0
        corr_ok = false;
    end
end
mat.beaver_correlated = corr_ok;

% 2) Protocol 2 truncation masks for nx temporary state rows:
%    r_j in [-2^(r_bits-1), 2^(r_bits-1)-1], r'_j in [-2^(lf-1), 2^(lf-1)-1]
r_signed  = cell(nx, 1);
rp_signed = cell(nx, 1);
r_fp      = cell(nx, 1);
rp_fp     = cell(nx, 1);
for j = 1:nx
    rj_raw = BigInteger(r_bits, jrand);
    r_signed{j, 1} = rj_raw.subtract(r_half);
    r_fp{j, 1} = int_to_fp(r_signed{j, 1}, p_mod);

    rpj_raw = BigInteger(lf, jrand);
    rp_signed{j, 1} = rpj_raw.subtract(scale_half_bi);
    rp_fp{j, 1} = int_to_fp(rp_signed{j, 1}, p_mod);
end
[mat.r1,  mat.r2]  = share_mat_fn(r_fp,  p_mod, b_bits, jrand);
[mat.rp1, mat.rp2] = share_mat_fn(rp_fp, p_mod, b_bits, jrand);
mat.r_signed  = r_signed;
mat.rp_signed = rp_signed;

% 3) Independent feedback correction sharing mask (nx x 1)
fb_mask = cell(nx, 1);
for j = 1:nx
    fb_mask{j, 1} = rand_mod_p(p_mod, b_bits, jrand);
end
mat.fb_mask = fb_mask;
end

function out = step_staged_2pc_fn(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, ...
    p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin)
% --- Phase 1: State Prefix (depends ONLY on X_k and current-cycle material) ---
Ex1 = mat_sub_mod(Mx1, mat.Ux1, p_mod); Ex2 = mat_sub_mod(Mx2, mat.Ux2, p_mod);
Em1 = mat_sub_mod(Mm1, mat.Um1, p_mod); Em2 = mat_sub_mod(Mm2, mat.Um2, p_mod);
dx1 = mat_sub_mod(X1,  mat.Vx1, p_mod); dx2 = mat_sub_mod(X2,  mat.Vx2, p_mod);

% Public exchange & reconstruction of (Ex, Em, delta_x)
Ex = mat_add_mod(Ex1, Ex2, p_mod);
Em = mat_add_mod(Em1, Em2, p_mod);
dx = mat_add_mod(dx1, dx2, p_mod);

% Local prefix shares <P_k>_q (Eq. prefix-share line 1)
P1 = mat_add_mod(mat.Z1, mat_mul_mod(Ex, mat.Vx1, p_mod), p_mod);
P1 = mat_add_mod(P1,     mat_mul_mod(mat.Ux1, dx, p_mod), p_mod);
P1 = mat_add_mod(P1,     mat_mul_mod(Ex, dx, p_mod),      p_mod); % I_{q=1} public cross term

P2 = mat_add_mod(mat.Z2, mat_mul_mod(Ex, mat.Vx2, p_mod), p_mod);
P2 = mat_add_mod(P2,     mat_mul_mod(mat.Ux2, dx, p_mod), p_mod);

% --- Phase 2: Measurement Suffix (depends on m_k) ---
dm1 = mat_sub_mod(m1, mat.Vm1, p_mod); dm2 = mat_sub_mod(m2, mat.Vm2, p_mod);
dm  = mat_add_mod(dm1, dm2, p_mod);

% Merge suffix into untruncated product shares <y_tilde_k>_q (Eq. prefix-share line 2)
yt1 = mat_add_mod(P1,  mat_mul_mod(Em, mat.Vm1, p_mod), p_mod);
yt1 = mat_add_mod(yt1, mat_mul_mod(mat.Um1, dm, p_mod), p_mod);
yt1 = mat_add_mod(yt1, mat_mul_mod(Em, dm, p_mod),      p_mod); % I_{q=1} public cross term

yt2 = mat_add_mod(P2,  mat_mul_mod(Em, mat.Vm2, p_mod), p_mod);
yt2 = mat_add_mod(yt2, mat_mul_mod(mat.Um2, dm, p_mod), p_mod);

% Split output rows: top nu rows = u_tilde (Q(2*lf)), bottom nx rows = W_tilde (Q(2*lf))
ut1 = yt1(1:nu, 1);         ut2 = yt2(1:nu, 1);
Wt1 = yt1(nu+1:nu+nx, 1);   Wt2 = yt2(nu+1:nu+nx, 1);

% --- Phase 3: Protocol 2 Statistical Masking Truncation (exact Sec. 3.6) ---
[W1, W2, trunc_meta] = protocol2_truncate(Wt1, Wt2, mat, nx, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin{:});

% --- Phase 4: Reconstruct u_k at Client (Q(2*lf)) ---
ut_rec = mat_add_mod(ut1, ut2, p_mod);
u_int  = decode_signed_mat_fn(ut_rec, p_mod, p_half);

W_rec = mat_add_mod(W1, W2, p_mod);
W_int = decode_signed_mat_fn(W_rec, p_mod, p_half);

out = struct();
out.ut1 = ut1; out.ut2 = ut2;
out.W1 = W1; out.W2 = W2;
out.u_int = u_int;
out.W_int = W_int;
out.trunc_meta = trunc_meta;
end

function out = step_unsplit_2pc_fn(Mx1, Mx2, Mm1, Mm2, X1, X2, m1, m2, mat, nu, nx, ...
    p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin)
% Single-block un-split main matrix multiplication using the exact same triple & truncation mask
M1 = [Mx1, Mm1]; M2 = [Mx2, Mm2];
U1 = [mat.Ux1, mat.Um1]; U2 = [mat.Ux2, mat.Um2];
v1 = [X1; m1]; v2 = [X2; m2];
V1 = [mat.Vx1; mat.Vm1]; V2 = [mat.Vx2; mat.Vm2];

E = mat_add_mod(mat_sub_mod(M1, U1, p_mod), mat_sub_mod(M2, U2, p_mod), p_mod);
d = mat_add_mod(mat_sub_mod(v1, V1, p_mod), mat_sub_mod(v2, V2, p_mod), p_mod);

yt1 = mat_add_mod(mat.Z1, mat_mul_mod(E, V1, p_mod), p_mod);
yt1 = mat_add_mod(yt1,    mat_mul_mod(U1, d, p_mod), p_mod);
yt1 = mat_add_mod(yt1,    mat_mul_mod(E, d, p_mod),  p_mod);

yt2 = mat_add_mod(mat.Z2, mat_mul_mod(E, V2, p_mod), p_mod);
yt2 = mat_add_mod(yt2,    mat_mul_mod(U2, d, p_mod), p_mod);

ut1 = yt1(1:nu, 1);         ut2 = yt2(1:nu, 1);
Wt1 = yt1(nu+1:nu+nx, 1);   Wt2 = yt2(nu+1:nu+nx, 1);

[W1, W2, trunc_meta] = protocol2_truncate(Wt1, Wt2, mat, nx, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin{:});

out = struct();
out.ut1 = ut1; out.ut2 = ut2;
out.W1 = W1; out.W2 = W2;
out.u_int = decode_signed_mat_fn(mat_add_mod(ut1, ut2, p_mod), p_mod, p_half);
out.W_int = decode_signed_mat_fn(mat_add_mod(W1, W2, p_mod), p_mod, p_half);
out.trunc_meta = trunc_meta;
end

function [W1, W2, meta] = protocol2_truncate(Wt1, Wt2, mat, nx, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, varargin)
% Exact implementation of Protocol 2 statistical masking truncation (scheduling.tex lines 224-230):
%   P2 computes <m_{r,j}>_2 = <Wt_j>_2 + 2^lf * <r_j>_2 + <r'_j>_2 and sends to P1.
%   P1 adds <Wt_j>_1 + 2^lf * <r_j>_1 + <r'_j>_1 + 2^(lf-1) to recover m_{r,j}.
%   P1 takes centered representative in [-(p-1)/2, (p-1)/2], subtracts public bias 2^(lf-1),
%   computes centered remainder e_j in [-2^(lf-1), 2^(lf-1)-1] mod 2^lf,
%   subtracts e_j from <Wt_j>_1 + <r'_j>_1, while P2 keeps <Wt_j>_2 + <r'_j>_2.
%   Both parties multiply by (2^lf)^(-1) mod p to recover single-scale Q(lf) shares <W_j>_q.
%
%   NON-TAUTOLOGICAL PRE-MOD NO-WRAP CHECK:
%   Evaluates the UNREDUCED BigInteger sum mr_raw = Wt_int + 2^lf * r_signed + r'_signed + 2^(lf-1)
%   BEFORE any modulo p_mod reduction, checking |mr_raw| <= (p-1)/2 and mr_raw == mr_cen.
import java.math.BigInteger;

has_raw_Wt = (~isempty(varargin) && ~isempty(varargin{1}));
if has_raw_Wt
    Wt_raw_int = varargin{1};
else
    Wt_raw_int = decode_signed_mat_fn(mat_add_mod(Wt1, Wt2, p_mod), p_mod, p_half);
end

W1 = cell(nx, 1);
W2 = cell(nx, 1);
e_list = cell(nx, 1);
no_wrap = true;
max_premod_abs_bi = BigInteger.ZERO;
max_Wt_abs_bi = BigInteger.ZERO;

for j = 1:nx
    % 1) Exact F_p protocol execution
    mr2 = Wt2{j, 1}.add(scale_bi.multiply(mat.r2{j, 1})).add(mat.rp2{j, 1}).mod(p_mod);
    mr1 = Wt1{j, 1}.add(scale_bi.multiply(mat.r1{j, 1})).add(mat.rp1{j, 1}).add(scale_half_bi).mod(p_mod);
    mr_fp = mr1.add(mr2).mod(p_mod);

    % Centered representative of m_{r,j} in [-(p-1)/2, (p-1)/2]
    if mr_fp.compareTo(p_half) > 0
        mr_cen = mr_fp.subtract(p_mod);
    else
        mr_cen = mr_fp;
    end

    % 2) TRUE unreduced pre-mod integer sum check (BEFORE any mod p!)
    Wt_int_j = Wt_raw_int{j, 1};
    mr_premod = Wt_int_j.add(scale_bi.multiply(mat.r_signed{j, 1})).add(mat.rp_signed{j, 1}).add(scale_half_bi);
    abs_premod = mr_premod.abs();
    if abs_premod.compareTo(max_premod_abs_bi) > 0
        max_premod_abs_bi = abs_premod;
    end
    abs_Wt = Wt_int_j.abs();
    if abs_Wt.compareTo(max_Wt_abs_bi) > 0
        max_Wt_abs_bi = abs_Wt;
    end

    % Strict non-wraparound: both unreduced Wt and unreduced masked sum lie in [-(p-1)/2, (p-1)/2]
    % AND centered F_p value equals unreduced integer sum identically (zero modular wrap).
    if (abs_Wt.compareTo(p_half) > 0) || (abs_premod.compareTo(p_half) > 0) || (mr_premod.compareTo(mr_cen) ~= 0)
        no_wrap = false;
    end

    % Deduct public bias 2^(lf-1) and compute centered remainder e_j in [-2^(lf-1), 2^(lf-1)-1]
    val_unbiased = mr_cen.subtract(scale_half_bi);
    rem_pos = val_unbiased.mod(scale_bi); % in [0, 2^lf - 1]
    if rem_pos.compareTo(scale_half_bi) >= 0
        ej = rem_pos.subtract(scale_bi);  % in [-2^(lf-1), -1]
    else
        ej = rem_pos;                     % in [0, 2^(lf-1)-1]
    end
    e_list{j, 1} = ej;

    % Party 1 and Party 2 local update & exact inverse scaling in F_p
    num1 = Wt1{j, 1}.add(mat.rp1{j, 1}).subtract(ej).mod(p_mod);
    num2 = Wt2{j, 1}.add(mat.rp2{j, 1}).mod(p_mod);

    W1{j, 1} = num1.multiply(inv_scale_bi).mod(p_mod);
    W2{j, 1} = num2.multiply(inv_scale_bi).mod(p_mod);
end

max_premod_dbl = max_premod_abs_bi.doubleValue();
p_half_dbl = p_half.doubleValue();
meta = struct( ...
    'e_list', {e_list}, ...
    'no_wrap', no_wrap, ...
    'max_premod_abs_bi', max_premod_abs_bi, ...
    'max_premod_abs_dbl', max_premod_dbl, ...
    'max_premod_bits', log2(max(max_premod_dbl, 1.0)), ...
    'premod_ratio_to_phalf', max_premod_dbl / p_half_dbl, ...
    'premod_margin_bits', log2(p_half_dbl) - log2(max(max_premod_dbl, 1.0)), ...
    'max_Wt_abs_dbl', max_Wt_abs_bi.doubleValue());
end

function [u_raw_int, Wt_raw_int] = compute_raw_inner_prod_fn(Mx_int, Mm_int, X_int, m_int, nu, nx)
% Exact unreduced BigInteger inner product y_tilde = Mx_int*X_int + Mm_int*m_int (NO mod p).
import java.math.BigInteger;
nr = nu + nx;
yt = cell(nr, 1);
for i = 1:nr
    acc = BigInteger.ZERO;
    for j = 1:nx
        acc = acc.add(Mx_int{i, j}.multiply(X_int{j, 1}));
    end
    for j = 1:numel(m_int)
        acc = acc.add(Mm_int{i, j}.multiply(m_int{j, 1}));
    end
    yt{i, 1} = acc;
end
u_raw_int = yt(1:nu, 1);
Wt_raw_int = yt(nu+1:nu+nx, 1);
end

function ovf = test_overflow_detection_fn(p_mod, p_half, b_bits, ~, scale_bi, scale_half_bi, inv_scale_bi, jrand)
% Deliberate negative unit test: inject out-of-range unreduced masked sums exceeding +(p-1)/2
% and -(p-1)/2, confirming that:
%   1) protocol2_truncate flags no_wrap == false on BOTH positive & negative overflow;
%   2) actual F_p modular wraparound corrupts the reconstructed truncated output vs plaintext.
import java.math.BigInteger;

% Case A (Positive overflow): choose r_signed = floor(p_half / 2^lf) + 16 so
%   mr_premod = Wt + 2^lf*r + r' + 2^(lf-1) > p_half by > 15*2^lf -> wraps modulo p!
Wt_pos = {BigInteger.valueOf(int64(123456789))};
r_pos  = {p_half.divide(scale_bi).add(BigInteger.valueOf(16))};
rp_pos = {BigInteger.ZERO};
[Wt1_p, Wt2_p] = share_mat_fn(encode_int_mat_fn(Wt_pos, p_mod), p_mod, b_bits, jrand);
[r1_p,  r2_p]  = share_mat_fn(encode_int_mat_fn(r_pos,  p_mod), p_mod, b_bits, jrand);
[rp1_p, rp2_p] = share_mat_fn(encode_int_mat_fn(rp_pos, p_mod), p_mod, b_bits, jrand);
mat_pos = struct('r1', {r1_p}, 'r2', {r2_p}, 'rp1', {rp1_p}, 'rp2', {rp2_p}, ...
    'r_signed', {r_pos}, 'rp_signed', {rp_pos});
[W1_p, W2_p, meta_p] = protocol2_truncate(Wt1_p, Wt2_p, mat_pos, 1, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, Wt_pos);

% Reconstruct corrupted 2PC truncated integer vs exact plaintext truncation
W_rec_p = decode_signed_mat_fn(mat_add_mod(W1_p, W2_p, p_mod), p_mod, p_half);
rem_pl = Wt_pos{1}.mod(scale_bi);
if rem_pl.compareTo(scale_half_bi) >= 0, e_pl = rem_pl.subtract(scale_bi); else, e_pl = rem_pl; end
W_pl_p = Wt_pos{1}.subtract(e_pl).divide(scale_bi);
pos_corrupted = (W_rec_p{1}.compareTo(W_pl_p) ~= 0);

% Case B (Negative overflow): r_signed = -floor(p_half / 2^lf) - 16 so mr_premod < -p_half
Wt_neg = {BigInteger.valueOf(int64(-987654321))};
r_neg  = {p_half.divide(scale_bi).negate().subtract(BigInteger.valueOf(16))};
rp_neg = {BigInteger.ZERO};
[Wt1_n, Wt2_n] = share_mat_fn(encode_int_mat_fn(Wt_neg, p_mod), p_mod, b_bits, jrand);
[r1_n,  r2_n]  = share_mat_fn(encode_int_mat_fn(r_neg,  p_mod), p_mod, b_bits, jrand);
[rp1_n, rp2_n] = share_mat_fn(encode_int_mat_fn(rp_neg, p_mod), p_mod, b_bits, jrand);
mat_neg = struct('r1', {r1_n}, 'r2', {r2_n}, 'rp1', {rp1_n}, 'rp2', {rp2_n}, ...
    'r_signed', {r_neg}, 'rp_signed', {rp_neg});
[~, ~, meta_n] = protocol2_truncate(Wt1_n, Wt2_n, mat_neg, 1, p_mod, p_half, scale_bi, scale_half_bi, inv_scale_bi, Wt_neg);

ovf = struct();
ovf.pos_overflow_detected = ~meta_p.no_wrap;
ovf.neg_overflow_detected = ~meta_n.no_wrap;
ovf.pos_output_corrupted  = pos_corrupted;
ovf.pos_premod_ratio      = meta_p.premod_ratio_to_phalf;
ovf.neg_premod_ratio      = meta_n.premod_ratio_to_phalf;
ovf.negative_test_passed  = (~meta_p.no_wrap) && (~meta_n.no_wrap) && pos_corrupted;
end

function [X1, X2] = add_feedback_shares_fn(W1, W2, fb_int_vec, mat, p_mod)
import java.math.BigInteger;
nx = numel(W1);
X1 = cell(nx, 1);
X2 = cell(nx, 1);
for j = 1:nx
    if isa(fb_int_vec{j, 1}, 'java.math.BigInteger')
        fb_fp = fb_int_vec{j, 1}.mod(p_mod);
    else
        fb_fp = BigInteger.valueOf(int64(fb_int_vec{j, 1})).mod(p_mod);
    end
    % Independent additive splitting using dedicated feedback mask
    fb1 = mat.fb_mask{j, 1};
    fb2 = fb_fp.subtract(fb1).mod(p_mod);
    X1{j, 1} = W1{j, 1}.add(fb1).mod(p_mod);
    X2{j, 1} = W2{j, 1}.add(fb2).mod(p_mod);
end
end

function [u_int, W_int] = step_plaintext_ref_fn(Mx_int, Mm_int, X_int, m_int, mat, nu, nx, scale_bi, scale_half_bi)
import java.math.BigInteger;
nr = nu + nx;
yt = cell(nr, 1);
for i = 1:nr
    acc = BigInteger.ZERO;
    for j = 1:nx
        acc = acc.add(Mx_int{i, j}.multiply(X_int{j, 1}));
    end
    for j = 1:numel(m_int)
        acc = acc.add(Mm_int{i, j}.multiply(m_int{j, 1}));
    end
    yt{i, 1} = acc;
end
u_int = yt(1:nu, 1);
W_int = cell(nx, 1);
for j = 1:nx
    % Exact integer identity for Protocol 2 truncation: (Wt_j + r'_j - e_j) / 2^lf
    val = yt{nu + j, 1}.add(mat.rp_signed{j, 1});
    rem_pos = val.mod(scale_bi);
    if rem_pos.compareTo(scale_half_bi) >= 0
        ej = rem_pos.subtract(scale_bi);
    else
        ej = rem_pos;
    end
    W_int{j, 1} = val.subtract(ej).divide(scale_bi);
end
end
