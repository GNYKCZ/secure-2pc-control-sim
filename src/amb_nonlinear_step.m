function [x_next, crashed, t_crash_rel] = amb_nonlinear_step(x0, a_prev, a_curr, Ts, Delta, dt, p)
%AMB_NONLINEAR_STEP High-accuracy RK4 integration of the nonlinear 2-DOF AMB
%   over one sampling period [0, Ts] with phasic actuation switch at Delta.
%
%   State x = [x; x_dot; y; y_dot] (mm, mm/s), inputs a = [i_x; i_y] (A).
%   Touchdown crash occurs whenever |x| >= r_back or |y| >= r_back.

x = x0(:);
crashed = false;
t_crash_rel = NaN;

n1 = round(Delta / dt);
n2 = round((Ts - Delta) / dt);

for s = 1:n1
    x = rk4_step(x, a_prev, dt, p);
    if max(abs([x(1), x(3)])) >= p.r_back
        crashed = true;
        t_crash_rel = s * dt;
        x([1, 3]) = max(-p.r_back, min(p.r_back, x([1, 3])));
        x([2, 4]) = 0;
        x_next = x;
        return;
    end
end

for s = 1:n2
    x = rk4_step(x, a_curr, dt, p);
    if max(abs([x(1), x(3)])) >= p.r_back
        crashed = true;
        t_crash_rel = Delta + s * dt;
        x([1, 3]) = max(-p.r_back, min(p.r_back, x([1, 3])));
        x([2, 4]) = 0;
        x_next = x;
        return;
    end
end

x_next = x;
end

function xn = rk4_step(x, a, dt, p)
k1 = amb_ode(x, a, p);
k2 = amb_ode(x + 0.5 * dt * k1, a, p);
k3 = amb_ode(x + 0.5 * dt * k2, a, p);
k4 = amb_ode(x + dt * k3, a, p);
xn = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
end

function dx = amb_ode(x, a, p)
px = x(1); vx = x(2); py = x(3); vy = x(4);
ix = a(1); iy = a(2);
% Prevent denominator singularity if state approaches nominal gap g0
gx_p = max(0.1, p.g0 - px);
gx_m = max(0.1, p.g0 + px);
gy_p = max(0.1, p.g0 - py);
gy_m = max(0.1, p.g0 + py);

ax = p.Kem_over_m * ((p.I0 + ix)^2 / (gx_p^2) - (p.I0 - ix)^2 / (gx_m^2)) ...
     - p.d0 * vx + p.Omega_g * vy;
ay = p.Kem_over_m * ((p.I0 + iy)^2 / (gy_p^2) - (p.I0 - iy)^2 / (gy_m^2)) ...
     - p.d0 * vy - p.Omega_g * vx;
dx = [vx; ax; vy; ay];
end
