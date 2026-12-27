function r_new = step_cond(r, Omega, dw, dy, p, Ts)
% STEP_COND  Positivity-preserving Rouchon-Ralph conditional state update.
%   r_new = step_cond(r, Omega, dw, dy, p, Ts)
%   r     : 3xM Bloch vector(s) [x; y; z]
%   Omega : Rabi frequency [rad/s] (scalar or 1xM)
%   dw    : Detuning [rad/s] (scalar or 1xM)
%   dy    : Measurement increment(s) (scalar or 1xM)
%   p     : Parameter struct (Gphi, gu, Gamma1, eta)
%   Ts    : Time step [s]

x = r(1, :);
y = r(2, :);
z = r(3, :);

% 1. Exact unitary rotation: U * rho * U'
w = sqrt(Omega.^2 + dw.^2);
theta = w * Ts;
c_th = cos(theta);
s_th = sin(theta);

% Safe unit axis (if w == 0, nx = 0, nz = 0 -> r_rot = r)
w_safe = w + (w == 0);
nx = (Omega ./ w_safe) .* (w > 0);
nz = (dw    ./ w_safe) .* (w > 0);

ndotr = nx .* x + nz .* z;
one_m_c = 1 - c_th;

xr = x .* c_th - nz .* y .* s_th + nx .* ndotr .* one_m_c;
yr = y .* c_th + (nz .* x - nx .* z) .* s_th;
zr = z .* c_th + nx .* y .* s_th + nz .* ndotr .* one_m_c;

% 2. Conditional Kraus / Rouchon-Ralph update
half = 1 / 2;
gz = (p.Gphi + p.gu) * half;
c0 = sqrt(p.Gphi * half);
c0_sq = p.Gphi * half;
sqrt_eta = sqrt(p.eta);

common = 1 - half * gz * Ts + half * p.eta * c0_sq * (dy.^2 - Ts);
meas_term = sqrt_eta * c0 * dy;

m1 = common + meas_term;
m2 = common - half * p.Gamma1 * Ts - meas_term;

d_deph = ((1 - p.eta) * c0_sq + p.gu * half) * Ts;

a11 = m1.^2 + d_deph;
a22 = m2.^2 + d_deph;
a12 = m1 .* m2 - d_deph;

p1 = a11 .* (1 + zr) + p.Gamma1 * Ts * (1 - zr);
p2 = a22 .* (1 - zr);
norm_tr = p1 + p2;

r_new = [ (2 * a12 .* xr) ./ norm_tr; ...
          (2 * a12 .* yr) ./ norm_tr; ...
          (p1 - p2)       ./ norm_tr ];
end
