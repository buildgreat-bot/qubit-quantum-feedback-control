function [Kg, max_eig, Ad, Bd] = design_lqi(P_nom, sim, rho_R, Ti, no_integrator)
% DESIGN_LQI  Discrete LQI gain design for the delay-free rotating-frame model.
%   [Kg, max_eig, Ad, Bd] = design_lqi(P_nom, sim, rho_R, Ti, no_integrator)

if nargin < 5
    no_integrator = false;
end

Ts = sim.Ts;
alpha = exp(-2 * pi * P_nom.fc * Ts);

Ad = [ 1,  Ts,    0; ...
       0,  alpha, 0; ...
       Ts, 0,     1 ];
Bd = [ 0; 1 - alpha; 0 ];

Qw = diag([ 1 / sim.e_max^2, ...
            1 / sim.u_max^2, ...
            1 / (sim.e_max * Ti)^2 ]);
Rw = rho_R / sim.u_max^2;

if no_integrator
    Ad2 = Ad(1:2, 1:2);
    Bd2 = Bd(1:2);
    Qw2 = Qw(1:2, 1:2);
    Kg2 = dlqr(Ad2, Bd2, Qw2, Rw);
    Kg = [Kg2, 0];
    max_eig = max(abs(eig(Ad2 - Bd2 * Kg2)));
else
    Kg = dlqr(Ad, Bd, Qw, Rw);
    max_eig = max(abs(eig(Ad - Bd * Kg)));
end
end
