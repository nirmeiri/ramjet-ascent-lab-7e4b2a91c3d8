function T = example_engine_simple_hm(h, M)
% EXAMPLE_ENGINE_SIMPLE_HM Example Engine model: T = fn(h, M).
%   Starter interface requested by the user: takes altitude h [m] and
%   Mach number M [-], and outputs full-throttle ramjet thrust T [N].
%
%   The simulator automatically applies closed-loop ER throttling when
%   max_thrust == false. Whenever you are ready to upgrade inputs (e.g.
%   explicit phi, alpha, inlet pressure recovery, T_atm), simply switch to
%   the (h, M, phi) or (ctx) signature — see example_engine_extensible_ctx.m!

    atm   = isa_atmosphere(h, 0.0065);
    V     = max(M, 0.5) * atm.a;
    q_bar = 0.5 * atm.rho * V * V;

    % Capture area & supersonic ramjet net thrust coefficient CT(M)
    A_cap = 0.058;  % [m^2] inlet capture area
    M_eff = max(M, 1.4);

    % Peaks near M = 2.6-3.0, rolls off softly below M = 1.8 and above M = 3.4
    CT_net = 0.72 * (1.0 - 0.18 * ((M_eff - 2.75) / 1.4)^2);
    CT_net = max(CT_net, 0.15);

    % Mild high-altitude combustion efficiency rolloff above 16 km
    eta_comb = 1.0 / (1.0 + 0.12 * exp(max(h - 17000.0, 0.0) / 4000.0));

    T = max(0.0, q_bar * A_cap * CT_net * eta_comb);
end
