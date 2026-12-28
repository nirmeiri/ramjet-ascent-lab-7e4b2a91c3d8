function [D, L] = example_aero_simple_hm_alpha(h, M, alpha)
% EXAMPLE_AERO_SIMPLE_HM_ALPHA Example custom Aero model: [D, L] = fn(h, M, alpha).
%   Demonstrates the simple 3-argument interface taking altitude h [m],
%   Mach number M [-], and angle of attack alpha [rad], and returning
%   aerodynamic Drag D [N] and Lift L [N].
%
%   Load this directly in the MATLAB UI (Tab 5 -> Load .m Function) or via:
%     aero = load_aero_model('examples/example_aero_simple_hm_alpha.m');

    atm   = isa_atmosphere(h, 0.0065);
    V     = max(M, 0.5) * atm.a;
    q_bar = 0.5 * atm.rho * V * V;
    S_ref = 0.12; % [m^2]

    % Supersonic wave + skin-friction zero-lift drag CD0(M, h)
    M_eff = max(M, 1.15);
    CD0   = 0.125 + 0.24 / (M_eff^1.35) + 0.015 * exp(-h / 12000.0);

    % Supersonic body + cruciform-fin lift curve CL(M, alpha)
    CL_a  = 2.4 + 7.2 / sqrt(max(M_eff^2 - 1.0, 0.25));
    CL    = CL_a * alpha;

    % Drag polar with induced drag due to lift
    k_ind = 0.15;
    CD    = CD0 + k_ind * CL * CL;

    D = q_bar * S_ref * CD;
    L = q_bar * S_ref * CL;
end
