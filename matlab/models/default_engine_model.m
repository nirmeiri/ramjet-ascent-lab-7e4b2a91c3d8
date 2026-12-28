function out = default_engine_model(ctx)
% DEFAULT_ENGINE_MODEL Built-in ramjet propulsion model (v3.2 reference).
%   out = default_engine_model(ctx)
%
%   Matches the reference v3.2 ramjet thrust acceleration curve from the web
%   lab (20.4 * af * (M/2.9)^0.80 * f(phi) m/s^2) scaled by vehicle mass,
%   plus realistic fuel mass flow rate mdot_f [kg/s] (Isp ~ 1150 s ramjet).
%
%   Inputs:
%     ctx - Struct from make_model_state (uses h, M, phi, phi_max, mass)
%
%   Outputs:
%     out - Struct with fields:
%             T      - Effective thrust at current phi [N]
%             T_full - Full-ER thrust at phi = phi_max [N]
%             mdot_f - Fuel mass flow rate [kg/s]

    g0      = 9.80665;
    h       = ctx.h;
    M       = max(ctx.M, 0.5);
    phi     = ctx.phi;
    phi_max = max(ctx.phi_max, 0.1);
    mass    = max(ctx.mass, 1.0);

    altFactor = 1.0 + 0.45 * exp(-h / 9000.0) + 0.25 * exp(-max(h - 10000.0, 0.0) / 4500.0);
    af16      = 1.0 + 0.45 * exp(-16000.0 / 9000.0) + 0.25 * exp(-6000.0 / 4500.0);
    af        = altFactor / af16;
    mr        = M / 2.9;

    fPhi     = (max(0.0, (phi - 0.05) / max(phi_max - 0.05, 0.05)))^0.85;
    T_full_N = mass * 20.4 * af * (mr^0.80);
    T_N      = T_full_N * fPhi;

    % Physical ramjet fuel flow estimate (Isp ~ 1150 s at nominal cruise)
    Isp_eff  = 1150.0;
    mdot_f   = T_N / (Isp_eff * g0);

    out.T      = T_N;
    out.T_full = T_full_N;
    out.mdot_f = mdot_f;
end
