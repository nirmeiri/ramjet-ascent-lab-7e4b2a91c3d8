function out = example_engine_extensible_ctx(ctx)
% EXAMPLE_ENGINE_EXTENSIBLE_CTX Example upgraded Engine model using ctx struct.
%   Demonstrates the full upgrade path: reads h, M, phi, alpha, rho, V, T_atm,
%   and optional custom fields in ctx.extras (e.g. ctx.extras.inletEfficiency)
%   and outputs exact T [N], T_full [N], and fuel mass flow rate mdot_f [kg/s].

    M       = max(ctx.M, 1.3);
    phi     = min(max(ctx.phi, 0.05), ctx.phi_max);
    phi_max = max(ctx.phi_max, 0.1);
    q_bar   = ctx.q_bar;

    % Optional user-defined inlet efficiency from ctx.extras
    eta_inlet = 1.0;
    if isfield(ctx, 'extras') && isfield(ctx.extras, 'inletEfficiency')
        eta_inlet = double(ctx.extras.inletEfficiency);
    end

    % Angle-of-attack inlet recovery penalty (small realistic cos(alpha)^2 loss)
    alphaPenalty = cos(ctx.alpha)^2;

    A_cap  = 0.058;
    CT_max = max(0.15, 0.74 * (1.0 - 0.16 * ((M - 2.75) / 1.4)^2));

    % Native nonlinear equivalence-ratio thrust curve + stoichiometric fuel flow
    f_er     = ((phi - 0.06) / max(phi_max - 0.06, 0.05))^0.82;
    f_er     = max(0.0, f_er);
    T_full_N = max(0.0, q_bar * A_cap * CT_max * eta_inlet * alphaPenalty);
    T_N      = T_full_N * f_er;

    % Air mass capture & stoichiometric fuel-air ratio f_st ~ 0.0676 (JP-10/kerosene)
    mdot_air = ctx.rho * ctx.V * A_cap * 0.92;
    f_st     = 0.0676;
    mdot_f   = mdot_air * f_st * phi;

    out.T      = T_N;
    out.T_full = T_full_N;
    out.mdot_f = mdot_f;
end
