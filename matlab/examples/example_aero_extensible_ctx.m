function out = example_aero_extensible_ctx(ctx)
% EXAMPLE_AERO_EXTENSIBLE_CTX Example upgraded Aero model using extensible ctx struct.
%   Demonstrates how to upgrade beyond (h, M, alpha) to use dynamic pressure,
%   vehicle mass, reference area, ER (power-on base drag reduction!), and
%   arbitrary custom fields in ctx.extras (e.g., ctx.extras.roughnessFactor).
%
%   Load via UI (Tab 5 -> Load .m Function) or:
%     aero = load_aero_model('examples/example_aero_extensible_ctx.m');

    M     = max(ctx.M, 1.15);
    alpha = ctx.alpha;
    qS    = max(ctx.q_bar * ctx.S_ref, 1.0);

    % Optional user-supplied custom parameter from ctx.extras
    roughness = 1.0;
    if isfield(ctx, 'extras') && isfield(ctx.extras, 'roughnessFactor')
        roughness = double(ctx.extras.roughnessFactor);
    end

    % Zero-lift drag + mild power-on base-drag relief when phi is high
    baseRelief = 1.0 - 0.04 * min(max(ctx.phi / max(ctx.phi_max, 0.1), 0.0), 1.0);
    CD0 = roughness * baseRelief * (0.12 + 0.23 / (M^1.35));

    % Lift & drag polar
    CL_a = 2.4 + 7.4 / sqrt(max(M^2 - 1.0, 0.25));
    CL   = CL_a * alpha;
    CD   = CD0 + 0.14 * CL * CL;

    out.D  = qS * CD;
    out.L  = qS * CL;
    out.CD = CD;
    out.CL = CL;
end
