function out = default_aero_model(ctx)
% DEFAULT_AERO_MODEL Built-in supersonic ramjet Drag + Lift model.
%   out = default_aero_model(ctx)
%
%   Calibrated so that at 1-g level flight, D/m matches the reference v3.2
%   analytical drag curve exactly (17.9 * af * (M/2.9)^1.35 m/s^2), while
%   providing realistic supersonic lift L(h, M, alpha) and quadratic
%   lift-induced drag delta during pushover/flare maneuvers.
%
%   Inputs:
%     ctx - Struct from make_model_state (uses h, M, alpha, q_bar, mass, S_ref)
%
%   Outputs:
%     out - Struct with fields:
%             D  - Aerodynamic drag force [N]
%             L  - Aerodynamic lift force [N]
%             CD - Equivalent drag coefficient [-]
%             CL - Equivalent lift coefficient [-]

    g0    = 9.80665;
    h     = ctx.h;
    M     = max(ctx.M, 0.5);
    alpha = ctx.alpha;
    mass  = max(ctx.mass, 1.0);
    S_ref = max(ctx.S_ref, 1e-4);
    qS    = max(ctx.q_bar * S_ref, 1.0);

    % Baseline reference drag curve (matches index.html v3.2 at 1-g cruise)
    altFactor = 1.0 + 0.45 * exp(-h / 9000.0) + 0.25 * exp(-max(h - 10000.0, 0.0) / 4500.0);
    af16      = 1.0 + 0.45 * exp(-16000.0 / 9000.0) + 0.25 * exp(-6000.0 / 4500.0);
    af        = altFactor / af16;
    mr        = M / 2.9;

    D_base_N = mass * 17.9 * af * (mr^1.35);

    % Supersonic body+fin lift-curve slope C_L_alpha [1/rad]
    beta_sup = sqrt(max(M * M - 1.0, 0.25));
    C_La     = 2.2 + 7.5 / beta_sup; % ~5.0/rad at M=2.9, ~6.4/rad at M=2.0
    CL       = C_La * alpha;
    L_N      = qS * CL;

    % Maneuver induced drag increment relative to 1-g level trim
    CL_1g    = (mass * g0) / qS;
    k_ind    = 0.14;
    dCD_ind  = k_ind * max(0.0, CL * CL - CL_1g * CL_1g);
    D_N      = max(0.0, D_base_N + qS * dCD_ind);

    out.D  = D_N;
    out.L  = L_N;
    out.CD = D_N / qS;
    out.CL = CL;
end
