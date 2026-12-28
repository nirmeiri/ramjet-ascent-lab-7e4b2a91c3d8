function out = compute_flare_analysis(probeDh, gamClimbDeg, aFlareG, surgeGamDeg, surgeAG, dM_tol)
% COMPUTE_FLARE_ANALYSIS Pure-MATLAB C1 Flare Microscope, Race, and Mach Surge.
%   out = compute_flare_analysis(probeDh, gamClimbDeg, aFlareG, surgeGamDeg, surgeAG, dM_tol)
%
%   Reproduces all Tab 3 calculations from the Ramjet Ascent Guidance v3.2 Lab:
%     1. C1 Linear-Parabolic (v3.2) vs Parabolic (v2.1) flare curves & damping zeta
%     2. Flare Race 1-DOF simulation (overshoot comparison + coasting asymptote)
%     3. Flare Pull-Up Mach Surge (t_flare, dV, dM vs gamma_entry and a_flare)

    if nargin < 1 || isempty(probeDh),     probeDh     = 10.0; end
    if nargin < 2 || isempty(gamClimbDeg), gamClimbDeg = 0.85; end
    if nargin < 3 || isempty(aFlareG),     aFlareG     = 0.80; end
    if nargin < 4 || isempty(surgeGamDeg), surgeGamDeg = 11.0; end
    if nargin < 5 || isempty(surgeAG),     surgeAG     = 0.80; end
    if nargin < 6 || isempty(dM_tol),      dM_tol      = 0.03; end

    g0      = 9.80665;
    DEG     = pi / 180.0;
    RAD2DEG = 180.0 / pi;
    V       = 850.0;
    a_snd   = 295.07;
    tauG    = 1.5;
    K_h     = 0.03 * DEG;
    aFlare  = aFlareG * g0;
    dh_lin  = aFlare / (V^2 * K_h^2);

    % 1. Flare curves over dh in [-30, 260] m
    dhVec = linspace(-30.0, 260.0, 291);
    g32   = zeros(size(dhVec));
    g21   = zeros(size(dhVec));
    for i = 1:numel(dhVec)
        [g32(i), ~, g21(i), ~] = eval_flare_pt(dhVec(i), aFlare, V, K_h, dh_lin);
    end

    % Probe point damping zeta
    [gp32, sl32, gp21, sl21] = eval_flare_pt(probeDh, aFlare, V, K_h, dh_lin);
    zeta32 = 1.0 / (2.0 * sqrt(V * max(1e-6, sl32) * tauG));
    if probeDh > 0.02
        zeta21 = 1.0 / (2.0 * sqrt(V * max(1e-6, sl21) * tauG));
    else
        zeta21 = 0.61;
    end
    gAtLinDeg = K_h * dh_lin * RAD2DEG;
    jumpDeg   = max(0.0, gAtLinDeg - gamClimbDeg);

    % 2. Flare Race (v3.2 C1 vs v2.1 Parabolic)
    race32 = run_flare_race(false, aFlare, V, K_h, dh_lin, tauG);
    race21 = run_flare_race(true,  aFlare, V, K_h, dh_lin, tauG);
    coasting = aFlare * tauG^2;

    % 3. Flare Pull-Up Mach Surge
    gRad    = max(surgeGamDeg * DEG, 1e-4);
    aFlS    = surgeAG * g0;
    tFlare  = (V * gRad) / aFlS;
    dV      = g0 * (sin(gRad) - (1.0 - cos(gRad)) / gRad) * tFlare;
    dM      = dV / a_snd;

    % Surge curve over gamma_entry in [4, 20] deg
    gamGrid = linspace(4.0, 20.0, 65);
    dMGrid  = zeros(size(gamGrid));
    for i = 1:numel(gamGrid)
        gr = gamGrid(i) * DEG;
        tf = (V * gr) / aFlS;
        dv = g0 * (sin(gr) - (1.0 - cos(gr)) / gr) * tf;
        dMGrid(i) = dv / a_snd;
    end

    out.dhVec       = dhVec;
    out.g32Deg      = g32 * RAD2DEG;
    out.g21Deg      = g21 * RAD2DEG;
    out.dh_lin      = dh_lin;
    out.gAtLinDeg   = gAtLinDeg;
    out.jumpDeg     = jumpDeg;
    out.probeDh     = probeDh;
    out.probeG32Deg = gp32 * RAD2DEG;
    out.probeG21Deg = gp21 * RAD2DEG;
    out.zeta32      = zeta32;
    out.zeta21      = zeta21;
    out.race32      = race32;
    out.race21      = race21;
    out.coasting    = coasting;
    out.surge.tFlare  = tFlare;
    out.surge.dV      = dV;
    out.surge.dM      = dM;
    out.surge.ratio   = dM / max(dM_tol, 1e-6);
    out.surge.dM_tol  = dM_tol;
    out.surge.gamGrid = gamGrid;
    out.surge.dMGrid  = dMGrid;
end

function [g32, sl32, g21, sl21] = eval_flare_pt(dh, aFlare, V, K_h, dh_lin)
    DEG = pi / 180.0;
    if dh > dh_lin
        s = min(1.0, sqrt(max(0.0, aFlare * (dh - 0.5 * dh_lin) / (2.0 * V^2))));
        g32 = 2.0 * asin(s);
        if s < 0.999 && s > 1e-6
            sl32 = aFlare / (2.0 * V^2 * s * sqrt(1.0 - s^2));
        else
            sl32 = K_h;
        end
    else
        g32 = max(K_h * dh, -2.0 * DEG);
        if K_h * dh > -2.0 * DEG, sl32 = K_h; else, sl32 = 0.0; end
    end

    if dh > 0.0
        s = min(1.0, sqrt(max(0.0, aFlare * dh / (2.0 * V^2))));
        g21 = 2.0 * asin(s);
        if dh > 0.05 && s < 0.999
            sl21 = aFlare / (2.0 * V^2 * s * sqrt(1.0 - s^2));
        else
            sl21 = 999.0;
        end
    else
        g21  = max(K_h * dh, -2.0 * DEG);
        sl21 = K_h;
    end
end

function r = run_flare_race(isV21, aFlare, V, K_h, dh_lin, tauG)
    DEG     = pi / 180.0;
    RAD2DEG = 180.0 / pi;
    dt      = 0.01;
    dh      = 2600.0;
    gam     = 11.0 * DEG;
    gamAt0  = NaN;
    maxOver = 0.0;

    tBuf = zeros(1, 500);
    hBuf = zeros(1, 500);
    n    = 0;

    for i = 0:4499
        t = i * dt;
        if isV21
            if dh > 0.0
                gf = 2.0 * asin(min(1.0, sqrt(max(aFlare * dh / (2.0 * V^2), 0.0))));
            else
                gf = 0.0;
            end
        else
            if dh > dh_lin
                gf = 2.0 * asin(min(1.0, sqrt(max(aFlare * (dh - 0.5 * dh_lin) / (2.0 * V^2), 0.0))));
            else
                gf = max(K_h * dh, -2.0 * DEG);
            end
        end

        if dh <= 0.0
            cmd = gf;
        else
            cmd = min(11.0 * DEG, gf);
        end

        if dh < 220.0 && mod(i, 4) == 0 && n < numel(tBuf)
            n = n + 1;
            tBuf(n) = t;
            hBuf(n) = -dh;
        end

        gam = gam + ((cmd - gam) / tauG) * dt;
        dh  = dh - V * sin(gam) * dt;

        if isnan(gamAt0) && dh <= 0.0
            gamAt0 = gam * RAD2DEG;
        end
        if -dh > maxOver
            maxOver = -dh;
        end
        if n > 0 && (t - tBuf(1)) > 12.0
            break;
        end
    end

    if n > 0
        r.t    = tBuf(1:n) - tBuf(1);
        r.hRel = hBuf(1:n);
    else
        r.t    = 0;
        r.hRel = 0;
    end
    r.gamAtZero = gamAt0;
    r.maxOver   = maxOver;
end
