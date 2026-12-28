function out = compute_bode_tropo(wc, dAdh_e3, tauG, tauExt, tropoLapse, tropoS_perKm)
% COMPUTE_BODE_TROPO Pure-MATLAB analytical Bode & Troposphere stability (zero toolboxes).
%   out = compute_bode_tropo(wc, dAdh_e3, tauG, tauExt, tropoLapse, tropoS_perKm)
%
%   Reproduces Tab 4 of the Ramjet Ascent Guidance v3.2 Lab without requiring
%   the Control System Toolbox:
%     - Open-loop Bode Magnitude [dB], Phase [deg], Crossover [rad/s], Phase Margin [deg]
%       comparing v3.2 (s_climb*V scheduled PI, no Mach filter) vs v2.1 (0.3 s filter).
%     - Tropospheric gain ratio G_true / G_used vs Mach & sign-reversal Mach M_sing.

    if nargin < 1 || isempty(wc),           wc           = 0.10;   end
    if nargin < 2 || isempty(dAdh_e3),      dAdh_e3      = 1.00;   end
    if nargin < 3 || isempty(tauG),         tauG         = 1.50;   end
    if nargin < 4 || isempty(tauExt),       tauExt       = 0.00;   end
    if nargin < 5 || isempty(tropoLapse),   tropoLapse   = 0.0065; end
    if nargin < 6 || isempty(tropoS_perKm), tropoS_perKm = 0.055;  end

    g0      = 9.80665;
    R_air   = 287.05287;
    gam_air = 1.4;
    RAD2DEG = 180.0 / pi;

    % Bode frequency response (evaluated near 14 km: V = 850 m/s, a = 295.07 m/s)
    V     = 850.0;
    a_snd = 295.07;
    gainRatio = (g0 / a_snd + (0.055 / 1000.0) * V) / (g0 / a_snd);
    wh21  = (dAdh_e3 * 1e-3) * V / g0;
    wh32  = wh21 / gainRatio;
    wi    = 0.20 * wc;

    w = logspace(log10(0.01), log10(1.5), 240);
    [mag32, db32, ph32] = eval_loop_vec(w, wc, wi, tauG, 0.0, tauExt, wh32, RAD2DEG);
    [mag21, db21, ph21] = eval_loop_vec(w, wc, 0.0, tauG, 0.3, tauExt, wh21, RAD2DEG);

    [wc32, pm32] = find_pm(w, mag32, ph32);
    [wc21, pm21] = find_pm(w, mag21, ph21);

    % Troposphere gain ratio G_true / G_used vs Mach (a_snd ~ 316 m/s at mid-troposphere)
    a_tropo = 316.0;
    sClimb  = tropoS_perKm / 1000.0;
    M_sing  = sqrt(g0 / (0.5 * gam_air * R_air * tropoLapse));
    MVec    = linspace(1.6, 3.3, 171);
    VVec    = MVec * a_tropo;
    r21     = (g0 - 0.5 * gam_air * R_air * tropoLapse .* MVec.^2) / g0;
    r32     = ((g0 - 0.5 * gam_air * R_air * tropoLapse .* MVec.^2) / a_tropo + sClimb .* VVec) ./ ...
              ((g0 / a_tropo) + sClimb .* VVec);

    inBand = (MVec >= 2.1) & (MVec <= 2.9);

    out.w         = w;
    out.db32      = db32;
    out.ph32      = ph32;
    out.db21      = db21;
    out.ph21      = ph21;
    out.wc32      = wc32;
    out.pm32      = pm32;
    out.wc21      = wc21;
    out.pm21      = pm21;
    out.wh32      = wh32;
    out.wh21      = wh21;
    out.gainRatio = gainRatio;

    out.MVec      = MVec;
    out.r32       = r32;
    out.r21       = r21;
    out.M_sing    = M_sing;
    out.minR32    = min(r32(inBand));
    out.maxR32    = max(r32(inBand));
end

function [mag, db, ph] = eval_loop_vec(w, wc, wi, tauG, tauF, tauExt, wh, RAD2DEG)
    mag = (wc ./ w) .* hypot(1.0, -wi ./ w) .* hypot(1.0, -wh ./ w) ./ ...
          (hypot(1.0, w .* tauG) .* hypot(1.0, w .* tauF) .* hypot(1.0, w .* tauExt));
    db  = 20.0 * log10(max(1e-6, mag));
    ph  = -90.0 ...
          + atan2(-wi ./ w, 1.0) * RAD2DEG ...
          + atan2(-wh ./ w, 1.0) * RAD2DEG ...
          - atan(w .* tauG) * RAD2DEG ...
          - atan(w .* tauF) * RAD2DEG ...
          - atan(w .* tauExt) * RAD2DEG;
end

function [wCross, pm] = find_pm(w, mag, ph)
    wCross = NaN;
    pm     = NaN;
    idx = find(mag(1:end-1) >= 1.0 & mag(2:end) < 1.0, 1, 'first');
    if ~isempty(idx)
        % Log-linear interpolation for accurate crossover frequency
        f = (log(mag(idx)) - 0.0) / max(log(mag(idx)) - log(mag(idx + 1)), 1e-12);
        wCross = exp(log(w(idx)) + f * (log(w(idx + 1)) - log(w(idx))));
        phCross = ph(idx) + f * (ph(idx + 1) - ph(idx));
        pm = 180.0 + phCross;
    end
end
