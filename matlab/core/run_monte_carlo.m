function mcOut = run_monte_carlo(baseCfg, mcCfg, aeroModel, engineModel)
% RUN_MONTE_CARLO Monte Carlo dispersion sweep for Phase 2 Ramjet Ascent (v3.2).
%   mcOut = run_monte_carlo(baseCfg, mcCfg, aeroModel, engineModel)
%
%   Evaluates N uniformly dispersed flights across thrust, drag, initial Mach,
%   initial altitude, and initial flight-path angle using the active pluggable
%   Aero and Engine models. Pure MATLAB, zero toolboxes.

    if nargin < 1 || isempty(baseCfg),     baseCfg     = default_sim_config(); end
    if nargin < 2 || isempty(mcCfg),       mcCfg       = default_mc_config(); end
    if nargin < 3 || isempty(aeroModel),   aeroModel   = load_aero_model('default'); end
    if nargin < 4 || isempty(engineModel), engineModel = load_engine_model('default'); end

    tStart = tic;
    N = max(1, round(mcCfg.N));

    % Deterministic seeded dispersion draws
    stRng = rng;
    seedVal = mod(double(baseCfg.seed) + 2654435761, 2^31 - 1);
    rng(seedVal, 'twister');
    U = 2.0 * rand(N, 5) - 1.0;   % [uT, uD, uM, uH, uG] in [-1, +1]
    noiseLut = randn(1, 5000);
    rng(stRng);

    runs = cell(1, N);
    passCnt    = 0;
    osCnt      = 0;
    minMachCnt = 0;
    incCnt     = 0;
    maxOver    = 0.0;
    maxJump    = 0.0;
    chatterCnt = 0;
    fuelSum    = 0.0;
    endTimes   = [];

    opts.light    = true;
    opts.noiseLut = noiseLut;

    for i = 1:N
        uT = U(i, 1); uD = U(i, 2); uM = U(i, 3); uH = U(i, 4); uG = U(i, 5);

        c = baseCfg;
        c.h0          = min(max(baseCfg.h0_nom + uH * mcCfg.dh0, 500.0), baseCfg.hd - 2500.0);
        c.M0          = min(max(baseCfg.M0_nom + uM * mcCfg.dM0, 1.50), 3.05);
        c.gam0_deg    = min(max(baseCfg.gam0_deg + uG * mcCfg.dgam0, 0.0), 55.0);
        c.phi_min     = mcCfg.phi_min;
        c.tau_phi     = mcCfg.tau_phi;
        c.thrustScale = min(max(baseCfg.thrustScale * (1.0 + uT * (mcCfg.dT_pct / 100.0)), 0.72), 1.45);
        c.dragScale   = min(max(baseCfg.dragScale   * (1.0 + uD * (mcCfg.dD_pct / 100.0)), 0.65), 1.40);
        c.dM_flare    = mcCfg.dM_flare;
        c.a_flare_g   = mcCfg.a_flare_g;
        c.omega_c     = mcCfg.omega_c;
        c.tau_gam     = mcCfg.tau_gam;
        c.sigma_M     = mcCfg.sigma_M;

        r = run_ascent_sim(c, aeroModel, engineModel, opts);
        r.id     = i;
        r.cfg    = c;
        r.dT_pct = uT * mcCfg.dT_pct;
        r.dD_pct = uD * mcCfg.dD_pct;

        if r.passed
            passCnt = passCnt + 1;
            endTimes(end + 1) = r.endT; %#ok<AGROW>
        elseif r.minMachViolated
            minMachCnt = minMachCnt + 1;
            incCnt     = incCnt + 1;
        elseif r.overspeedLocked
            osCnt = osCnt + 1;
        else
            incCnt = incCnt + 1;
        end

        if r.rapidChatter > 0, chatterCnt = chatterCnt + 1; end
        fuelSum = fuelSum + r.climbFuel;
        if r.overshoot > maxOver, maxOver = r.overshoot; end
        if abs(r.maxDhLinJump) > abs(maxJump), maxJump = r.maxDhLinJump; end

        runs{i} = r;
    end

    mcOut.N           = N;
    mcOut.runs        = runs;
    mcOut.passCnt     = passCnt;
    mcOut.passRate    = 100.0 * passCnt / N;
    mcOut.osCnt       = osCnt;
    mcOut.minMachCnt  = minMachCnt;
    mcOut.incCnt      = incCnt;
    mcOut.chatterRuns = chatterCnt;
    mcOut.maxOver     = maxOver;
    mcOut.maxJump     = maxJump;
    mcOut.avgFuel     = fuelSum / N;
    mcOut.computeMs   = toc(tStart) * 1000.0;

    if ~isempty(endTimes)
        st = sort(endTimes);
        idx95 = min(numel(st), max(1, floor(numel(st) * 0.95)));
        mcOut.p95t = st(idx95);
    else
        mcOut.p95t = NaN;
    end

    % Default selected run: first failure if any, else run 1
    selIdx = 1;
    for i = 1:N
        if strcmp(runs{i}.status, 'overspeed') || strcmp(runs{i}.status, 'minmach')
            selIdx = i;
            break;
        end
    end
    mcOut.selectedIdx = selIdx;
end

function mc = default_mc_config()
    mc.N         = 60;
    mc.dT_pct    = 10.0;
    mc.dD_pct    = 4.0;
    mc.dM0       = 0.16;
    mc.dh0       = 700.0;
    mc.dgam0     = 6.0;
    mc.sigma_M   = 0.005;
    mc.a_flare_g = 0.80;
    mc.dM_flare  = 0.00;
    mc.phi_min   = 0.35;
    mc.tau_phi   = 0.50;
    mc.omega_c   = 0.10;
    mc.tau_gam   = 1.50;
end
