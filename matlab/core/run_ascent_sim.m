function res = run_ascent_sim(cfg, aeroModel, engineModel, opts)
% RUN_ASCENT_SIM 3-DOF closed-loop ER ramjet ascent simulator (v3.2).
%   res = run_ascent_sim(cfg)
%   res = run_ascent_sim(cfg, aeroModel, engineModel)
%   res = run_ascent_sim(cfg, aeroModel, engineModel, opts)
%
%   Integrates 3-DOF point-mass ramjet ascent dynamics with:
%     - Verbatim v3.2 guidance law (ramjet_hm_guidance.m)
%     - External closed-loop ER (phi) Mach-hold PI with asymmetric back-calc
%     - Pluggable Aero model (Drag D + Lift L, with optional alpha_trim solver)
%     - Pluggable Engine model ((h, M, [phi], [ctx]) -> T, [mdot_f])
%
%   Pure MATLAB (zero toolboxes, 100% offline).

    if nargin < 1 || isempty(cfg),         cfg         = default_sim_config(); end
    if nargin < 2 || isempty(aeroModel),   aeroModel   = load_aero_model('default'); end
    if nargin < 3 || isempty(engineModel), engineModel = load_engine_model('default'); end
    if nargin < 4 || isempty(opts),        opts        = struct(); end

    light = isfield(opts, 'light') && opts.light;

    g0 = 9.80665;
    DEG = pi / 180.0;
    RAD2DEG = 180.0 / pi;

    % Seeded noise LUT (repeatable across runs)
    if isfield(opts, 'noiseLut') && ~isempty(opts.noiseLut)
        noiseLut = opts.noiseLut;
    else
        stRng = rng;
        rng(mod(double(cfg.seed), 2^31 - 1), 'twister');
        noiseLut = randn(1, 5000);
        rng(stRng);
    end

    % Initialize v3.2 guidance parameters
    refH0 = cfg.h0_nom;
    refM0 = cfg.M0_nom;
    if cfg.reseedBug
        refH0 = cfg.h0;
        refM0 = cfg.M0;
    end
    params = ramjet_hm_guidance_init(cfg.hd, cfg.Md, refH0, refM0);

    % Apply optional lab overrides
    params.dM_flare          = cfg.dM_flare;
    M_d_star                 = cfg.Md - cfg.dM_flare;
    params.s_climb           = max((M_d_star - refM0) / max(cfg.hd - refH0, 1000.0), 1e-5);
    params.omega_c           = cfg.omega_c;
    params.omega_i           = 0.20 * cfg.omega_c;
    params.a_flare           = cfg.a_flare_g * g0;
    params.phi_max           = cfg.phi_max;
    params.dM_guard          = cfg.dM_guard;
    if isfield(cfg, 'dh_tol'),       params.dh_tol   = cfg.dh_tol;              end
    if isfield(cfg, 'dM_tol'),       params.dM_tol   = cfg.dM_tol;              end
    if isfield(cfg, 'dgam_tol_deg'), params.dgam_tol = cfg.dgam_tol_deg * DEG;  end
    params.stickyBackstopBug = cfg.stickyBackstopBug;
    params.buggyCapture      = cfg.buggyCapture;
    params.v21Flare          = cfg.v21Flare;

    phi_max  = cfg.phi_max;
    phi_min  = cfg.phi_min;
    tau_phi  = max(cfg.tau_phi, 0.15);
    er_kp    = cfg.er_kp;
    er_ki    = cfg.er_ki;
    M_min    = cfg.M_min;
    alphaMax = cfg.alpha_max_deg * DEG;

    % Initial states
    atm0 = isa_atmosphere(cfg.h0, cfg.lapse);
    h    = cfg.h0;
    V    = cfg.M0 * atm0.a;
    gam  = cfg.gam0_deg * DEG;
    mass = max(cfg.mass, 1.0);
    phi  = phi_max;
    phi_I = phi_max;
    alpha = 0.0;
    gState = struct();

    if light
        dt       = 0.08;
        maxSteps = 2800;
        stride   = 18;
    else
        dt       = 0.05;
        maxSteps = 4800;
        stride   = 2;
    end

    % Preallocate telemetry buffers
    maxRec = ceil(maxSteps / stride) + 400;
    recN   = 0;

    if light
        traceH = zeros(1, maxRec);
        traceM = zeros(1, maxRec);
    else
        H.t              = zeros(1, maxRec);
        H.h              = zeros(1, maxRec);
        H.V              = zeros(1, maxRec);
        H.M              = zeros(1, maxRec);
        H.M_meas         = zeros(1, maxRec);
        H.M_ref          = zeros(1, maxRec);
        H.e_M            = zeros(1, maxRec);
        H.dh             = zeros(1, maxRec);
        H.dh_lin         = zeros(1, maxRec);
        H.gam            = zeros(1, maxRec);
        H.gam_cmd        = zeros(1, maxRec);
        H.gam_climb      = zeros(1, maxRec);
        H.gam_flare      = zeros(1, maxRec);
        H.gam_trim       = zeros(1, maxRec);
        H.gam_cap_hi     = zeros(1, maxRec);
        H.alpha_deg      = zeros(1, maxRec);
        H.phi            = zeros(1, maxRec);
        H.phi_cmd        = zeros(1, maxRec);
        H.max_thrust     = false(1, maxRec);
        H.er_backstop    = false(1, maxRec);
        H.cruise_latched = false(1, maxRec);
        H.G_sens         = zeros(1, maxRec);
        H.K_p            = zeros(1, maxRec);
        H.a_snd          = zeros(1, maxRec);
        H.T_N            = zeros(1, maxRec);
        H.T_full_N       = zeros(1, maxRec);
        H.D_N            = zeros(1, maxRec);
        H.L_N            = zeros(1, maxRec);
        H.T_m            = zeros(1, maxRec);
        H.T_full         = zeros(1, maxRec);
        H.D_m            = zeros(1, maxRec);
        H.L_m            = zeros(1, maxRec);
        H.A              = zeros(1, maxRec);
        H.gravDrag       = zeros(1, maxRec);
        H.a_norm         = zeros(1, maxRec);
        H.mdot_f         = zeros(1, maxRec);
        H.mass           = zeros(1, maxRec);
        H.in_flare       = false(1, maxRec);
        H.in_pushover    = false(1, maxRec);
        H.is_sat         = false(1, maxRec);
        H.end_flag       = false(1, maxRec);
    end

    endIdx          = NaN;
    endT            = NaN;
    endH            = NaN;
    endM            = NaN;
    t_hd            = NaN;
    postEndCount    = 0;
    maxH            = h;
    minM            = cfg.M0;
    maxM            = cfg.M0;
    minPhi          = phi_max;
    maxAlphaDeg     = 0.0;
    minMachViolated = false;
    M_at_hd         = NaN;
    gam_at_hd       = NaN;
    prevCmd         = NaN;
    prevMt          = NaN;
    lastMtTransT    = -999.0;
    mtTransitions   = 0;
    rapidChatter    = 0;
    crawlTime       = 0.0;
    climbFuel       = 0.0;
    climbFuelKg     = 0.0;
    maxDhLinJump    = 0.0;
    overspeedLocked = false;
    endBeforeMtFalse = false;

    nLut = numel(noiseLut);

    for step = 0:(maxSteps - 1)
        t     = step * dt;
        atm   = isa_atmosphere(h, cfg.lapse);
        a_snd = max(atm.a, 1.0);
        M_true = V / a_snd;
        if cfg.sigma_M > 0
            M_meas = M_true + cfg.sigma_M * noiseLut(mod(step, nLut) + 1);
        else
            M_meas = M_true;
        end
        dh = cfg.hd - h;

        if M_true < minM, minM = M_true; end
        if M_true > maxM, maxM = M_true; end
        if M_true < M_min - 1e-4, minMachViolated = true; end

        if isnan(t_hd) && dh <= 0.0
            t_hd = t;
        end

        % Run verbatim v3.2 guidance law
        inG.h     = h;
        inG.M     = M_meas;
        inG.gamma = gam;
        inG.a_snd = a_snd;
        [gam_cmd, max_thrust, end_flag_meas, gState, dbg] = ramjet_hm_guidance(inG, params, gState, dt);

        % True-Mach terminal box evaluation (matches web physics engine)
        end_flag = (abs(dh) <= params.dh_tol) && ...
                   (abs(cfg.Md - M_true) <= params.dM_tol) && ...
                   (abs(gam) <= params.dgam_tol);

        % Crawl diagnostic (detects legacy v3.1 partial-throttle crawl)
        if dbg.er_backstop && ~dbg.in_flare && (dbg.gamma_climb_raw < dbg.gam_cap_hi - 0.5 * DEG)
            crawlTime = crawlTime + dt;
        end

        % max_thrust transition & rapid chatter counters
        if ~isnan(prevMt) && (double(max_thrust) ~= prevMt)
            mtTransitions = mtTransitions + 1;
            if (t - lastMtTransT) < 1.2
                rapidChatter = rapidChatter + 1;
            end
            lastMtTransT = t;
        end
        prevMt = double(max_thrust);

        % dh_lin step discontinuity diagnostic
        if ~isnan(prevCmd) && abs(dh - dbg.dh_lin) < 35.0
            jDeg = (gam_cmd - prevCmd) * RAD2DEG;
            if abs(jDeg) > abs(maxDhLinJump)
                maxDhLinJump = jDeg;
            end
        end
        prevCmd = gam_cmd;

        % External closed-loop ER (phi) Mach-hold PI controller (v3.2 Section 2)
        if max_thrust || (phi_min >= phi_max - 1e-4)
            phi_cmd = phi_max;
            % Asymmetric back-calculation (v3.2 Section 2)
            phi_I = min(max(phi_max - er_kp * max(cfg.Md - M_meas, 0.0), phi_min), phi_max);
        else
            e_er    = cfg.Md - M_meas;
            phi_raw = phi_I + er_kp * e_er;
            phi_cmd = min(max(phi_raw, phi_min), phi_max);
            er_sat  = (phi_raw >= phi_max && e_er > 0.0) || (phi_raw <= phi_min && e_er < 0.0);
            if ~er_sat
                phi_I = min(max(phi_I + er_ki * e_er * dt, phi_min), phi_max);
            end
        end
        phi = min(max(phi + ((phi_cmd - phi) / tau_phi) * dt, phi_min), phi_max);
        if phi < minPhi, minPhi = phi; end

        % Flight-path autopilot lag (rate-limited at 1.5 g0)
        max_gd  = 1.5 * g0 / max(V, 1.0);
        gam_dot = min(max((gam_cmd - gam) / cfg.tau_gam, -max_gd), max_gd);
        a_norm  = V * gam_dot;

        % Required lift for 3-DOF trim: L = m*(g*cos(gamma) + V*gam_dot)
        L_req = mass * (g0 * cos(gam) + a_norm);

        % Build extensible state context struct for Aero & Engine models
        ctx = make_model_state(h, M_true, alpha, gam, V, atm, phi, phi_max, phi_min, ...
                               max_thrust, mass, cfg.S_ref, t, cfg.modelExtras);

        % Solve trim angle of attack alpha if aero model accepts alpha & lift trim enabled
        if aeroModel.hasAlpha && cfg.useLiftTrim
            alpha = solve_alpha_trim(aeroModel, ctx, L_req, alpha, alphaMax);
            ctx.alpha     = alpha;
            ctx.alpha_deg = alpha * RAD2DEG;
        else
            alpha = 0.0;
        end
        if abs(alpha * RAD2DEG) > maxAlphaDeg
            maxAlphaDeg = abs(alpha * RAD2DEG);
        end

        % Evaluate pluggable Aerodynamic model (Drag + Lift)
        aeroOut = aeroModel.evalFn(ctx);
        D_N     = max(0.0, aeroOut.D) * cfg.dragScale;
        L_N     = aeroOut.L;

        % Evaluate pluggable Engine model (Thrust + optional fuel flow)
        engOut   = engineModel.evalFn(ctx);
        T_N      = max(0.0, engOut.T) * cfg.thrustScale;
        T_full_N = max(0.0, engOut.T_full) * cfg.thrustScale;

        T_m      = T_N / mass;
        T_full_m = T_full_N / mass;
        D_m      = D_N / mass;
        L_m      = L_N / mass;
        A_net    = T_m - D_m;
        gravDrag = g0 * sin(gam);

        % Fuel proxy (matches web lab index.html) + physical fuel mass [kg]
        mdot_proxy = atm.rho * V * phi * 1e-4;
        mdot_f_kg  = engOut.mdot_f * cfg.thrustScale;
        if isnan(endT)
            climbFuel   = climbFuel + mdot_proxy * dt;
            climbFuelKg = climbFuelKg + max(0.0, mdot_f_kg) * dt;
        end

        % Record telemetry
        if light
            if mod(step, stride) == 0 || end_flag
                recN = recN + 1;
                if recN <= maxRec
                    traceH(recN) = h;
                    traceM(recN) = M_true;
                end
            end
        elseif mod(step, stride) == 0 || abs(dh - dbg.dh_lin) < 60.0 || end_flag
            recN = recN + 1;
            if recN <= maxRec
                H.t(recN)              = t;
                H.h(recN)              = h;
                H.V(recN)              = V;
                H.M(recN)              = M_true;
                H.M_meas(recN)         = M_meas;
                H.M_ref(recN)          = dbg.M_ref;
                H.e_M(recN)            = dbg.e_M;
                H.dh(recN)             = dh;
                H.dh_lin(recN)         = dbg.dh_lin;
                H.gam(recN)            = gam;
                H.gam_cmd(recN)        = gam_cmd;
                H.gam_climb(recN)      = dbg.gamma_climb;
                H.gam_flare(recN)      = dbg.gamma_flare;
                H.gam_trim(recN)       = dbg.gamma_trim;
                H.gam_cap_hi(recN)     = dbg.gam_cap_hi;
                H.alpha_deg(recN)      = alpha * RAD2DEG;
                H.phi(recN)            = phi;
                H.phi_cmd(recN)        = phi_cmd;
                H.max_thrust(recN)     = max_thrust;
                H.er_backstop(recN)    = dbg.er_backstop;
                H.cruise_latched(recN) = dbg.cruise_latched;
                H.G_sens(recN)         = dbg.G_sens;
                H.K_p(recN)            = dbg.K_p;
                H.a_snd(recN)          = a_snd;
                H.T_N(recN)            = T_N;
                H.T_full_N(recN)       = T_full_N;
                H.D_N(recN)            = D_N;
                H.L_N(recN)            = L_N;
                H.T_m(recN)            = T_m;
                H.T_full(recN)         = T_full_m;
                H.D_m(recN)            = D_m;
                H.L_m(recN)            = L_m;
                H.A(recN)              = A_net;
                H.gravDrag(recN)       = gravDrag;
                H.a_norm(recN)         = a_norm;
                H.mdot_f(recN)         = mdot_f_kg;
                H.mass(recN)           = mass;
                H.in_flare(recN)       = dbg.in_flare;
                H.in_pushover(recN)    = dbg.in_pushover;
                H.is_sat(recN)         = dbg.is_sat;
                H.end_flag(recN)       = end_flag;
            end
        end

        if isnan(M_at_hd) && dh <= 0.0
            M_at_hd   = M_true;
            gam_at_hd = gam * RAD2DEG;
        end
        if end_flag && isnan(endT)
            endT             = t;
            endH             = h;
            endM             = M_true;
            endBeforeMtFalse = max_thrust;
            if ~light
                endIdx = recN;
            end
        end
        if ~isnan(endT)
            if light
                recN = min(recN + 1, maxRec);
                traceH(recN) = h;
                traceM(recN) = M_true;
                break;
            end
            postEndCount = postEndCount + 1;
            if postEndCount > 140
                break;
            end
        end
        if dh <= 120.0 && M_true > (cfg.Md + params.dM_tol + 0.005) && ...
           abs(gam) < 2.5 * DEG && A_net > 0.2 && phi <= (phi_min + 0.015)
            overspeedLocked = true;
            if light
                recN = min(recN + 1, maxRec);
                traceH(recN) = h;
                traceM(recN) = M_true;
                break;
            end
            postEndCount = postEndCount + 1;
            if postEndCount > 110
                break;
            end
        end

        % Integrate 3-DOF equations of motion
        h   = h + V * sin(gam) * dt;
        V   = V + (A_net - gravDrag) * dt;
        gam = gam + gam_dot * dt;
        if cfg.useMassBurn
            mass = max(0.35 * cfg.mass, mass - max(0.0, mdot_f_kg) * dt);
        end

        if h > maxH, maxH = h; end
        if h < 200.0 || V < 200.0 || h > cfg.hd + 4500.0
            break;
        end
    end

    % Trim preallocated arrays
    if light
        res.traceH = traceH(1:recN);
        res.traceM = traceM(1:recN);
        res.hist   = struct();
    else
        fn = fieldnames(H);
        for k = 1:numel(fn)
            H.(fn{k}) = H.(fn{k})(1:recN);
        end
        res.hist   = H;
        res.traceH = H.h;
        res.traceM = H.M;
    end

    finalAtm = isa_atmosphere(h, cfg.lapse);
    finalM   = V / max(finalAtm.a, 1.0);
    passed   = (~isnan(endT)) && (~minMachViolated);
    osLocked = (~passed) && (~minMachViolated) && ...
               (overspeedLocked || (~isnan(M_at_hd) && M_at_hd > cfg.Md + params.dM_tol && minPhi <= phi_min + 0.02));

    res.s_climb          = params.s_climb;
    res.M_d_star         = M_d_star;
    res.endIdx           = endIdx;
    res.endT             = endT;
    res.t_hd             = t_hd;
    res.passed           = passed;
    res.overspeedLocked  = osLocked;
    res.minMachViolated  = minMachViolated;
    res.minM             = minM;
    res.maxM             = maxM;
    res.minPhi           = minPhi;
    res.maxAlphaDeg      = maxAlphaDeg;
    res.mtTransitions    = mtTransitions;
    res.rapidChatter     = rapidChatter;
    res.crawlTime        = crawlTime;
    res.climbFuel        = climbFuel;
    res.climbFuelKg      = climbFuelKg;
    res.endBeforeMtFalse = endBeforeMtFalse;
    res.cruiseLatchedEnd = gState.cruise_latched;
    res.overshoot        = max(0.0, maxH - cfg.hd);
    res.maxDhLinJump     = maxDhLinJump;
    res.gam_at_hd        = gam_at_hd;

    if ~isnan(M_at_hd), res.M_at_hd = M_at_hd; else, res.M_at_hd = finalM; end
    if ~isnan(endH),    res.dh_end  = cfg.hd - endH; else, res.dh_end = cfg.hd - h; end
    if ~isnan(endM),    res.M_end   = endM; else, res.M_end = finalM; end

    if passed
        res.status = 'pass';
    elseif minMachViolated
        res.status = 'minmach';
    elseif osLocked
        res.status = 'overspeed';
    else
        res.status = 'incomplete';
    end

    % Operating point diagnostics (including v3.2 offline inlet margin check)
    res.opBalance = compute_op_balance(cfg, aeroModel, engineModel, params.s_climb, M_d_star);
end

function alpha = solve_alpha_trim(aeroModel, ctx, L_req, alpha0, alphaMax)
% Fast damped Newton/secant solver for L(h, M, alpha) = L_req.
    alpha = min(max(alpha0, -alphaMax), alphaMax);
    dA    = 0.004; % ~0.23 deg step for slope estimate
    for it = 1:3
        ctx.alpha     = alpha;
        ctx.alpha_deg = alpha * (180.0 / pi);
        o0 = aeroModel.evalFn(ctx);
        err = o0.L - L_req;
        if abs(err) < max(5.0, 0.002 * abs(L_req))
            break;
        end
        ctx.alpha     = alpha + dA;
        ctx.alpha_deg = (alpha + dA) * (180.0 / pi);
        o1 = aeroModel.evalFn(ctx);
        dLdA = (o1.L - o0.L) / dA;
        if abs(dLdA) < 1e-3
            break;
        end
        stepA = min(max(err / dLdA, -0.15), 0.15);
        alpha = min(max(alpha - stepA, -alphaMax), alphaMax);
    end
end

function op = compute_op_balance(cfg, aeroModel, engineModel, s_climb, M_d_star)
    g0   = 9.80665;
    mass = max(cfg.mass, 1.0);

    % Evaluate start (h0, M0) at full ER (phi_max)
    atm0 = isa_atmosphere(cfg.h0, cfg.lapse);
    V0   = cfg.M0 * atm0.a;
    ctx0 = make_model_state(cfg.h0, cfg.M0, 0.0, cfg.gam0_deg * pi/180, V0, atm0, ...
                            cfg.phi_max, cfg.phi_max, cfg.phi_min, true, mass, cfg.S_ref, 0.0, cfg.modelExtras);
    if aeroModel.hasAlpha && cfg.useLiftTrim
        a0 = solve_alpha_trim(aeroModel, ctx0, mass * g0 * cos(ctx0.gamma), 0.0, cfg.alpha_max_deg * pi/180);
        ctx0.alpha = a0; ctx0.alpha_deg = a0 * 180/pi;
    end
    ae0 = aeroModel.evalFn(ctx0);
    en0 = engineModel.evalFn(ctx0);
    op.A0 = (en0.T_full * cfg.thrustScale - ae0.D * cfg.dragScale) / mass;

    % Evaluate target cruise (hd, Md) at 1-g level flight
    atmd = isa_atmosphere(cfg.hd, cfg.lapse);
    Vd   = cfg.Md * atmd.a;
    ctxd = make_model_state(cfg.hd, cfg.Md, 0.0, 0.0, Vd, atmd, ...
                            cfg.phi_max, cfg.phi_max, cfg.phi_min, true, mass, cfg.S_ref, 0.0, cfg.modelExtras);
    if aeroModel.hasAlpha && cfg.useLiftTrim
        ad = solve_alpha_trim(aeroModel, ctxd, mass * g0, 0.0, cfg.alpha_max_deg * pi/180);
        ctxd.alpha = ad; ctxd.alpha_deg = ad * 180/pi;
    end
    aed = aeroModel.evalFn(ctxd);
    endFull = engineModel.evalFn(ctxd);
    D_cruise = aed.D * cfg.dragScale;
    T_cruise_full = endFull.T_full * cfg.thrustScale;
    op.Ad = (T_cruise_full - D_cruise) / mass;
    op.alpha_cruise_deg = ctxd.alpha_deg;
    if D_cruise > 1e-6
        op.LD_cruise = (mass * g0) / D_cruise;
    else
        op.LD_cruise = NaN;
    end

    % Solve steady cruise equivalence ratio phi_cruise where T(hd, Md, phi) = D_cruise
    if T_cruise_full <= 1e-6
        op.phi_cruise = Inf;
    elseif D_cruise >= T_cruise_full
        op.phi_cruise = Inf;
    else
        % Bisection on [0.05, phi_max] works for ANY pluggable engine model!
        lo = 0.05; hi = cfg.phi_max;
        for k = 1:22
            mid = 0.5 * (lo + hi);
            ctxd.phi = mid;
            ctxd.max_thrust = false;
            em = engineModel.evalFn(ctxd);
            if em.T * cfg.thrustScale < D_cruise
                lo = mid;
            else
                hi = mid;
            end
        end
        op.phi_cruise = 0.5 * (lo + hi);
    end

    % v3.2 Offline Inlet Margin Check (no runtime floor on M_ref)
    op.M_ref_h0      = M_d_star - s_climb * max(cfg.hd - cfg.h0, 0.0);
    op.inletMarginOk = op.M_ref_h0 > cfg.M_min;
end
