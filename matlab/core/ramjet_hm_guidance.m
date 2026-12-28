function [gamma_cmd, max_thrust, end_flag, state, dbg] = ramjet_hm_guidance(in, params, state, dt)
% RAMJET_HM_GUIDANCE Phase 2 Ramjet Ascent Guidance (Specification v3.2).
%   [gamma_cmd, max_thrust, end_flag, state] = ramjet_hm_guidance(in, params, state, dt)
%   [gamma_cmd, max_thrust, end_flag, state, dbg] = ramjet_hm_guidance(...)
%
%   Implements Ascent Guidance Specification v3.2 Section 5 verbatim when
%   optional audit flags (stickyBackstopBug, buggyCapture, v21Flare) are false
%   and dM_flare == 0.
%
%   Inputs:
%     in     - Struct with fields: h [m], M [-], gamma [rad], a_snd [m/s]
%     params - Struct from ramjet_hm_guidance_init
%     state  - Persistent guidance state struct (pass struct() on first call)
%     dt     - Guidance time step [s]
%
%   Outputs:
%     gamma_cmd  - Commanded flight-path angle [rad]
%     max_thrust - Logical flag: true -> full ER (phi_max); false -> ER Mach-hold
%     end_flag   - Logical flag: true when inside terminal cruise-entry box
%     state      - Updated guidance state struct
%     dbg        - Optional diagnostic struct for telemetry/plotting

    g0 = 9.80665;

    if ~isfield(state, 'initialized') || ~state.initialized
        state.gamma_trim     = min(max(min(in.gamma, params.gamma_init), ...
                                       params.gam_min), params.gam_max);
        state.cruise_latched = false;
        state.er_backstop    = false;   % max_thrust begins true
        state.initialized    = true;
    end

    % Optional lab/audit flags (all false in verbatim v3.2)
    dM_flare   = 0.0;
    stickyBug  = false;
    buggyCap   = false;
    v21Flare   = false;
    if isfield(params, 'dM_flare'),          dM_flare  = params.dM_flare;          end
    if isfield(params, 'stickyBackstopBug'), stickyBug = params.stickyBackstopBug; end
    if isfield(params, 'buggyCapture'),      buggyCap  = params.buggyCapture;      end
    if isfield(params, 'v21Flare'),          v21Flare  = params.v21Flare;          end

    dh    = params.h_d - in.h;
    a_snd = max(in.a_snd, 1.0);
    V     = max(in.M * a_snd, 1.0);

    % Latch cruise altitude hold permanently once h_d is crossed
    if ~buggyCap && dh <= 0.0
        state.cruise_latched = true;
    end

    % 1. Target-anchored (h, M) climb schedule (anchored directly on M_d in v3.2)
    M_d_star = params.M_d - dM_flare;
    M_ref    = M_d_star - params.s_climb * max(dh, 0.0);
    e_M      = in.M - M_ref;

    % 2. Gain-scheduled PI climb regulation (no Mach differentiation)
    G_sens          = (g0 / a_snd) + params.s_climb * V;
    K_p             = params.omega_c / (G_sens * max(cos(in.gamma), 0.2));
    gamma_climb_raw = state.gamma_trim + K_p * e_M;
    gamma_climb     = min(max(gamma_climb_raw, params.gam_min), params.gam_max);

    % 3. C1-smooth linear-parabolic flare curve
    dh_lin = params.a_flare / (V^2 * params.K_h^2);
    if v21Flare
        if dh > 0.0
            arg         = params.a_flare * dh / (2.0 * V^2);
            gamma_flare = 2.0 * asin(min(1.0, sqrt(max(arg, 0.0))));
        else
            gamma_flare = max(params.K_h * dh, -params.gam_over_max);
        end
    else
        if dh > dh_lin
            arg         = params.a_flare * (dh - 0.5 * dh_lin) / (2.0 * V^2);
            gamma_flare = 2.0 * asin(min(1.0, sqrt(max(arg, 0.0))));
        else
            gamma_flare = max(params.K_h * dh, -params.gam_over_max);
        end
    end

    % 4. Evaluate ER overspeed backstop BEFORE selecting gamma_cmd (v3.2 single-owner)
    gam_cap_hi = min(params.gam_max, gamma_flare);
    dM_clear   = params.dM_clear;
    if stickyBug
        dM_clear = 0.01; % legacy v3.1 hysteresis band
    end

    if state.cruise_latched
        state.er_backstop = false;
    elseif ~state.er_backstop
        if (in.M >= params.M_d + params.dM_guard) || ...
           (in.M >= params.M_d && gamma_climb_raw >= gam_cap_hi)
            state.er_backstop = true;
        end
    else
        if (in.M <= params.M_d - dM_clear) && ...
           (gamma_climb_raw < gam_cap_hi - params.dgam_clear)
            state.er_backstop = false;
        end
    end

    if buggyCap
        in_flare  = (gamma_flare <= gamma_climb) || (dh <= dh_lin);
        if dh <= dh_lin
            gamma_cmd = gamma_flare;
        else
            gamma_cmd = min(gamma_climb, gamma_flare);
        end
    elseif state.cruise_latched
        in_flare  = true;
        gamma_cmd = gam_cap_hi;     % min(gamma_flare, params.gam_max)
    elseif ~stickyBug && state.er_backstop
        in_flare  = (gamma_flare <= params.gam_max);
        gamma_cmd = gam_cap_hi;     % ER holds M_d; gamma rides climb/flare ceiling
    else
        in_flare  = (gamma_flare <= gamma_climb);
        gamma_cmd = min(gamma_climb, gamma_flare);
    end

    max_thrust = ~(state.cruise_latched || state.er_backstop);

    % 5. Gated integral trim update (anti-windup + ER ownership lock)
    in_pushover = abs(in.gamma - gamma_cmd) > params.gam_track_tol;
    is_sat      = (gamma_climb_raw > params.gam_max && e_M > 0.0) || ...
                  (gamma_climb_raw < params.gam_min && e_M < 0.0);

    if (~in_pushover) && (~in_flare) && (~is_sat) && max_thrust
        state.gamma_trim = min(max(state.gamma_trim + (params.omega_i * K_p * e_M) * dt, ...
                                   params.gam_min), params.gam_max);
    end

    % 6. Cruise-entry flag
    end_flag = (abs(dh) <= params.dh_tol) && ...
               (abs(params.M_d - in.M) <= params.dM_tol) && ...
               (abs(in.gamma) <= params.dgam_tol);

    if nargout >= 5
        dbg.dh              = dh;
        dbg.dh_lin          = dh_lin;
        dbg.M_ref           = M_ref;
        dbg.e_M             = e_M;
        dbg.G_sens          = G_sens;
        dbg.K_p             = K_p;
        dbg.gamma_climb_raw = gamma_climb_raw;
        dbg.gamma_climb     = gamma_climb;
        dbg.gamma_flare     = gamma_flare;
        dbg.gam_cap_hi      = gam_cap_hi;
        dbg.in_flare        = in_flare;
        dbg.in_pushover     = in_pushover;
        dbg.is_sat          = is_sat;
        dbg.cruise_latched  = state.cruise_latched;
        dbg.er_backstop     = state.er_backstop;
        dbg.gamma_trim      = state.gamma_trim;
    end
end
