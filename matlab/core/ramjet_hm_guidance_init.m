function params = ramjet_hm_guidance_init(h_d, M_d, h_0_nom, M_0_nom)
% RAMJET_HM_GUIDANCE_INIT Initialize Phase 2 Ramjet Ascent Guidance (v3.2).
%   params = ramjet_hm_guidance_init(h_d, M_d, h_0_nom, M_0_nom)
%
%   Matches Ascent Guidance Specification v3.2 Section 5 verbatim.
%   Optional simulation/audit override fields are initialized cleanly to
%   their nominal v3.2 values (dM_flare = 0, legacy bug toggles = false).

    if nargin < 1 || isempty(h_d),     h_d     = 16000.0; end
    if nargin < 2 || isempty(M_d),     M_d     = 2.90;    end
    if nargin < 3 || isempty(h_0_nom), h_0_nom = 2100.0;  end
    if nargin < 4 || isempty(M_0_nom), M_0_nom = 2.10;    end

    g0 = 9.80665;

    params.h_d = h_d;                           % [m]   target cruise altitude
    params.M_d = M_d;                           % [-]   target cruise Mach

    % Seed climb slope once from NOMINAL mission (do not re-seed on dispersed M_0)
    params.s_climb = max((params.M_d - M_0_nom) / max(h_d - h_0_nom, 1000.0), 1e-5); % [Mach/m]

    % Loop tuning (omega_i fixed to 0.20*omega_c)
    params.omega_c = 0.10;                      % [rad/s]
    params.omega_i = 0.20 * params.omega_c;     % [rad/s]

    % C1 flare parameters
    params.a_flare = 0.8 * g0;                  % [m/s^2] (raise to 1.0-1.2*g0 for wider high-T margin)
    params.K_h     = deg2rad(0.03);             % [rad/m] (zeta ~ 0.61 at V=850, tau_gam=1.5s)

    % ER coordination & overspeed backstop hysteresis (v3.2)
    params.phi_max    = 0.90;                   % [-] shared external-ER cap (unused inside guidance)
    params.dM_guard   = 0.05;                   % [-] drop max_thrust if M >= M_d + dM_guard
    params.dM_clear   = 0.025;                  % [-] hysteresis band below M_d (>= 5*sigma_M)
    params.dgam_clear = deg2rad(2.0);           % [rad] hysteresis below climb angle cap

    % Limits & gating
    params.gamma_init    = deg2rad(10.0);       % [rad]
    params.gam_min       = deg2rad(0.0);        % [rad] (level floor prevents diving & dh_lin step)
    params.gam_max       = deg2rad(30.0);       % [rad]
    params.gam_over_max  = deg2rad(2.0);        % [rad]
    params.gam_track_tol = deg2rad(2.0);        % [rad]

    % Cruise-entry box
    params.dh_tol   = 150.0;                    % [m]
    params.dM_tol   = 0.03;                     % [-]
    params.dgam_tol = deg2rad(1.0);             % [rad]

    % Optional lab extensions (all zero/false in verbatim v3.2)
    params.dM_flare          = 0.0;             % [-] optional v3.0 flare bias for comparison
    params.stickyBackstopBug = false;           % legacy v3.1 audit toggle
    params.buggyCapture      = false;           % legacy dh <= dh_lin audit toggle
    params.v21Flare          = false;           % legacy v2.1 parabolic flare toggle
end
