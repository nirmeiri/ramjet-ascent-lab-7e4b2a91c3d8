function cfg = default_sim_config()
% DEFAULT_SIM_CONFIG Default v3.2 Ramjet Ascent simulation configuration.
%   cfg = default_sim_config()
%
%   Includes operating-point parameters, closed-loop ER settings, vehicle
%   reference mass/area for pluggable Aero & Engine models, and v3.2 audit flags.

    % Operating point (h0, M0, gam0 -> hd, Md)
    cfg.h0       = 2100.0;     % [m]   initial altitude
    cfg.M0       = 2.10;       % [-]   initial Mach
    cfg.h0_nom   = 2100.0;     % [m]   nominal h0 used to seed s_climb
    cfg.M0_nom   = 2.10;       % [-]   nominal M0 used to seed s_climb
    cfg.gam0_deg = 15.0;       % [deg] initial flight-path angle
    cfg.hd       = 16000.0;    % [m]   target cruise altitude
    cfg.Md       = 2.90;       % [-]   target cruise Mach

    % Vehicle reference geometry & mass (used by pluggable Aero/Engine models)
    cfg.mass          = 400.0; % [kg]  vehicle reference mass
    cfg.S_ref         = 0.12;  % [m^2] aerodynamic reference area
    cfg.alpha_max_deg = 15.0;  % [deg] trim angle-of-attack clamp
    cfg.useLiftTrim   = true;  % solve L(h, M, alpha) = m*(g*cos(gam) + V*gam_dot)
    cfg.useMassBurn   = false; % if true, integrate dm/dt = -mdot_f during climb

    % Envelope & closed-loop ER limits
    cfg.M_min    = 1.80;       % [-]   inlet unstart minimum Mach (offline check in v3.2)
    cfg.phi_max  = 0.90;       % [-]   max equivalence ratio
    cfg.phi_min  = 0.35;       % [-]   lean-blowout minimum equivalence ratio
    cfg.tau_phi  = 0.50;       % [s]   fuel/ER actuator first-order lag
    cfg.dM_guard = 0.05;       % [-]   overspeed backstop guard above M_d
    cfg.er_kp    = 4.0;        % [1/M] external ER Mach-hold proportional gain
    cfg.er_ki    = 1.5;        % [1/(M*s)] external ER Mach-hold integral gain

    % Plant multipliers (applied on top of whichever Aero/Engine model is loaded)
    cfg.thrustScale = 1.00;    % [-]   multiplicative thrust dispersion/scaling
    cfg.dragScale   = 1.00;    % [-]   multiplicative drag dispersion/scaling

    % Guidance & autopilot parameters (v3.2 defaults)
    cfg.dM_flare  = 0.00;      % [-]   v3.2 = 0 (M_d-anchored)
    cfg.a_flare_g = 0.80;      % [g0]  C1 flare normal acceleration
    cfg.omega_c   = 0.10;      % [rad/s] climb PI crossover bandwidth
    cfg.tau_gam   = 1.50;      % [s]   flight-path autopilot lag
    cfg.sigma_M   = 0.000;     % [-]   Mach measurement noise std dev
    cfg.lapse     = 0.0065;    % [K/m] tropospheric lapse rate
    cfg.seed      = 1337;      % [-]   PRNG seed for repeatable noise

    % Terminal capture window (end_flag box tolerances)
    cfg.dh_tol       = 150.0;  % [m]   |h_d - h| <= dh_tol
    cfg.dM_tol       = 0.03;   % [-]   |M_d - M| <= dM_tol
    cfg.dgam_tol_deg = 1.0;    % [deg] |gamma|   <= dgam_tol_deg

    % Legacy comparison / audit bug flags (all false in clean v3.2)
    cfg.stickyBackstopBug = false;
    cfg.buggyCapture      = false;
    cfg.v21Flare          = false;
    cfg.reseedBug         = false;

    % Extensible user struct forwarded into ctx.extras for upgraded custom models
    cfg.modelExtras = struct();
end
