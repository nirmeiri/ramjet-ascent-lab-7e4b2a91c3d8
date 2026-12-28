function ctx = make_model_state(h, M, alpha, gamma, V, atm, phi, phi_max, phi_min, max_thrust, mass, S_ref, t, extras)
% MAKE_MODEL_STATE Canonical, forward-compatible state context for pluggable models.
%   ctx = make_model_state(h, M, alpha, gamma, V, atm, phi, phi_max, phi_min, ...
%                          max_thrust, mass, S_ref, t, extras)
%
%   This struct is the extensible upgrade path ("פתח לשדרג כניסות"):
%   - Today a model can use simple signatures:
%       Aero:   [D, L] = my_aero(h, M)          or  [D, L] = my_aero(h, M, alpha)
%       Engine: T      = my_engine(h, M)        or  [T, mdot_f] = my_engine(h, M, phi)
%   - Tomorrow, upgrade to single-argument struct signatures:
%       Aero:   out = my_aero(ctx)   -> struct('D', ..., 'L', ..., 'CD', ..., 'CL', ...)
%       Engine: out = my_engine(ctx) -> struct('T', ..., 'mdot_f', ..., 'T_full', ...)
%     and read ANY atmospheric, kinematic, ER, mass, or custom ctx.extras fields
%     (e.g., beta, delta_e, Re, throttle, T_wall, cg) without changing the simulator!

    if nargin < 14 || isempty(extras)
        extras = struct();
    end

    q_bar = 0.5 * atm.rho * V * V;

    ctx.schema_version = 1;
    ctx.h              = h;                   % [m]      altitude
    ctx.M              = M;                   % [-]      Mach number
    ctx.alpha          = alpha;               % [rad]    angle of attack
    ctx.alpha_deg      = alpha * (180.0/pi);  % [deg]    angle of attack
    ctx.gamma          = gamma;               % [rad]    flight-path angle
    ctx.gamma_deg      = gamma * (180.0/pi);  % [deg]    flight-path angle
    ctx.V              = V;                   % [m/s]    true airspeed
    ctx.a_snd          = atm.a;               % [m/s]    speed of sound
    ctx.rho            = atm.rho;             % [kg/m^3] air density
    ctx.p_atm          = atm.p;               % [Pa]     static pressure
    ctx.T_atm          = atm.T;               % [K]      static temperature
    ctx.q_bar          = q_bar;               % [Pa]     dynamic pressure
    ctx.phi            = phi;                 % [-]      equivalence ratio
    ctx.phi_max        = phi_max;             % [-]      max ER cap
    ctx.phi_min        = phi_min;             % [-]      min ER lean floor
    ctx.max_thrust     = logical(max_thrust); % [bool]   guidance max_thrust flag
    ctx.mass           = mass;                % [kg]     instantaneous vehicle mass
    ctx.S_ref          = S_ref;               % [m^2]    aerodynamic reference area
    ctx.t              = t;                   % [s]      simulation time
    ctx.extras         = extras;              % [struct] user-extensible custom inputs
end
