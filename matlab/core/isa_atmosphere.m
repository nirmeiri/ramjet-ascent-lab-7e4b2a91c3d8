function atm = isa_atmosphere(h, lapse)
% ISA_ATMOSPHERE Standard atmosphere (troposphere + isothermal lower stratosphere).
%   atm = isa_atmosphere(h)
%   atm = isa_atmosphere(h, lapse)
%
%   Inputs:
%     h     - Geometric/geopotential altitude [m] (scalar or array)
%     lapse - Tropospheric temperature lapse rate [K/m] (default: 0.0065)
%
%   Outputs:
%     atm   - Struct with fields:
%               T   - Static temperature [K]
%               p   - Static pressure [Pa]
%               rho - Air density [kg/m^3]
%               a   - Speed of sound [m/s]
%
%   Pure MATLAB (zero toolboxes, 100% offline).

    if nargin < 2 || isempty(lapse)
        lapse = 0.0065;
    end

    g0      = 9.80665;
    R_air   = 287.05287;
    gam_air = 1.4;
    T0      = 288.15;
    p0      = 101325.0;

    hc  = min(max(h, 0.0), 40000.0);
    T11 = T0 - lapse * 11000.0;
    p11 = p0 * (T11 / T0).^(g0 / (R_air * lapse));

    T = zeros(size(hc));
    p = zeros(size(hc));

    inTropo = hc < 11000.0;
    if any(inTropo(:))
        ht = hc(inTropo);
        Tt = T0 - lapse .* ht;
        T(inTropo) = Tt;
        p(inTropo) = p0 .* (Tt ./ T0).^(g0 / (R_air * lapse));
    end
    if any(~inTropo(:))
        hs = hc(~inTropo);
        T(~inTropo) = T11;
        p(~inTropo) = p11 .* exp(-g0 .* (hs - 11000.0) ./ (R_air * T11));
    end

    atm.T   = T;
    atm.p   = p;
    atm.rho = p ./ (R_air .* T);
    atm.a   = sqrt(gam_air * R_air .* T);
end
