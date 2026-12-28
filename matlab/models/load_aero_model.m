function model = load_aero_model(source)
% LOAD_AERO_MODEL Universal loader for Aerodynamic (Drag + Lift) models.
%   model = load_aero_model('default')
%   model = load_aero_model('path/to/my_aero.m')
%   model = load_aero_model(@my_aero_fn)
%   model = load_aero_model('path/to/aero_table.mat')
%   model = load_aero_model('path/to/aero_table.csv')
%
%   Supported MATLAB .m function signatures (auto-detected):
%     1) Simple 2-input:    [D, L] = my_aero(h, M)              % forces [N]
%     2) Standard 3-input:  [D, L] = my_aero(h, M, alpha)       % alpha [rad]
%     3) Extensible struct: out    = my_aero(ctx)               % future-proof!
%          where out is struct('D',..., 'L',...) OR struct('CD',..., 'CL',...)
%     4) Hybrid 4-input:    [D, L] = my_aero(h, M, alpha, ctx)
%
%   Supported .mat / .csv tables:
%     - 2-D grid (h, M) -> (D, L) [N] or (CD, CL) [-]
%     - 3-D grid (h, M, alpha_deg or alpha_rad) -> (D, L) [N] or (CD, CL) [-]
%
%   Pure MATLAB R2023b+ (zero toolboxes, 100% offline).

    if nargin < 1 || isempty(source) || (ischar(source) && strcmpi(source, 'default')) || ...
       (isstring(source) && strcmpi(source, "default"))
        model.name      = 'Default Ramjet Aero (Drag + Supersonic Lift)';
        model.source    = 'default';
        model.mode      = 'builtin';
        model.signature = 'out = default_aero_model(ctx)';
        model.hasAlpha  = true;
        model.evalFn    = @default_aero_model;
        model.summary   = 'Built-in 1-g calibrated drag + supersonic CL_alpha(M) lift & induced drag';
        model.meta      = struct('builtIn', true);
        return;
    end

    if isstring(source)
        source = char(source);
    end

    if isa(source, 'function_handle')
        model = wrap_aero_function(source, func2str(source), 'function_handle');
        smoke_test_aero(model);
        return;
    end

    if ~ischar(source) || ~isfile(source)
        error('RamjetLab:AeroNotFound', 'Aerodynamic model file not found: %s', string(source));
    end

    [folder, baseName, ext] = fileparts(source);
    ext = lower(ext);

    switch ext
        case '.m'
            if ~isempty(folder)
                addpath(folder, '-end');
            end
            fh = str2func(baseName);
            model = wrap_aero_function(fh, baseName, source);
        case '.mat'
            model = load_aero_mat(source, baseName);
        case '.csv'
            model = load_aero_csv(source, baseName);
        otherwise
            error('RamjetLab:UnsupportedAeroExt', ...
                  'Unsupported aero model format "%s". Use .m, .mat, or .csv.', ext);
    end

    smoke_test_aero(model);
end

function model = wrap_aero_function(fh, nameStr, srcStr)
    % Probe signature with a clean test context
    atmT = isa_atmosphere(10000.0, 0.0065);
    ctxT = make_model_state(10000.0, 2.5, 2.0*pi/180, 0.1, 2.5*atmT.a, atmT, ...
                            0.90, 0.90, 0.35, true, 400.0, 0.12, 0.0, struct());
    try
        nIn = nargin(fh);
    catch
        nIn = -1;
    end
    try
        nOut = nargout(fh);
    catch
        nOut = -1;
    end

    % Detect calling convention
    if nIn == 1
        callStyle = 'ctx';
        hasAlpha  = true;
        sigText   = sprintf('out = %s(ctx) [extensible struct]', nameStr);
    elseif nIn == 2
        callStyle = 'hm';
        hasAlpha  = false;
        sigText   = sprintf('[D, L] = %s(h, M)', nameStr);
    elseif nIn == 3
        callStyle = 'hma';
        hasAlpha  = true;
        sigText   = sprintf('[D, L] = %s(h, M, alpha)', nameStr);
    elseif nIn >= 4
        callStyle = 'hmac';
        hasAlpha  = true;
        sigText   = sprintf('[D, L] = %s(h, M, alpha, ctx)', nameStr);
    else
        % varargin / anonymous handle: probe ctx first, then (h, M, alpha), then (h, M)
        callStyle = probe_varargin_aero(fh, ctxT);
        hasAlpha  = ~strcmp(callStyle, 'hm');
        sigText   = sprintf('%s (%s)', nameStr, callStyle);
    end

    useTwoOut = (nOut >= 2) || (nOut < 0 && ~strcmp(callStyle, 'ctx'));

    model.name      = nameStr;
    model.source    = srcStr;
    model.mode      = 'mfile';
    model.signature = sigText;
    model.hasAlpha  = hasAlpha;
    model.evalFn    = @(ctx) invoke_aero_fn(fh, callStyle, useTwoOut, ctx);
    model.summary   = sprintf('Custom MATLAB function: %s', sigText);
    model.meta      = struct('nargin', nIn, 'nargout', nOut, 'callStyle', callStyle);
end

function style = probe_varargin_aero(fh, ctxT)
    try
        o = fh(ctxT);
        if isstruct(o) || (isnumeric(o) && numel(o) >= 2)
            style = 'ctx'; return;
        end
    catch
    end
    try
        [d, l] = fh(ctxT.h, ctxT.M, ctxT.alpha); %#ok<ASGLU>
        style = 'hma'; return;
    catch
    end
    try
        [d, l] = fh(ctxT.h, ctxT.M); %#ok<ASGLU>
        style = 'hm'; return;
    catch
    end
    style = 'ctx';
end

function out = invoke_aero_fn(fh, style, useTwoOut, ctx)
    D = NaN; L = NaN; CD = NaN; CL = NaN;
    qS = max(ctx.q_bar * max(ctx.S_ref, 1e-4), 1.0);

    if strcmp(style, 'ctx')
        raw = fh(ctx);
        [D, L, CD, CL] = unpack_aero_raw(raw, qS);
    elseif useTwoOut
        try
            switch style
                case 'hm'
                    [D, L] = fh(ctx.h, ctx.M);
                case 'hma'
                    [D, L] = fh(ctx.h, ctx.M, ctx.alpha);
                case 'hmac'
                    [D, L] = fh(ctx.h, ctx.M, ctx.alpha, ctx);
            end
            CD = D / qS; CL = L / qS;
        catch
            % Fallback if user function returns a single struct or [D, L] vector
            switch style
                case 'hm',   raw = fh(ctx.h, ctx.M);
                case 'hma',  raw = fh(ctx.h, ctx.M, ctx.alpha);
                case 'hmac', raw = fh(ctx.h, ctx.M, ctx.alpha, ctx);
            end
            [D, L, CD, CL] = unpack_aero_raw(raw, qS);
        end
    else
        switch style
            case 'hm',   raw = fh(ctx.h, ctx.M);
            case 'hma',  raw = fh(ctx.h, ctx.M, ctx.alpha);
            case 'hmac', raw = fh(ctx.h, ctx.M, ctx.alpha, ctx);
        end
        [D, L, CD, CL] = unpack_aero_raw(raw, qS);
    end

    out.D  = double(D);
    out.L  = double(L);
    out.CD = double(CD);
    out.CL = double(CL);
end

function [D, L, CD, CL] = unpack_aero_raw(raw, qS)
    if isstruct(raw)
        if isfield(raw, 'D')
            D = raw.D; CD = D / qS;
        elseif isfield(raw, 'CD')
            CD = raw.CD; D = CD * qS;
        else
            error('RamjetLab:AeroOutput', 'Aero struct output must contain field "D" [N] or "CD" [-].');
        end
        if isfield(raw, 'L')
            L = raw.L; CL = L / qS;
        elseif isfield(raw, 'CL')
            CL = raw.CL; L = CL * qS;
        else
            L = 0.0; CL = 0.0;
        end
    elseif isnumeric(raw) && numel(raw) >= 2
        D = raw(1); L = raw(2);
        CD = D / qS; CL = L / qS;
    else
        error('RamjetLab:AeroOutput', 'Aero function must return [D, L], a 2-vector, or a struct with D/L (or CD/CL).');
    end
end

function model = load_aero_mat(filepath, nameStr)
    S = load(filepath);
    hGrid = pick_field(S, {'h_grid', 'h', 'alt', 'altitude'});
    MGrid = pick_field(S, {'M_grid', 'M', 'mach', 'Mach'});
    if isempty(hGrid) || isempty(MGrid)
        error('RamjetLab:AeroMatFields', ...
              'MAT aero table must define h_grid (or h) and M_grid (or M).');
    end
    hGrid = double(hGrid(:));
    MGrid = double(MGrid(:));

    aGridDeg = pick_field(S, {'alpha_deg_grid', 'alpha_deg'});
    aGridRad = pick_field(S, {'alpha_rad_grid', 'alpha_grid', 'alpha'});
    hasAlpha = ~isempty(aGridDeg) || ~isempty(aGridRad);
    if ~isempty(aGridDeg)
        aGrid = double(aGridDeg(:)) * (pi / 180.0);
    elseif ~isempty(aGridRad)
        aGrid = double(aGridRad(:));
    else
        aGrid = [];
    end

    Dtab = pick_field(S, {'D_table', 'D', 'drag'});
    Ltab = pick_field(S, {'L_table', 'L', 'lift'});
    isCoeff = false;
    if isempty(Dtab)
        Dtab = pick_field(S, {'CD_table', 'CD', 'cd'});
        Ltab = pick_field(S, {'CL_table', 'CL', 'cl'});
        isCoeff = true;
    end
    if isempty(Dtab)
        error('RamjetLab:AeroMatFields', ...
              'MAT aero table must contain (D_table, L_table) or (CD_table, CL_table).');
    end
    if isempty(Ltab)
        Ltab = zeros(size(Dtab));
    end

    SrefOverride = pick_field(S, {'S_ref', 'Sref'});

    if hasAlpha
        F_D = griddedInterpolant({hGrid, MGrid, aGrid}, double(Dtab), 'linear', 'nearest');
        F_L = griddedInterpolant({hGrid, MGrid, aGrid}, double(Ltab), 'linear', 'nearest');
        sig = 'MAT 3-D Table (h, M, alpha)';
    else
        F_D = griddedInterpolant({hGrid, MGrid}, double(Dtab), 'linear', 'nearest');
        F_L = griddedInterpolant({hGrid, MGrid}, double(Ltab), 'linear', 'nearest');
        sig = 'MAT 2-D Table (h, M)';
    end

    model.name      = nameStr;
    model.source    = filepath;
    model.mode      = 'mat';
    model.signature = sig;
    model.hasAlpha  = hasAlpha;
    model.evalFn    = @(ctx) eval_aero_interp(F_D, F_L, hasAlpha, isCoeff, SrefOverride, ctx);
    model.summary   = sprintf('%s [%s]', sig, ternary_str(isCoeff, 'CD/CL -> N', 'D/L [N]'));
    model.meta      = struct('isCoeff', isCoeff, 'hRange', [min(hGrid) max(hGrid)], 'MRange', [min(MGrid) max(MGrid)]);
end

function model = load_aero_csv(filepath, nameStr)
    T = readtable(filepath);
    vn = T.Properties.VariableNames;

    hCol = find_col(vn, {'h', 'h_m', 'alt', 'altitude'});
    MCol = find_col(vn, {'M', 'mach'});
    if isempty(hCol) || isempty(MCol)
        error('RamjetLab:AeroCsvCols', 'CSV aero table must have columns "h" and "M".');
    end

    aDegCol = find_col(vn, {'alpha_deg', 'aoa_deg'});
    aRadCol = find_col(vn, {'alpha_rad', 'alpha', 'aoa'});
    DCol    = find_col(vn, {'D', 'D_N', 'drag', 'drag_N'});
    LCol    = find_col(vn, {'L', 'L_N', 'lift', 'lift_N'});
    isCoeff = false;
    if isempty(DCol)
        DCol    = find_col(vn, {'CD', 'cd'});
        LCol    = find_col(vn, {'CL', 'cl'});
        isCoeff = true;
    end
    if isempty(DCol)
        error('RamjetLab:AeroCsvCols', 'CSV aero table must have columns (D, L) or (CD, CL).');
    end

    hVals = double(T.(hCol));
    MVals = double(T.(MCol));
    DVals = double(T.(DCol));
    if ~isempty(LCol)
        LVals = double(T.(LCol));
    else
        LVals = zeros(size(DVals));
    end

    hasAlpha = ~isempty(aDegCol) || ~isempty(aRadCol);
    if ~isempty(aDegCol)
        aVals = double(T.(aDegCol)) * (pi / 180.0);
    elseif ~isempty(aRadCol)
        aVals = double(T.(aRadCol));
    else
        aVals = [];
    end

    if hasAlpha
        [F_D, F_L, gridOk] = build_3d_interps(hVals, MVals, aVals, DVals, LVals);
        sig = ternary_str(gridOk, 'CSV 3-D Grid (h, M, alpha)', 'CSV 3-D Scattered (h, M, alpha)');
    else
        [F_D, F_L, gridOk] = build_2d_interps(hVals, MVals, DVals, LVals);
        sig = ternary_str(gridOk, 'CSV 2-D Grid (h, M)', 'CSV 2-D Scattered (h, M)');
    end

    model.name      = nameStr;
    model.source    = filepath;
    model.mode      = 'csv';
    model.signature = sig;
    model.hasAlpha  = hasAlpha;
    model.evalFn    = @(ctx) eval_aero_interp(F_D, F_L, hasAlpha, isCoeff, [], ctx);
    model.summary   = sprintf('%s [%s]', sig, ternary_str(isCoeff, 'CD/CL -> N', 'D/L [N]'));
    model.meta      = struct('isCoeff', isCoeff, 'hRange', [min(hVals) max(hVals)], 'MRange', [min(MVals) max(MVals)]);
end

function out = eval_aero_interp(F_D, F_L, hasAlpha, isCoeff, SrefOverride, ctx)
    if hasAlpha
        vD = F_D(ctx.h, ctx.M, ctx.alpha);
        vL = F_L(ctx.h, ctx.M, ctx.alpha);
    else
        vD = F_D(ctx.h, ctx.M);
        vL = F_L(ctx.h, ctx.M);
    end
    Sref = ctx.S_ref;
    if ~isempty(SrefOverride), Sref = SrefOverride; end
    qS = max(ctx.q_bar * max(Sref, 1e-4), 1.0);
    if isCoeff
        out.CD = double(vD);
        out.CL = double(vL);
        out.D  = out.CD * qS;
        out.L  = out.CL * qS;
    else
        out.D  = double(vD);
        out.L  = double(vL);
        out.CD = out.D / qS;
        out.CL = out.L / qS;
    end
end

function [F1, F2, isGrid] = build_2d_interps(x, y, v1, v2)
    ux = unique(x); uy = unique(y);
    if numel(ux) * numel(uy) == numel(x) && numel(ux) >= 2 && numel(uy) >= 2
        [~, ix] = ismember(x, ux);
        [~, iy] = ismember(y, uy);
        V1 = nan(numel(ux), numel(uy));
        V2 = nan(numel(ux), numel(uy));
        lin = sub2ind(size(V1), ix, iy);
        V1(lin) = v1; V2(lin) = v2;
        if ~any(isnan(V1(:))) && ~any(isnan(V2(:)))
            F1 = griddedInterpolant({ux, uy}, V1, 'linear', 'nearest');
            F2 = griddedInterpolant({ux, uy}, V2, 'linear', 'nearest');
            isGrid = true;
            return;
        end
    end
    F1 = scatteredInterpolant(x, y, v1, 'linear', 'nearest');
    F2 = scatteredInterpolant(x, y, v2, 'linear', 'nearest');
    isGrid = false;
end

function [F1, F2, isGrid] = build_3d_interps(x, y, z, v1, v2)
    ux = unique(x); uy = unique(y); uz = unique(z);
    if numel(ux) * numel(uy) * numel(uz) == numel(x) && numel(ux) >= 2 && numel(uy) >= 2 && numel(uz) >= 2
        [~, ix] = ismember(x, ux);
        [~, iy] = ismember(y, uy);
        [~, iz] = ismember(z, uz);
        V1 = nan(numel(ux), numel(uy), numel(uz));
        V2 = nan(numel(ux), numel(uy), numel(uz));
        lin = sub2ind(size(V1), ix, iy, iz);
        V1(lin) = v1; V2(lin) = v2;
        if ~any(isnan(V1(:))) && ~any(isnan(V2(:)))
            F1 = griddedInterpolant({ux, uy, uz}, V1, 'linear', 'nearest');
            F2 = griddedInterpolant({ux, uy, uz}, V2, 'linear', 'nearest');
            isGrid = true;
            return;
        end
    end
    F1 = scatteredInterpolant(x, y, z, v1, 'linear', 'nearest');
    F2 = scatteredInterpolant(x, y, z, v2, 'linear', 'nearest');
    isGrid = false;
end

function smoke_test_aero(model)
    atm = isa_atmosphere(10000.0, 0.0065);
    ctx = make_model_state(10000.0, 2.5, 2.0*pi/180, 0.1, 2.5*atm.a, atm, ...
                           0.90, 0.90, 0.35, true, 400.0, 0.12, 0.0, struct());
    o = model.evalFn(ctx);
    if ~isstruct(o) || ~isfield(o, 'D') || ~isfield(o, 'L') || ...
       ~isfinite(o.D) || ~isfinite(o.L)
        error('RamjetLab:AeroSmokeTest', 'Loaded aero model returned non-finite D or L during validation.');
    end
end

function val = pick_field(S, names)
    val = [];
    fn = fieldnames(S);
    for i = 1:numel(names)
        idx = find(strcmpi(fn, names{i}), 1);
        if ~isempty(idx)
            val = S.(fn{idx});
            return;
        end
    end
end

function col = find_col(vn, names)
    col = '';
    for i = 1:numel(names)
        idx = find(strcmpi(vn, names{i}), 1);
        if ~isempty(idx)
            col = vn{idx};
            return;
        end
    end
end

function s = ternary_str(cond, a, b)
    if cond, s = a; else, s = b; end
end
