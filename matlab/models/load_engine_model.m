function model = load_engine_model(source)
% LOAD_ENGINE_MODEL Universal loader for Propulsion / Engine models.
%   model = load_engine_model('default')
%   model = load_engine_model('path/to/my_engine.m')
%   model = load_engine_model(@my_engine_fn)
%   model = load_engine_model('path/to/engine_table.mat')
%   model = load_engine_model('path/to/engine_table.csv')
%
%   Supported MATLAB .m function signatures (auto-detected):
%     1) Simple 2-input (start here!):
%          T           = my_engine(h, M)          % full thrust [N] (ER scaled automatically)
%          [T, mdot_f] = my_engine(h, M)          % optional fuel flow [kg/s]
%     2) ER-aware 3-input:
%          T           = my_engine(h, M, phi)
%          [T, mdot_f] = my_engine(h, M, phi)
%     3) Extensible struct (upgrade anytime with zero simulator edits!):
%          out = my_engine(ctx)                   % reads h, M, phi, alpha, T_atm, p_atm, extras...
%          returns scalar T [N] OR struct('T', ..., 'T_full', ..., 'mdot_f', ...)
%     4) Hybrid 4-input:
%          [T, mdot_f] = my_engine(h, M, phi, ctx)
%
%   Supported .mat / .csv tables:
%     - 2-D grid (h, M) -> T [N] (and optional mdot_f [kg/s]), with auto ER scaling
%     - 3-D grid (h, M, phi) -> T [N] (and optional mdot_f [kg/s]), native ER
%
%   Pure MATLAB R2023b+ (zero toolboxes, 100% offline).

    if nargin < 1 || isempty(source) || (ischar(source) && strcmpi(source, 'default')) || ...
       (isstring(source) && strcmpi(source, "default"))
        model.name      = 'Default Ramjet Engine (Closed-Loop ER)';
        model.source    = 'default';
        model.mode      = 'builtin';
        model.signature = 'out = default_engine_model(ctx)';
        model.nativeER  = true;
        model.evalFn    = @default_engine_model;
        model.summary   = 'Built-in v3.2 ramjet thrust & closed-loop ER throttling model';
        model.meta      = struct('builtIn', true);
        return;
    end

    if isstring(source)
        source = char(source);
    end

    if isa(source, 'function_handle')
        model = wrap_engine_function(source, func2str(source), 'function_handle');
        smoke_test_engine(model);
        return;
    end

    if ~ischar(source) || ~isfile(source)
        error('RamjetLab:EngineNotFound', 'Engine model file not found: %s', string(source));
    end

    [folder, baseName, ext] = fileparts(source);
    ext = lower(ext);

    switch ext
        case '.m'
            if ~isempty(folder)
                addpath(folder, '-end');
            end
            fh = str2func(baseName);
            model = wrap_engine_function(fh, baseName, source);
        case '.mat'
            model = load_engine_mat(source, baseName);
        case '.csv'
            model = load_engine_csv(source, baseName);
        otherwise
            error('RamjetLab:UnsupportedEngineExt', ...
                  'Unsupported engine model format "%s". Use .m, .mat, or .csv.', ext);
    end

    smoke_test_engine(model);
end

function model = wrap_engine_function(fh, nameStr, srcStr)
    atmT = isa_atmosphere(10000.0, 0.0065);
    ctxT = make_model_state(10000.0, 2.5, 0.0, 0.1, 2.5*atmT.a, atmT, ...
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

    if nIn == 1
        callStyle = 'ctx';
        nativeER  = true;
        sigText   = sprintf('out = %s(ctx) [extensible struct]', nameStr);
    elseif nIn == 2
        callStyle = 'hm';
        nativeER  = false;
        sigText   = sprintf('T = %s(h, M) [auto ER scaling]', nameStr);
    elseif nIn == 3
        callStyle = 'hmp';
        nativeER  = true;
        sigText   = sprintf('T = %s(h, M, phi) [native ER]', nameStr);
    elseif nIn >= 4
        callStyle = 'hmpc';
        nativeER  = true;
        sigText   = sprintf('T = %s(h, M, phi, ctx) [native ER]', nameStr);
    else
        callStyle = probe_varargin_engine(fh, ctxT);
        nativeER  = ~strcmp(callStyle, 'hm');
        sigText   = sprintf('%s (%s)', nameStr, callStyle);
    end

    hasMdotOut = (nOut >= 2);

    model.name      = nameStr;
    model.source    = srcStr;
    model.mode      = 'mfile';
    model.signature = sigText;
    model.nativeER  = nativeER;
    model.evalFn    = @(ctx) invoke_engine_fn(fh, callStyle, hasMdotOut, ctx);
    model.summary   = sprintf('Custom MATLAB function: %s', sigText);
    model.meta      = struct('nargin', nIn, 'nargout', nOut, 'callStyle', callStyle, 'nativeER', nativeER);
end

function style = probe_varargin_engine(fh, ctxT)
    try
        o = fh(ctxT);
        if isstruct(o) || (isnumeric(o) && isscalar(o))
            style = 'ctx'; return;
        end
    catch
    end
    try
        t = fh(ctxT.h, ctxT.M, ctxT.phi); %#ok<NASGU>
        style = 'hmp'; return;
    catch
    end
    try
        t = fh(ctxT.h, ctxT.M); %#ok<NASGU>
        style = 'hm'; return;
    catch
    end
    style = 'ctx';
end

function out = invoke_engine_fn(fh, style, hasMdotOut, ctx)
    g0      = 9.80665;
    Isp_est = 1150.0;
    fPhi    = er_throttle_factor(ctx.phi, ctx.phi_max);

    switch style
        case 'hm'
            if hasMdotOut
                [T_full, mdot_full] = fh(ctx.h, ctx.M);
                T_full = double(T_full);
                T      = T_full * fPhi;
                mdot_f = double(mdot_full) * (ctx.phi / max(ctx.phi_max, 0.1));
            else
                raw = fh(ctx.h, ctx.M);
                [T_full, ~, mdot_full] = unpack_engine_raw(raw, g0, Isp_est);
                T      = T_full * fPhi;
                mdot_f = mdot_full * (ctx.phi / max(ctx.phi_max, 0.1));
            end

        case 'hmp'
            if hasMdotOut
                [T, mdot_f] = fh(ctx.h, ctx.M, ctx.phi);
                T = double(T); mdot_f = double(mdot_f);
                if abs(ctx.phi - ctx.phi_max) < 1e-6
                    T_full = T;
                else
                    [T_full, ~] = fh(ctx.h, ctx.M, ctx.phi_max);
                    T_full = double(T_full);
                end
            else
                raw = fh(ctx.h, ctx.M, ctx.phi);
                [T, T_full, mdot_f] = unpack_engine_raw(raw, g0, Isp_est);
                if isnan(T_full)
                    if abs(ctx.phi - ctx.phi_max) < 1e-6
                        T_full = T;
                    else
                        rawF = fh(ctx.h, ctx.M, ctx.phi_max);
                        [T_full, ~, ~] = unpack_engine_raw(rawF, g0, Isp_est);
                    end
                end
            end

        case 'hmpc'
            if hasMdotOut
                [T, mdot_f] = fh(ctx.h, ctx.M, ctx.phi, ctx);
                T = double(T); mdot_f = double(mdot_f);
                if abs(ctx.phi - ctx.phi_max) < 1e-6
                    T_full = T;
                else
                    ctxF = ctx; ctxF.phi = ctx.phi_max; ctxF.max_thrust = true;
                    [T_full, ~] = fh(ctx.h, ctx.M, ctx.phi_max, ctxF);
                    T_full = double(T_full);
                end
            else
                raw = fh(ctx.h, ctx.M, ctx.phi, ctx);
                [T, T_full, mdot_f] = unpack_engine_raw(raw, g0, Isp_est);
                if isnan(T_full)
                    ctxF = ctx; ctxF.phi = ctx.phi_max; ctxF.max_thrust = true;
                    rawF = fh(ctx.h, ctx.M, ctx.phi_max, ctxF);
                    [T_full, ~, ~] = unpack_engine_raw(rawF, g0, Isp_est);
                end
            end

        case 'ctx'
            raw = fh(ctx);
            [T, T_full, mdot_f] = unpack_engine_raw(raw, g0, Isp_est);
            if isnan(T_full)
                if abs(ctx.phi - ctx.phi_max) < 1e-6
                    T_full = T;
                else
                    ctxF = ctx; ctxF.phi = ctx.phi_max; ctxF.max_thrust = true;
                    rawF = fh(ctxF);
                    [T_full, ~, ~] = unpack_engine_raw(rawF, g0, Isp_est);
                end
            end
    end

    out.T      = max(0.0, double(T));
    out.T_full = max(0.0, double(T_full));
    out.mdot_f = max(0.0, double(mdot_f));
end

function [T, T_full, mdot_f] = unpack_engine_raw(raw, g0, Isp_est)
    T_full = NaN;
    if isstruct(raw)
        if isfield(raw, 'T')
            T = double(raw.T);
        elseif isfield(raw, 'thrust')
            T = double(raw.thrust);
        else
            error('RamjetLab:EngineOutput', 'Engine struct output must contain field "T" [N].');
        end
        if isfield(raw, 'T_full')
            T_full = double(raw.T_full);
        end
        if isfield(raw, 'mdot_f')
            mdot_f = double(raw.mdot_f);
        else
            mdot_f = max(0.0, T) / (Isp_est * g0);
        end
    elseif isnumeric(raw) && isscalar(raw)
        T      = double(raw);
        mdot_f = max(0.0, T) / (Isp_est * g0);
    elseif isnumeric(raw) && numel(raw) >= 2
        T      = double(raw(1));
        mdot_f = double(raw(2));
    else
        error('RamjetLab:EngineOutput', 'Engine function must return scalar T [N], [T, mdot_f], or struct(''T'',...).');
    end
end

function model = load_engine_mat(filepath, nameStr)
    S = load(filepath);
    hGrid = pick_field(S, {'h_grid', 'h', 'alt', 'altitude'});
    MGrid = pick_field(S, {'M_grid', 'M', 'mach', 'Mach'});
    Ttab  = pick_field(S, {'T_table', 'T', 'thrust', 'T_N'});
    if isempty(hGrid) || isempty(MGrid) || isempty(Ttab)
        error('RamjetLab:EngineMatFields', ...
              'MAT engine table must define h_grid (or h), M_grid (or M), and T_table (or T).');
    end
    hGrid   = double(hGrid(:));
    MGrid   = double(MGrid(:));
    phiGrid = pick_field(S, {'phi_grid', 'phi', 'er_grid', 'ER'});
    mdotTab = pick_field(S, {'mdot_f_table', 'mdot_f', 'fuel_flow'});

    hasPhi = ~isempty(phiGrid);
    if hasPhi
        phiGrid = double(phiGrid(:));
        F_T = griddedInterpolant({hGrid, MGrid, phiGrid}, double(Ttab), 'linear', 'nearest');
        if ~isempty(mdotTab)
            F_M = griddedInterpolant({hGrid, MGrid, phiGrid}, double(mdotTab), 'linear', 'nearest');
        else
            F_M = [];
        end
        sig = 'MAT 3-D Table (h, M, phi) [native ER]';
    else
        F_T = griddedInterpolant({hGrid, MGrid}, double(Ttab), 'linear', 'nearest');
        if ~isempty(mdotTab)
            F_M = griddedInterpolant({hGrid, MGrid}, double(mdotTab), 'linear', 'nearest');
        else
            F_M = [];
        end
        sig = 'MAT 2-D Table (h, M) [auto ER scaling]';
    end

    model.name      = nameStr;
    model.source    = filepath;
    model.mode      = 'mat';
    model.signature = sig;
    model.nativeER  = hasPhi;
    model.evalFn    = @(ctx) eval_engine_interp(F_T, F_M, hasPhi, ctx);
    model.summary   = sig;
    model.meta      = struct('hasPhi', hasPhi, 'hRange', [min(hGrid) max(hGrid)], 'MRange', [min(MGrid) max(MGrid)]);
end

function model = load_engine_csv(filepath, nameStr)
    Tbl = readtable(filepath);
    vn  = Tbl.Properties.VariableNames;

    hCol = find_col(vn, {'h', 'h_m', 'alt', 'altitude'});
    MCol = find_col(vn, {'M', 'mach'});
    TCol = find_col(vn, {'T', 'T_N', 'thrust', 'thrust_N'});
    if isempty(hCol) || isempty(MCol) || isempty(TCol)
        error('RamjetLab:EngineCsvCols', 'CSV engine table must have columns "h", "M", and "T".');
    end

    phiCol  = find_col(vn, {'phi', 'er'});
    mdotCol = find_col(vn, {'mdot_f', 'fuel_flow', 'mdot'});

    hVals = double(Tbl.(hCol));
    MVals = double(Tbl.(MCol));
    TVals = double(Tbl.(TCol));
    hasM  = ~isempty(mdotCol);
    if hasM, mVals = double(Tbl.(mdotCol)); else, mVals = []; end

    hasPhi = ~isempty(phiCol);
    if hasPhi
        pVals = double(Tbl.(phiCol));
        [F_T, gridOk] = build_interp_3d(hVals, MVals, pVals, TVals);
        if hasM, [F_M, ~] = build_interp_3d(hVals, MVals, pVals, mVals); else, F_M = []; end
        sig = ternary_str(gridOk, 'CSV 3-D Grid (h, M, phi) [native ER]', 'CSV 3-D Scattered (h, M, phi)');
    else
        [F_T, gridOk] = build_interp_2d(hVals, MVals, TVals);
        if hasM, [F_M, ~] = build_interp_2d(hVals, MVals, mVals); else, F_M = []; end
        sig = ternary_str(gridOk, 'CSV 2-D Grid (h, M) [auto ER scaling]', 'CSV 2-D Scattered (h, M)');
    end

    model.name      = nameStr;
    model.source    = filepath;
    model.mode      = 'csv';
    model.signature = sig;
    model.nativeER  = hasPhi;
    model.evalFn    = @(ctx) eval_engine_interp(F_T, F_M, hasPhi, ctx);
    model.summary   = sig;
    model.meta      = struct('hasPhi', hasPhi, 'hRange', [min(hVals) max(hVals)], 'MRange', [min(MVals) max(MVals)]);
end

function out = eval_engine_interp(F_T, F_M, hasPhi, ctx)
    g0      = 9.80665;
    Isp_est = 1150.0;
    if hasPhi
        T      = max(0.0, double(F_T(ctx.h, ctx.M, ctx.phi)));
        T_full = max(0.0, double(F_T(ctx.h, ctx.M, ctx.phi_max)));
        if ~isempty(F_M)
            mdot_f = max(0.0, double(F_M(ctx.h, ctx.M, ctx.phi)));
        else
            mdot_f = T / (Isp_est * g0);
        end
    else
        T_full = max(0.0, double(F_T(ctx.h, ctx.M)));
        fPhi   = er_throttle_factor(ctx.phi, ctx.phi_max);
        T      = T_full * fPhi;
        if ~isempty(F_M)
            mdot_f = max(0.0, double(F_M(ctx.h, ctx.M))) * (ctx.phi / max(ctx.phi_max, 0.1));
        else
            mdot_f = T / (Isp_est * g0);
        end
    end
    out.T      = T;
    out.T_full = T_full;
    out.mdot_f = mdot_f;
end

function fPhi = er_throttle_factor(phi, phi_max)
    fPhi = (max(0.0, (phi - 0.05) / max(phi_max - 0.05, 0.05)))^0.85;
end

function [F, isGrid] = build_interp_2d(x, y, v)
    ux = unique(x); uy = unique(y);
    if numel(ux) * numel(uy) == numel(x) && numel(ux) >= 2 && numel(uy) >= 2
        [~, ix] = ismember(x, ux);
        [~, iy] = ismember(y, uy);
        V = nan(numel(ux), numel(uy));
        V(sub2ind(size(V), ix, iy)) = v;
        if ~any(isnan(V(:)))
            F = griddedInterpolant({ux, uy}, V, 'linear', 'nearest');
            isGrid = true;
            return;
        end
    end
    F = scatteredInterpolant(x, y, v, 'linear', 'nearest');
    isGrid = false;
end

function [F, isGrid] = build_interp_3d(x, y, z, v)
    ux = unique(x); uy = unique(y); uz = unique(z);
    if numel(ux) * numel(uy) * numel(uz) == numel(x) && numel(ux) >= 2 && numel(uy) >= 2 && numel(uz) >= 2
        [~, ix] = ismember(x, ux);
        [~, iy] = ismember(y, uy);
        [~, iz] = ismember(z, uz);
        V = nan(numel(ux), numel(uy), numel(uz));
        V(sub2ind(size(V), ix, iy, iz)) = v;
        if ~any(isnan(V(:)))
            F = griddedInterpolant({ux, uy, uz}, V, 'linear', 'nearest');
            isGrid = true;
            return;
        end
    end
    F = scatteredInterpolant(x, y, z, v, 'linear', 'nearest');
    isGrid = false;
end

function smoke_test_engine(model)
    atm = isa_atmosphere(10000.0, 0.0065);
    ctx = make_model_state(10000.0, 2.5, 0.0, 0.1, 2.5*atm.a, atm, ...
                           0.90, 0.90, 0.35, true, 400.0, 0.12, 0.0, struct());
    o1 = model.evalFn(ctx);
    ctx.phi = 0.60; ctx.max_thrust = false;
    o2 = model.evalFn(ctx);
    if ~isstruct(o1) || ~isfinite(o1.T) || ~isfinite(o1.T_full) || ~isfinite(o2.T)
        error('RamjetLab:EngineSmokeTest', 'Loaded engine model returned non-finite thrust during validation.');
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
