classdef RamjetAscentLabApp < handle
% RAMJETASCENTLABAPP Interactive Offline MATLAB R2023b+ Ramjet Ascent Lab (v3.2).
%   app = RamjetAscentLabApp()
%
%   6-tab interactive engineering workstation (100% pure base MATLAB,
%   zero external toolboxes, zero internet required):
%     Tab 1: 3-DOF Simulator (all 6 presets, gamma_0 control, terminal box
%            window controls, 5 live plots including vehicle forces & phi(t))
%     Tab 2: Monte Carlo Dispersion Lab (4 presets, 4 plots, run inspector)
%     Tab 3: C1 Flare Microscope, Flare Race & Pull-Up Mach Surge (3 plots)
%     Tab 4: Analytical Bode Stability & Troposphere Gain Ratio (3 plots)
%     Tab 5: Pluggable Aero (Drag+Lift) & Engine ((h,M)->T + ctx) Models,
%            extensible ctx.extras editor, single-point probe & 3 envelope maps
%     Tab 6: Legacy Bug Audit Lab, Verification Checklist & live v3.2 MATLAB code
%
%   Persistent bottom bar ALWAYS displays the active physical & guidance equations.
%
%   Programmatic API:
%     app.setAeroModel(pathOrHandle)
%     app.setEngineModel(pathOrHandle)
%     app.setModelExtras(extrasStruct)
%     out = app.getResults()

    properties (Access = public)
        Fig
        Cfg
        McCfg
        AeroModel
        EngineModel
        SimRes
        GhostRes
        ShowGhost    logical = true
        McRes
        McDirty      logical = true
        ScrubFrac    double  = 1.0
        Playing      logical = false
        PlaySpeed    double  = 4.0
        PlayTimer
    end

    properties (Access = private)
        RootDir      char
        % Global UI handles
        Tabs
        LblActiveModels
        BtnGhost
        EqCol1
        EqCol2
        EqCol3

        % Tab 1 UI handles
        SimCtrl      struct
        SldGam0
        LblOpBalance
        LblSimKpi
        LblSimInsight
        LblModeBadge
        LblTime
        SldScrub
        BtnPlay
        DdSpeed
        AxPhase
        AxMach
        AxGamma
        AxVeh
        AxThrust

        % Tab 2 UI handles
        McCtrl       struct
        DdMcN
        SpnMcSelect
        LblMcKpi
        LblMcInspect
        AxMcSpag
        AxMcBull
        AxMcEnv
        AxMcHist

        % Tab 3 UI handles
        FlCtrl       struct
        SldFlProbe
        LblFlProbe
        LblFlKpi
        LblFlInsight
        AxFlCurve
        AxFlRace
        AxFlSurge

        % Tab 4 UI handles
        BdCtrl       struct
        LblBdKpi
        LblBdInsight
        AxBdPhase
        AxBdMag
        AxTropo

        % Tab 5 UI handles (Models & Envelope)
        LblAeroInfo
        LblEngInfo
        TxtExtras
        ProbeCtrl    struct
        LblProbeOut
        DdAeroMapMode
        AxMapThrust
        AxMapAero
        AxMapExcess
        ModelsDirty  logical = true

        % Tab 6 UI handles (Audit & Code)
        ChkSticky
        ChkDhLin
        ChkV21Fl
        ChkReseed
        TblChecks
        TxtLiveCode
        LblCodeTelemetry
    end

    methods (Access = public)
        function app = RamjetAscentLabApp()
            app.RootDir     = fileparts(fileparts(mfilename('fullpath')));
            app.Cfg         = default_sim_config();
            app.McCfg       = app.defaultMcConfig();
            app.AeroModel   = load_aero_model('default');
            app.EngineModel = load_engine_model('default');

            app.buildUI();

            % Initial nominal run + pin ghost
            app.recomputeSim(true);
            app.GhostRes = app.SimRes;
            app.drawTab1();
            app.updateFlareTab();
            app.updateBodeTab();
            app.updateModelsTabInfo();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function setAeroModel(app, source)
            % Programmatically load an aero model (.m, .mat, .csv, handle, or 'default').
            app.AeroModel = load_aero_model(source);
            app.ModelsDirty = true;
            app.McDirty = true;
            app.updateModelsTabInfo();
            app.recomputeSim(false);
            app.updateEquationsBar();
            if app.Tabs.SelectedTab == app.Tabs.Children(5)
                app.drawModelMaps();
            end
        end

        function setEngineModel(app, source)
            % Programmatically load an engine model (.m, .mat, .csv, handle, or 'default').
            app.EngineModel = load_engine_model(source);
            app.ModelsDirty = true;
            app.McDirty = true;
            app.updateModelsTabInfo();
            app.recomputeSim(false);
            app.updateEquationsBar();
            if app.Tabs.SelectedTab == app.Tabs.Children(5)
                app.drawModelMaps();
            end
        end

        function setModelExtras(app, extrasStruct)
            % Programmatically set ctx.extras for upgraded custom models.
            if ~isstruct(extrasStruct)
                error('RamjetLab:ExtrasType', 'extrasStruct must be a MATLAB struct.');
            end
            app.Cfg.modelExtras = extrasStruct;
            app.ModelsDirty = true;
            app.McDirty = true;
            app.syncExtrasTextArea();
            app.recomputeSim(false);
            app.updateEquationsBar();
        end

        function out = getResults(app)
            % Return current configuration, models, and simulation results.
            out.cfg    = app.Cfg;
            out.sim    = app.SimRes;
            out.mc     = app.McRes;
            out.aero   = app.AeroModel;
            out.engine = app.EngineModel;
        end

        function delete(app)
            app.stopPlayback();
            if ~isempty(app.PlayTimer) && isvalid(app.PlayTimer)
                delete(app.PlayTimer);
            end
            if ~isempty(app.Fig) && isvalid(app.Fig)
                delete(app.Fig);
            end
        end
    end

    methods (Access = private)
        function mc = defaultMcConfig(~)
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

        function buildUI(app)
            app.Fig = uifigure( ...
                'Name', 'Phase 2 Ramjet Ascent Lab (v3.2) — Offline MATLAB R2023b+', ...
                'Position', [40 30 1480 880], ...
                'Color', [0.95 0.96 0.98], ...
                'CloseRequestFcn', @(~,~) app.onClose());

            % Root 3-row layout: Top Bar | 6-Tab Workspace | Persistent Always-Visible Equations Bar
            rootG = uigridlayout(app.Fig, [3 1]);
            rootG.RowHeight   = {44, '1x', 104};
            rootG.Padding     = [6 6 6 6];
            rootG.RowSpacing  = 5;

            % --- TOP BAR ---
            topP = uipanel(rootG, 'BackgroundColor', [0.10 0.15 0.26], 'BorderType', 'none');
            topG = uigridlayout(topP, [1 9]);
            topG.ColumnWidth = {230, '1x', 96, 86, 86, 128, 118, 112, 92};
            topG.Padding     = [10 6 10 6];
            topG.ColumnSpacing = 6;

            uilabel(topG, 'Text', 'Ramjet Ascent Lab  v3.2', ...
                'FontSize', 14, 'FontWeight', 'bold', 'FontColor', [1 1 1]);

            app.LblActiveModels = uilabel(topG, ...
                'Text', 'Aero: Default  |  Engine: Default', ...
                'FontSize', 11, 'FontColor', [0.76 0.86 1.00]);

            app.BtnGhost = uibutton(topG, 'Text', 'Ghost: ON', ...
                'BackgroundColor', [0.18 0.42 0.85], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onToggleGhost());
            uibutton(topG, 'Text', 'New Seed', ...
                'ButtonPushedFcn', @(~,~) app.onNewSeed());
            uibutton(topG, 'Text', 'Reset v3.2', ...
                'ButtonPushedFcn', @(~,~) app.onGlobalReset());
            uibutton(topG, 'Text', 'Equations (LaTeX)', ...
                'BackgroundColor', [0.22 0.48 0.36], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) plot_equations_sheet(app.Cfg, app.AeroModel, app.EngineModel));
            uibutton(topG, 'Text', 'Pop-Out Figures', ...
                'ButtonPushedFcn', @(~,~) app.onPopOutFigures());
            uibutton(topG, 'Text', 'To Workspace', ...
                'ButtonPushedFcn', @(~,~) app.onExportWorkspace());
            uibutton(topG, 'Text', 'Save .mat', ...
                'ButtonPushedFcn', @(~,~) app.onSaveSession());

            % --- MAIN 6-TAB GROUP ---
            app.Tabs = uitabgroup(rootG, 'SelectionChangedFcn', @(~,ev) app.onTabChanged(ev));

            t1 = uitab(app.Tabs, 'Title', '1. 3-DOF Simulator');
            t2 = uitab(app.Tabs, 'Title', '2. Monte Carlo');
            t3 = uitab(app.Tabs, 'Title', '3. C1 Flare');
            t4 = uitab(app.Tabs, 'Title', '4. Bode & A4');
            t5 = uitab(app.Tabs, 'Title', '5. Aero & Engine Models');
            t6 = uitab(app.Tabs, 'Title', '6. Audit & v3.2 Code');

            app.buildTab1(t1);
            app.buildTab2(t2);
            app.buildTab3(t3);
            app.buildTab4(t4);
            app.buildTab5(t5);
            app.buildTab6(t6);

            % --- PERSISTENT ALWAYS-VISIBLE PHYSICAL & GUIDANCE EQUATIONS BAR ---
            eqP = uipanel(rootG, ...
                'Title', 'Active Physical & v3.2 Guidance Equations (Always Visible — Click "Equations (LaTeX)" for Full Sheet)', ...
                'FontWeight', 'bold', 'FontSize', 10, ...
                'BackgroundColor', [0.98 0.99 1.00]);
            eqG = uigridlayout(eqP, [1 3]);
            eqG.ColumnWidth   = {'1.15x', '1.35x', '1.0x'};
            eqG.Padding       = [8 3 8 3];
            eqG.ColumnSpacing = 10;

            app.EqCol1 = uilabel(eqG, 'FontName', 'FixedWidth', 'FontSize', 10, ...
                'WordWrap', 'on', 'VerticalAlignment', 'top', 'FontColor', [0.10 0.14 0.24]);
            app.EqCol2 = uilabel(eqG, 'FontName', 'FixedWidth', 'FontSize', 10, ...
                'WordWrap', 'on', 'VerticalAlignment', 'top', 'FontColor', [0.10 0.14 0.24]);
            app.EqCol3 = uilabel(eqG, 'FontName', 'FixedWidth', 'FontSize', 10, ...
                'WordWrap', 'on', 'VerticalAlignment', 'top', 'FontColor', [0.06 0.28 0.52]);

            % Playback timer
            app.PlayTimer = timer( ...
                'ExecutionMode', 'fixedSpacing', ...
                'Period', 0.06, ...
                'TimerFcn', @(~,~) app.onPlayTick());
        end

        % =====================================================================
        % TAB 1: 3-DOF SIMULATOR
        % =====================================================================
        function buildTab1(app, tab)
            g = uigridlayout(tab, [2 2]);
            g.RowHeight     = {36, '1x'};
            g.ColumnWidth   = {355, '1x'};
            g.Padding       = [6 6 6 6];
            g.RowSpacing    = 5;
            g.ColumnSpacing = 6;

            % Preset ribbon spanning both columns
            preP = uipanel(g, 'BorderType', 'none', 'BackgroundColor', [0.92 0.94 0.98]);
            preP.Layout.Row = 1; preP.Layout.Column = [1 2];
            preG = uigridlayout(preP, [1 7]);
            preG.ColumnWidth = {65, '1x', '1x', '1x', '1x', '1x', '1x'};
            preG.Padding     = [6 4 6 4];
            preG.ColumnSpacing = 5;

            uilabel(preG, 'Text', 'Presets:', 'FontWeight', 'bold', 'FontSize', 11);
            presets = { ...
                'Nominal (v3.2 ER)',      'nominal'; ...
                'Hot 1.35x + Noise',      'hot135'; ...
                'Shallow Hot (v3.2)',     'stickyDemo'; ...
                'Cold Thrust 0.90x',      'coldArrival'; ...
                'Steep 50° Pushover',     'steep50'; ...
                'Fixed-ER v3.0 (φ=0.90)', 'unthrottled'};
            for k = 1:size(presets, 1)
                lbl = presets{k, 1}; key = presets{k, 2};
                uibutton(preG, 'Text', lbl, 'FontSize', 10.5, ...
                    'ButtonPushedFcn', @(~,~) app.applySimPreset(key));
            end

            % Left scrollable controls panel
            ctrlP = uipanel(g, 'Title', 'Operating Point, γ₀, Terminal Box & v3.2 Tuning', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            ctrlP.Layout.Row = 2; ctrlP.Layout.Column = 1;

            cg = uigridlayout(ctrlP, [31 2]);
            cg.Scrollable    = 'on';
            cg.ColumnWidth   = {'1x', 120};
            cg.RowHeight     = repmat({24}, 1, 31);
            cg.RowHeight{1}  = 92; % Operating point balance card (with room for warnings)
            cg.RowHeight{4}  = 34; % Prominent gamma_0 slider row
            cg.Padding       = [8 6 8 6];
            cg.RowSpacing    = 4;
            cg.ColumnSpacing = 6;

            % Row 1: Balance card
            balP = uipanel(cg, 'BackgroundColor', [0.95 0.97 1.00], 'BorderType', 'line');
            balP.Layout.Row = 1; balP.Layout.Column = [1 2];
            balG = uigridlayout(balP, [1 1]); balG.Padding = [6 4 6 4];
            app.LblOpBalance = uilabel(balG, 'FontName', 'FixedWidth', 'FontSize', 10, ...
                'WordWrap', 'on', 'VerticalAlignment', 'top');

            % Row 2: Section Header - Initial Angle gamma_0 & Start/Target
            r = 2;
            app.addSectionHeader(cg, r, 'Initial Angle γ₀ & Flight Envelope'); r = r + 1;

            % Row 3-4: Dedicated prominent Initial Angle gamma_0 (spinner + slider)
            app.SimCtrl.gam0_deg = app.addSpinnerRow(cg, r, 'Initial Angle γ₀ [deg]', ...
                app.Cfg.gam0_deg, [0 55], 1, '%.1f°', @(v) app.onGam0Changed(v, 'spinner'));
            r = r + 1;
            app.SldGam0 = uislider(cg, 'Limits', [0 55], 'Value', app.Cfg.gam0_deg, ...
                'MajorTicks', [0 15 30 45 55], ...
                'ValueChangedFcn', @(s,~) app.onGam0Changed(s.Value, 'slider'));
            app.SldGam0.Layout.Row = r; app.SldGam0.Layout.Column = [1 2];
            r = r + 1;

            app.SimCtrl.h0 = app.addSpinnerRow(cg, r, 'Start Altitude h₀ [m]', ...
                app.Cfg.h0, [500 12000], 100, '%.0f m', @(v) app.onCfgField('h0', v, true)); r = r + 1;
            app.SimCtrl.M0 = app.addSpinnerRow(cg, r, 'Start Mach M₀ [-]', ...
                app.Cfg.M0, [1.50 3.10], 0.02, '%.2f', @(v) app.onCfgField('M0', v, true)); r = r + 1;
            app.SimCtrl.hd = app.addSpinnerRow(cg, r, 'Target Altitude h_d [m]', ...
                app.Cfg.hd, [10000 22000], 200, '%.0f m', @(v) app.onCfgField('hd', v, false)); r = r + 1;
            app.SimCtrl.Md = app.addSpinnerRow(cg, r, 'Target Mach M_d [-]', ...
                app.Cfg.Md, [2.30 3.50], 0.02, '%.2f', @(v) app.onCfgField('Md', v, false)); r = r + 1;

            % Terminal Capture Window (end_flag box tolerances) — User Requested!
            app.addSectionHeader(cg, r, 'Terminal Target Window (end_flag Box)'); r = r + 1;
            app.SimCtrl.dh_tol = app.addSpinnerRow(cg, r, 'Alt Window ±dh_tol [m]', ...
                app.Cfg.dh_tol, [25 500], 10, '±%.0f m', @(v) app.onCfgField('dh_tol', v, false)); r = r + 1;
            app.SimCtrl.dM_tol = app.addSpinnerRow(cg, r, 'Mach Window ±dM_tol [-]', ...
                app.Cfg.dM_tol, [0.01 0.10], 0.005, '±%.3f', @(v) app.onCfgField('dM_tol', v, false)); r = r + 1;
            app.SimCtrl.dgam_tol_deg = app.addSpinnerRow(cg, r, 'Angle Window ±dγ_tol [deg]', ...
                app.Cfg.dgam_tol_deg, [0.25 3.0], 0.25, '±%.2f°', @(v) app.onCfgField('dgam_tol_deg', v, false)); r = r + 1;

            % Plant, ER & Mass
            app.addSectionHeader(cg, r, 'Propulsion, Drag, Mass & ER Floor'); r = r + 1;
            app.SimCtrl.thrustScale = app.addSpinnerRow(cg, r, 'Thrust Scale T [×]', ...
                app.Cfg.thrustScale, [0.75 1.45], 0.01, '%.2f×', @(v) app.onCfgField('thrustScale', v, false)); r = r + 1;
            app.SimCtrl.dragScale = app.addSpinnerRow(cg, r, 'Drag Scale D [×]', ...
                app.Cfg.dragScale, [0.70 1.35], 0.01, '%.2f×', @(v) app.onCfgField('dragScale', v, false)); r = r + 1;
            app.SimCtrl.mass = app.addSpinnerRow(cg, r, 'Vehicle Mass m [kg]', ...
                app.Cfg.mass, [100 2000], 25, '%.0f kg', @(v) app.onCfgField('mass', v, false)); r = r + 1;
            app.SimCtrl.phi_min = app.addSpinnerRow(cg, r, 'Min ER Floor φ_min [-]', ...
                app.Cfg.phi_min, [0.20 0.90], 0.05, '%.2f', @(v) app.onCfgField('phi_min', v, false)); r = r + 1;
            app.SimCtrl.M_min = app.addSpinnerRow(cg, r, 'Inlet Floor M_min [-]', ...
                app.Cfg.M_min, [1.40 2.40], 0.05, '%.2f', @(v) app.onCfgField('M_min', v, false)); r = r + 1;

            % Guidance & Autopilot Tuning
            app.addSectionHeader(cg, r, 'v3.2 Guidance & Autopilot Knobs'); r = r + 1;
            app.SimCtrl.tau_phi = app.addSpinnerRow(cg, r, 'ER Fuel Lag τ_φ [s]', ...
                app.Cfg.tau_phi, [0.2 2.0], 0.1, '%.1f s', @(v) app.onCfgField('tau_phi', v, false)); r = r + 1;
            app.SimCtrl.dM_guard = app.addSpinnerRow(cg, r, 'Overspeed Guard ΔM_g', ...
                app.Cfg.dM_guard, [0.02 0.10], 0.01, '+%.2f', @(v) app.onCfgField('dM_guard', v, false)); r = r + 1;
            app.SimCtrl.dM_flare = app.addSpinnerRow(cg, r, 'Flare Bias ΔM_flare', ...
                app.Cfg.dM_flare, [0.00 0.12], 0.005, '%.3f', @(v) app.onCfgField('dM_flare', v, false)); r = r + 1;
            app.SimCtrl.a_flare_g = app.addSpinnerRow(cg, r, 'Flare Accel a_flare [g₀]', ...
                app.Cfg.a_flare_g, [0.5 1.4], 0.05, '%.2f g₀', @(v) app.onCfgField('a_flare_g', v, false)); r = r + 1;
            app.SimCtrl.omega_c = app.addSpinnerRow(cg, r, 'Bandwidth ω_c [rad/s]', ...
                app.Cfg.omega_c, [0.04 0.22], 0.01, '%.2f', @(v) app.onCfgField('omega_c', v, false)); r = r + 1;
            app.SimCtrl.tau_gam = app.addSpinnerRow(cg, r, 'Autopilot Lag τ_γ [s]', ...
                app.Cfg.tau_gam, [0.4 2.5], 0.1, '%.1f s', @(v) app.onCfgField('tau_gam', v, false)); r = r + 1;
            app.SimCtrl.sigma_M = app.addSpinnerRow(cg, r, 'Mach Noise σ_M [-]', ...
                app.Cfg.sigma_M, [0.000 0.010], 0.001, '%.3f', @(v) app.onCfgField('sigma_M', v, false)); r = r + 1;
            app.SimCtrl.lapse = app.addSpinnerRow(cg, r, 'Troposphere Lapse [K/m]', ...
                app.Cfg.lapse, [0.0055 0.0080], 0.0005, '%.4f', @(v) app.onCfgField('lapse', v, false)); r = r + 1;

            app.SimCtrl.useLiftTrim = uicheckbox(cg, 'Text', 'Solve Lift Trim α (L = m(g·cosγ + V·γ̇))', ...
                'Value', app.Cfg.useLiftTrim, 'ValueChangedFcn', @(c,~) app.onCfgField('useLiftTrim', c.Value, false));
            app.SimCtrl.useLiftTrim.Layout.Row = r; app.SimCtrl.useLiftTrim.Layout.Column = [1 2]; r = r + 1;

            app.SimCtrl.useMassBurn = uicheckbox(cg, 'Text', 'Integrate Fuel Mass Burn (dm/dt = −ṁ_f)', ...
                'Value', app.Cfg.useMassBurn, 'ValueChangedFcn', @(c,~) app.onCfgField('useMassBurn', c.Value, false));
            app.SimCtrl.useMassBurn.Layout.Row = r; app.SimCtrl.useMassBurn.Layout.Column = [1 2]; r = r + 1;

            btnSync = uibutton(cg, 'Text', 'Anchor s_climb to Current (h₀, M₀)', ...
                'ButtonPushedFcn', @(~,~) app.onSyncNominal());
            btnSync.Layout.Row = r; btnSync.Layout.Column = [1 2]; r = r + 1;

            btnJumpM = uibutton(cg, 'Text', 'Load Custom Aero / Engine Models →', ...
                'BackgroundColor', [0.16 0.42 0.85], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) set(app.Tabs, 'SelectedTab', app.Tabs.Children(5)));
            btnJumpM.Layout.Row = r; btnJumpM.Layout.Column = [1 2];

            % Right Plot & Telemetry Panel
            rightG = uigridlayout(g, [5 1]);
            rightG.Layout.Row = 2; rightG.Layout.Column = 2;
            rightG.RowHeight  = {28, 34, '1.15x', '1.0x', 28};
            rightG.Padding    = [0 0 0 0];
            rightG.RowSpacing = 4;

            % Row 1: KPI Strip
            kpiP = uipanel(rightG, 'BackgroundColor', [1 1 1], 'BorderType', 'line');
            kpiG = uigridlayout(kpiP, [1 1]); kpiG.Padding = [8 2 8 2];
            app.LblSimKpi = uilabel(kpiG, 'FontName', 'FixedWidth', 'FontSize', 11, 'FontWeight', 'bold');

            % Row 2: Timeline Scrubber & Playback Bar
            pbP = uipanel(rightG, 'BackgroundColor', [0.97 0.98 1.00], 'BorderType', 'line');
            pbG = uigridlayout(pbP, [1 6]);
            pbG.ColumnWidth   = {76, 56, 62, '1x', 62, 165};
            pbG.Padding       = [6 3 6 3];
            pbG.ColumnSpacing = 6;

            app.BtnPlay = uibutton(pbG, 'Text', 'Play', ...
                'BackgroundColor', [0.15 0.42 0.88], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onTogglePlay());
            uibutton(pbG, 'Text', 't = 0', 'ButtonPushedFcn', @(~,~) app.onRewind());
            app.DdSpeed = uidropdown(pbG, 'Items', {'1x', '4x', '10x'}, 'Value', '4x', ...
                'ValueChangedFcn', @(d,~) app.onSpeedChange(d.Value));
            app.SldScrub = uislider(pbG, 'Limits', [0 1], 'Value', 1.0, 'MajorTicks', [], ...
                'ValueChangingFcn', @(~,ev) app.onScrub(ev.Value), ...
                'ValueChangedFcn',  @(~,ev) app.onScrub(ev.Value));
            app.LblTime = uilabel(pbG, 'Text', '0.0 s', 'FontName', 'FixedWidth', 'FontWeight', 'bold');
            app.LblModeBadge = uilabel(pbG, 'Text', 'CLIMB PI · MAX T', ...
                'FontName', 'FixedWidth', 'FontWeight', 'bold', 'HorizontalAlignment', 'right');

            % Row 3: Phase Plane (h, M) — full width
            app.AxPhase = uiaxes(rightG);
            app.styleAxes(app.AxPhase);

            % Row 4: 4 bottom telemetry & force charts (M, gamma, Vehicle Forces, Thrust/ER)
            subG = uigridlayout(rightG, [1 4]);
            subG.ColumnWidth   = {'1x', '1x', '0.95x', '1.15x'};
            subG.Padding       = [0 0 0 0];
            subG.ColumnSpacing = 5;

            app.AxMach   = uiaxes(subG); app.styleAxes(app.AxMach);
            app.AxGamma  = uiaxes(subG); app.styleAxes(app.AxGamma);
            app.AxVeh    = uiaxes(subG); app.styleAxes(app.AxVeh);
            app.AxThrust = uiaxes(subG); app.styleAxes(app.AxThrust);

            % Row 5: Insight Banner
            insP = uipanel(rightG, 'BackgroundColor', [1 1 1], 'BorderType', 'line');
            insG = uigridlayout(insP, [1 1]); insG.Padding = [8 2 8 2];
            app.LblSimInsight = uilabel(insG, 'FontSize', 10.5);
        end

        % =====================================================================
        % TAB 2: MONTE CARLO DISPERSION LAB
        % =====================================================================
        function buildTab2(app, tab)
            g = uigridlayout(tab, [1 2]);
            g.ColumnWidth   = {340, '1x'};
            g.Padding       = [6 6 6 6];
            g.ColumnSpacing = 6;

            % Left panel
            ctrlP = uipanel(g, 'Title', 'Monte Carlo Dispersions & Controller Tuning', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            cg = uigridlayout(ctrlP, [22 2]);
            cg.Scrollable    = 'on';
            cg.ColumnWidth   = {'1x', 115};
            cg.RowHeight     = repmat({25}, 1, 22);
            cg.Padding       = [8 6 8 6];
            cg.RowSpacing    = 4;

            r = 1;
            app.addSectionHeader(cg, r, 'Monte Carlo Presets'); r = r + 1;
            b1 = uibutton(cg, 'Text', 'v3.2 Sweep (±10% T)', 'ButtonPushedFcn', @(~,~) app.applyMcPreset('nominalSweep'));
            b1.Layout.Row = r; b1.Layout.Column = 1;
            b2 = uibutton(cg, 'Text', 'Hot ±15% + Slow ER', 'ButtonPushedFcn', @(~,~) app.applyMcPreset('extremeStress'));
            b2.Layout.Row = r; b2.Layout.Column = 2; r = r + 1;
            b3 = uibutton(cg, 'Text', 'Steep 45° ± 8°', 'ButtonPushedFcn', @(~,~) app.applyMcPreset('steepSweep'));
            b3.Layout.Row = r; b3.Layout.Column = 1;
            b4 = uibutton(cg, 'Text', 'Unthrottled v3.0', 'ButtonPushedFcn', @(~,~) app.applyMcPreset('v30Compare'));
            b4.Layout.Row = r; b4.Layout.Column = 2; r = r + 1;

            lblN = uilabel(cg, 'Text', 'Ensemble Size N'); lblN.Layout.Row = r; lblN.Layout.Column = 1;
            app.DdMcN = uidropdown(cg, 'Items', {'30', '60', '120', '200'}, 'Value', '60', ...
                'ValueChangedFcn', @(d,~) app.onMcField('N', str2double(d.Value)));
            app.DdMcN.Layout.Row = r; app.DdMcN.Layout.Column = 2; r = r + 1;

            btnRun = uibutton(cg, 'Text', 'Run Monte Carlo Sweep', ...
                'BackgroundColor', [0.15 0.42 0.88], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) app.runAndDrawMC());
            btnRun.Layout.Row = r; btnRun.Layout.Column = [1 2]; r = r + 1;

            app.addSectionHeader(cg, r, 'Dispersions'); r = r + 1;
            app.McCtrl.dT_pct  = app.addSpinnerRow(cg, r, 'Thrust Disp ±ΔT [%]', app.McCfg.dT_pct, [0 20], 0.5, '±%.1f%%', @(v) app.onMcField('dT_pct', v)); r = r + 1;
            app.McCtrl.dD_pct  = app.addSpinnerRow(cg, r, 'Drag Disp ±ΔD [%]',   app.McCfg.dD_pct, [0 10], 0.5, '±%.1f%%', @(v) app.onMcField('dD_pct', v)); r = r + 1;
            app.McCtrl.dM0     = app.addSpinnerRow(cg, r, 'Start Mach ±ΔM₀',     app.McCfg.dM0,    [0 0.30], 0.01, '±%.2f', @(v) app.onMcField('dM0', v)); r = r + 1;
            app.McCtrl.dh0     = app.addSpinnerRow(cg, r, 'Start Alt ±Δh₀ [m]',  app.McCfg.dh0,    [0 1500], 100, '±%.0f m', @(v) app.onMcField('dh0', v)); r = r + 1;
            app.McCtrl.dgam0   = app.addSpinnerRow(cg, r, 'Start Angle ±Δγ₀',    app.McCfg.dgam0,  [0 15], 1, '±%.0f°', @(v) app.onMcField('dgam0', v)); r = r + 1;
            app.McCtrl.sigma_M = app.addSpinnerRow(cg, r, 'Mach Noise σ_M',      app.McCfg.sigma_M,[0 0.01], 0.001, '%.3f', @(v) app.onMcField('sigma_M', v)); r = r + 1;

            app.addSectionHeader(cg, r, 'ER & Guidance Tuning'); r = r + 1;
            app.McCtrl.phi_min   = app.addSpinnerRow(cg, r, 'Min ER Floor φ_min', app.McCfg.phi_min,   [0.20 0.90], 0.05, '%.2f', @(v) app.onMcField('phi_min', v)); r = r + 1;
            app.McCtrl.tau_phi   = app.addSpinnerRow(cg, r, 'ER Fuel Lag τ_φ',    app.McCfg.tau_phi,   [0.2 2.0], 0.1, '%.1f s', @(v) app.onMcField('tau_phi', v)); r = r + 1;
            app.McCtrl.a_flare_g = app.addSpinnerRow(cg, r, 'Flare Accel a_flare',app.McCfg.a_flare_g, [0.5 1.4], 0.05, '%.2f g₀', @(v) app.onMcField('a_flare_g', v)); r = r + 1;
            app.McCtrl.dM_flare  = app.addSpinnerRow(cg, r, 'Flare Bias ΔM_flare',app.McCfg.dM_flare,  [0.0 0.12], 0.005, '%.3f', @(v) app.onMcField('dM_flare', v)); r = r + 1;
            app.McCtrl.omega_c   = app.addSpinnerRow(cg, r, 'Bandwidth ω_c',      app.McCfg.omega_c,   [0.04 0.20], 0.01, '%.2f', @(v) app.onMcField('omega_c', v)); r = r + 1;
            app.McCtrl.tau_gam   = app.addSpinnerRow(cg, r, 'Autopilot Lag τ_γ',  app.McCfg.tau_gam,   [0.5 2.5], 0.1, '%.1f s', @(v) app.onMcField('tau_gam', v)); r = r + 1;

            app.addSectionHeader(cg, r, 'Run Inspector'); r = r + 1;
            app.SpnMcSelect = app.addSpinnerRow(cg, r, 'Inspect Run #', 1, [1 60], 1, '#%.0f', @(v) app.onMcSelectRun(v)); r = r + 1;
            btnLoad = uibutton(cg, 'Text', 'Open Selected Run in 3-DOF →', ...
                'ButtonPushedFcn', @(~,~) app.onLoadMcRunInSim());
            btnLoad.Layout.Row = r; btnLoad.Layout.Column = [1 2];

            % Right KPI + 2x2 Charts
            rg = uigridlayout(g, [3 1]);
            rg.RowHeight  = {30, '1x', 28};
            rg.Padding    = [0 0 0 0];
            rg.RowSpacing = 5;

            kpiP = uipanel(rg, 'BackgroundColor', [1 1 1]);
            kpiG = uigridlayout(kpiP, [1 1]); kpiG.Padding = [8 2 8 2];
            app.LblMcKpi = uilabel(kpiG, 'FontName', 'FixedWidth', 'FontSize', 11, 'FontWeight', 'bold', ...
                'Text', 'Switch to Tab 2 or click "Run Monte Carlo Sweep"...');

            pg = uigridlayout(rg, [2 2]);
            pg.Padding = [0 0 0 0]; pg.RowSpacing = 6; pg.ColumnSpacing = 6;
            app.AxMcSpag = uiaxes(pg); app.styleAxes(app.AxMcSpag);
            app.AxMcBull = uiaxes(pg); app.styleAxes(app.AxMcBull);
            app.AxMcEnv  = uiaxes(pg); app.styleAxes(app.AxMcEnv);
            app.AxMcHist = uiaxes(pg); app.styleAxes(app.AxMcHist);

            insP = uipanel(rg, 'BackgroundColor', [1 1 1]);
            insG = uigridlayout(insP, [1 1]); insG.Padding = [8 2 8 2];
            app.LblMcInspect = uilabel(insG, 'FontName', 'FixedWidth', 'FontSize', 10.5);
        end

        % =====================================================================
        % TAB 3: C1 FLARE MICROSCOPE & SURGE
        % =====================================================================
        function buildTab3(app, tab)
            g = uigridlayout(tab, [1 2]);
            g.ColumnWidth = {320, '1x'}; g.Padding = [6 6 6 6]; g.ColumnSpacing = 6;

            ctrlP = uipanel(g, 'Title', 'C1 Flare Microscope & Pull-Up Surge', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            cg = uigridlayout(ctrlP, [12 2]);
            cg.ColumnWidth = {'1x', 110};
            cg.RowHeight   = {24, 26, 36, 26, 26, 24, 26, 26, 82, '1x', 24, 24};
            cg.Padding     = [8 6 8 6]; cg.RowSpacing = 5;

            r = 1;
            app.addSectionHeader(cg, r, 'C1 Splice & Flare Race'); r = r + 1;
            app.FlCtrl.probeDh = app.addSpinnerRow(cg, r, 'Altitude Probe dh [m]', 10.0, [-25 250], 1, '%.1f m', @(v) app.onFlareProbe(v, 'spn')); r = r + 1;
            app.SldFlProbe = uislider(cg, 'Limits', [-25 250], 'Value', 10.0, ...
                'ValueChangedFcn', @(s,~) app.onFlareProbe(s.Value, 'sld'));
            app.SldFlProbe.Layout.Row = r; app.SldFlProbe.Layout.Column = [1 2]; r = r + 1;
            app.FlCtrl.gamClimb = app.addSpinnerRow(cg, r, 'Incoming γ_climb [deg]', 0.85, [0 4.0], 0.05, '%.2f°', @(~) app.updateFlareTab()); r = r + 1;
            app.FlCtrl.aFlare   = app.addSpinnerRow(cg, r, 'Flare Accel a_flare [g₀]', 0.80, [0.5 1.3], 0.05, '%.2f g₀', @(~) app.updateFlareTab()); r = r + 1;

            app.addSectionHeader(cg, r, 'Flare Pull-Up Mach Surge'); r = r + 1;
            app.FlCtrl.surgeGam = app.addSpinnerRow(cg, r, 'Entry Angle γ_entry', 11.0, [4 20], 0.5, '%.1f°', @(~) app.updateFlareTab()); r = r + 1;
            app.FlCtrl.surgeA   = app.addSpinnerRow(cg, r, 'Surge a_flare [g₀]', 0.80, [0.5 1.4], 0.05, '%.2f g₀', @(~) app.updateFlareTab()); r = r + 1;

            kp = uipanel(cg, 'BackgroundColor', [0.95 0.97 1.00]);
            kp.Layout.Row = r; kp.Layout.Column = [1 2];
            kg = uigridlayout(kp, [1 1]); kg.Padding = [6 4 6 4];
            app.LblFlKpi = uilabel(kg, 'FontName', 'FixedWidth', 'FontSize', 10, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            r = r + 1;

            app.LblFlInsight = uilabel(cg, 'FontSize', 10.5, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.LblFlInsight.Layout.Row = r; app.LblFlInsight.Layout.Column = [1 2];

            % Right 3 plots (Top wide microscope, Bottom 2 side-by-side)
            rg = uigridlayout(g, [2 2]);
            rg.Padding = [0 0 0 0]; rg.RowSpacing = 6; rg.ColumnSpacing = 6;
            app.AxFlCurve = uiaxes(rg); app.styleAxes(app.AxFlCurve);
            app.AxFlCurve.Layout.Row = 1; app.AxFlCurve.Layout.Column = [1 2];
            app.AxFlRace  = uiaxes(rg); app.styleAxes(app.AxFlRace);
            app.AxFlRace.Layout.Row  = 2; app.AxFlRace.Layout.Column  = 1;
            app.AxFlSurge = uiaxes(rg); app.styleAxes(app.AxFlSurge);
            app.AxFlSurge.Layout.Row = 2; app.AxFlSurge.Layout.Column = 2;
        end

        % =====================================================================
        % TAB 4: BODE & TROPOSPHERE (PURE MATLAB, ZERO TOOLBOXES)
        % =====================================================================
        function buildTab4(app, tab)
            g = uigridlayout(tab, [1 2]);
            g.ColumnWidth = {320, '1x'}; g.Padding = [6 6 6 6]; g.ColumnSpacing = 6;

            ctrlP = uipanel(g, 'Title', 'Open-Loop Bode & Troposphere Gain Ratio', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            cg = uigridlayout(ctrlP, [12 2]);
            cg.ColumnWidth = {'1x', 110};
            cg.RowHeight   = {24, 26, 26, 26, 26, 24, 26, 26, 86, '1x', 24, 24};
            cg.Padding     = [8 6 8 6]; cg.RowSpacing = 5;

            r = 1;
            app.addSectionHeader(cg, r, 'Open-Loop Bode (14 km)'); r = r + 1;
            app.BdCtrl.wc     = app.addSpinnerRow(cg, r, 'Bandwidth ω_c [rad/s]', 0.10, [0.04 0.20], 0.01, '%.2f', @(~) app.updateBodeTab()); r = r + 1;
            app.BdCtrl.dA     = app.addSpinnerRow(cg, r, 'Density |∂A/∂h| [e-3]', 1.00, [0.0 1.2], 0.05, '%.2f', @(~) app.updateBodeTab()); r = r + 1;
            app.BdCtrl.tauG   = app.addSpinnerRow(cg, r, 'Autopilot Lag τ_γ [s]', 1.50, [0.5 2.5], 0.1, '%.1f s', @(~) app.updateBodeTab()); r = r + 1;
            app.BdCtrl.tauExt = app.addSpinnerRow(cg, r, 'Extra Lag τ_ext [s]',   0.00, [0.0 0.8], 0.05, '%.2f s', @(~) app.updateBodeTab()); r = r + 1;

            app.addSectionHeader(cg, r, 'Troposphere Singularity'); r = r + 1;
            app.BdCtrl.lapse  = app.addSpinnerRow(cg, r, 'Lapse Rate [K/m]',     0.0065, [0.0055 0.0085], 0.0005, '%.4f', @(~) app.updateBodeTab()); r = r + 1;
            app.BdCtrl.sClimb = app.addSpinnerRow(cg, r, 'Slope s_climb [/km]',  0.055,  [0.020 0.080],   0.005,  '%.3f', @(~) app.updateBodeTab()); r = r + 1;

            kp = uipanel(cg, 'BackgroundColor', [0.95 0.97 1.00]);
            kp.Layout.Row = r; kp.Layout.Column = [1 2];
            kg = uigridlayout(kp, [1 1]); kg.Padding = [6 4 6 4];
            app.LblBdKpi = uilabel(kg, 'FontName', 'FixedWidth', 'FontSize', 10, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            r = r + 1;

            app.LblBdInsight = uilabel(cg, 'FontSize', 10.5, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.LblBdInsight.Layout.Row = r; app.LblBdInsight.Layout.Column = [1 2];

            % Right 3 plots: Left col = Bode Mag & Phase, Right col = Troposphere
            rg = uigridlayout(g, [2 2]);
            rg.Padding = [0 0 0 0]; rg.RowSpacing = 6; rg.ColumnSpacing = 6;
            app.AxBdMag   = uiaxes(rg); app.styleAxes(app.AxBdMag);
            app.AxBdMag.Layout.Row   = 1; app.AxBdMag.Layout.Column   = 1;
            app.AxBdPhase = uiaxes(rg); app.styleAxes(app.AxBdPhase);
            app.AxBdPhase.Layout.Row = 2; app.AxBdPhase.Layout.Column = 1;
            app.AxTropo   = uiaxes(rg); app.styleAxes(app.AxTropo);
            app.AxTropo.Layout.Row   = [1 2]; app.AxTropo.Layout.Column = 2;
        end

        % =====================================================================
        % TAB 5: PLUGGABLE AERO & ENGINE MODELS + ENVELOPE MAPS
        % =====================================================================
        function buildTab5(app, tab)
            g = uigridlayout(tab, [1 2]);
            g.ColumnWidth = {405, '1x'}; g.Padding = [6 6 6 6]; g.ColumnSpacing = 6;

            % Left scrollable panel
            ctrlP = uipanel(g, 'Title', 'Pluggable Aero (Drag+Lift) & Engine Models + Extensible Inputs', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            cg = uigridlayout(ctrlP, [20 2]);
            cg.Scrollable    = 'on';
            cg.ColumnWidth   = {'1x', '1x'};
            cg.RowHeight     = {22, 46, 26, 26, 26,  22, 46, 26, 26, 26,  22, 64, 26,  22, 26, 26, 26, 26, 26, 62};
            cg.Padding       = [8 6 8 6]; cg.RowSpacing = 4; cg.ColumnSpacing = 6;

            r = 1;
            % --- Aero Model Card ---
            app.addSectionHeader(cg, r, '1. Aerodynamic Model (Drag D + Lift L)'); r = r + 1;
            app.LblAeroInfo = uilabel(cg, 'FontName', 'FixedWidth', 'FontSize', 9.5, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.LblAeroInfo.Layout.Row = r; app.LblAeroInfo.Layout.Column = [1 2]; r = r + 1;

            b = uibutton(cg, 'Text', 'Load Aero .m...', 'BackgroundColor', [0.15 0.42 0.88], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onBrowseModel('aero', '*.m'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Load .mat / .csv...', ...
                'ButtonPushedFcn', @(~,~) app.onBrowseModel('aero', {'*.csv;*.mat', 'Lookup Tables (*.csv, *.mat)'}));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            b = uibutton(cg, 'Text', 'Example Aero (.m)', ...
                'ButtonPushedFcn', @(~,~) app.onLoadExample('aero', 'example_aero_simple_hm_alpha.m'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Example Aero (.csv)', ...
                'ButtonPushedFcn', @(~,~) app.onLoadExample('aero', 'example_aero_table.csv'));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            b = uibutton(cg, 'Text', 'Reset Default Aero', ...
                'ButtonPushedFcn', @(~,~) app.setAeroModel('default'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Save Aero Template...', ...
                'ButtonPushedFcn', @(~,~) app.onSaveTemplate('aero'));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            % --- Engine Model Card ---
            app.addSectionHeader(cg, r, '2. Engine Model: (h, M) -> T  [Upgradable to phi / ctx]'); r = r + 1;
            app.LblEngInfo = uilabel(cg, 'FontName', 'FixedWidth', 'FontSize', 9.5, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.LblEngInfo.Layout.Row = r; app.LblEngInfo.Layout.Column = [1 2]; r = r + 1;

            b = uibutton(cg, 'Text', 'Load Engine .m...', 'BackgroundColor', [0.15 0.42 0.88], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onBrowseModel('engine', '*.m'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Load .mat / .csv...', ...
                'ButtonPushedFcn', @(~,~) app.onBrowseModel('engine', {'*.csv;*.mat', 'Lookup Tables (*.csv, *.mat)'}));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            b = uibutton(cg, 'Text', 'Example Engine (.m)', ...
                'ButtonPushedFcn', @(~,~) app.onLoadExample('engine', 'example_engine_simple_hm.m'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Example Engine (.csv)', ...
                'ButtonPushedFcn', @(~,~) app.onLoadExample('engine', 'example_engine_table.csv'));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            b = uibutton(cg, 'Text', 'Reset Default Engine', ...
                'ButtonPushedFcn', @(~,~) app.setEngineModel('default'));
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Save Engine Template...', ...
                'ButtonPushedFcn', @(~,~) app.onSaveTemplate('engine'));
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            % --- Extensible ctx.extras Upgrade Path ---
            app.addSectionHeader(cg, r, '3. Extensible Model Inputs (ctx.extras: key = value)'); r = r + 1;
            app.TxtExtras = uitextarea(cg, 'FontName', 'FixedWidth', 'FontSize', 10, ...
                'Value', {'inletEfficiency = 1.0', 'roughnessFactor = 1.0'});
            app.TxtExtras.Layout.Row = r; app.TxtExtras.Layout.Column = [1 2]; r = r + 1;

            b = uibutton(cg, 'Text', 'Apply ctx.extras & Re-Run', ...
                'ButtonPushedFcn', @(~,~) app.onApplyExtras());
            b.Layout.Row = r; b.Layout.Column = 1;
            b = uibutton(cg, 'Text', 'Load Upgraded ctx Examples', ...
                'ButtonPushedFcn', @(~,~) app.onLoadCtxExamples());
            b.Layout.Row = r; b.Layout.Column = 2; r = r + 1;

            % --- Single-Point Model Test Probe ---
            app.addSectionHeader(cg, r, '4. Live Model Probe (Verify Loaded Models)'); r = r + 1;
            app.ProbeCtrl.h = app.addSpinnerRow(cg, r, 'Probe Alt h [m]', 10000, [0 25000], 500, '%.0f m', @(~) app.onEvalProbe()); r = r + 1;
            app.ProbeCtrl.M = app.addSpinnerRow(cg, r, 'Probe Mach M [-]', 2.50, [1.2 4.0], 0.05, '%.2f', @(~) app.onEvalProbe()); r = r + 1;
            app.ProbeCtrl.a = app.addSpinnerRow(cg, r, 'Probe Alpha α [deg]', 2.0, [-10 15], 0.5, '%.1f°', @(~) app.onEvalProbe()); r = r + 1;
            app.ProbeCtrl.p = app.addSpinnerRow(cg, r, 'Probe ER φ [-]', 0.90, [0.20 0.90], 0.05, '%.2f', @(~) app.onEvalProbe()); r = r + 1;

            lblD = uilabel(cg, 'Text', 'Aero Map Display:'); lblD.Layout.Row = r; lblD.Layout.Column = 1;
            app.DdAeroMapMode = uidropdown(cg, 'Items', {'L/D Polar vs Alpha', 'Drag Map D(h, M) [kN]'}, ...
                'Value', 'L/D Polar vs Alpha', 'ValueChangedFcn', @(~,~) app.drawModelMaps());
            app.DdAeroMapMode.Layout.Row = r; app.DdAeroMapMode.Layout.Column = 2; r = r + 1;

            app.LblProbeOut = uilabel(cg, 'FontName', 'FixedWidth', 'FontSize', 9.5, 'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.LblProbeOut.Layout.Row = r; app.LblProbeOut.Layout.Column = [1 2];

            % Right 3 Envelope Maps
            rg = uigridlayout(g, [2 2]);
            rg.Padding = [0 0 0 0]; rg.RowSpacing = 6; rg.ColumnSpacing = 6;
            app.AxMapExcess = uiaxes(rg); app.styleAxes(app.AxMapExcess);
            app.AxMapExcess.Layout.Row = 1; app.AxMapExcess.Layout.Column = [1 2];
            app.AxMapThrust = uiaxes(rg); app.styleAxes(app.AxMapThrust);
            app.AxMapThrust.Layout.Row = 2; app.AxMapThrust.Layout.Column = 1;
            app.AxMapAero   = uiaxes(rg); app.styleAxes(app.AxMapAero);
            app.AxMapAero.Layout.Row   = 2; app.AxMapAero.Layout.Column   = 2;
        end

        % =====================================================================
        % TAB 6: LEGACY BUG AUDIT LAB & VERBATIM v3.2 MATLAB CODE
        % =====================================================================
        function buildTab6(app, tab)
            g = uigridlayout(tab, [1 2]);
            g.ColumnWidth = {410, '1x'}; g.Padding = [6 6 6 6]; g.ColumnSpacing = 6;

            % Left Audit Lab + Verification Checklist
            lp = uipanel(g, 'Title', 'v3.2 Audit Lab & Verification Checklist', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            lg = uigridlayout(lp, [11 1]);
            lg.RowHeight = {22, 24, 24, 24, 24, 30, 30, 30, 22, 130, '1x'};
            lg.Padding   = [8 6 8 6]; lg.RowSpacing = 4;

            uilabel(lg, 'Text', 'Compare Clean v3.2 vs Legacy Fixed Bugs (3-DOF & MC):', 'FontWeight', 'bold');
            app.ChkSticky = uicheckbox(lg, 'Text', 'Legacy v3.1 Bug: sticky er_backstop + dM_clear = 0.01', ...
                'ValueChangedFcn', @(c,~) app.onAuditFlag('stickyBackstopBug', c.Value));
            app.ChkDhLin  = uicheckbox(lg, 'Text', 'Legacy Bug: dh <= dh_lin capture step jump', ...
                'ValueChangedFcn', @(c,~) app.onAuditFlag('buggyCapture', c.Value));
            app.ChkV21Fl  = uicheckbox(lg, 'Text', 'Legacy v2.1 Parabolic Flare (sqrt(dh) singularity)', ...
                'ValueChangedFcn', @(c,~) app.onAuditFlag('v21Flare', c.Value));
            app.ChkReseed = uicheckbox(lg, 'Text', 'Legacy Bug: Re-seed s_climb on dispersed M₀', ...
                'ValueChangedFcn', @(c,~) app.onAuditFlag('reseedBug', c.Value));

            uibutton(lg, 'Text', 'Demo Legacy v3.1 Sticky er_backstop Bug (Crawl) →', ...
                'BackgroundColor', [0.85 0.22 0.22], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~,~) app.onDemoStickyBug());
            uibutton(lg, 'Text', 'Demo Legacy dh <= dh_lin Jump Bug →', ...
                'ButtonPushedFcn', @(~,~) app.onDemoDhLinBug());
            uibutton(lg, 'Text', 'Restore Clean v3.2 (Clear All Legacy Flags)', ...
                'BackgroundColor', [0.10 0.58 0.35], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~,~) app.onClearLegacyFlags());

            uilabel(lg, 'Text', 'v3.2 Verification Checklist (Live Status):', 'FontWeight', 'bold');
            app.TblChecks = uitable(lg, ...
                'ColumnName', {'Benchmark', 'Status'}, ...
                'ColumnWidth', {270, 100}, ...
                'RowName', {});

            uilabel(lg, 'Text', 'Note: core/ramjet_hm_guidance.m runs verbatim v3.2 Section 5 code.', ...
                'FontSize', 10, 'FontColor', [0.35 0.40 0.50], 'WordWrap', 'on');

            % Right Verbatim v3.2 Code & Live Telemetry
            rp = uipanel(g, 'Title', 'Verbatim v3.2 Flight Code (core/ramjet_hm_guidance.m) & Live Telemetry', ...
                'FontWeight', 'bold', 'BackgroundColor', [1 1 1]);
            rg = uigridlayout(rp, [2 1]);
            rg.RowHeight = {56, '1x'}; rg.Padding = [8 6 8 6]; rg.RowSpacing = 5;

            app.LblCodeTelemetry = uilabel(rg, 'FontName', 'FixedWidth', 'FontSize', 10.5, ...
                'BackgroundColor', [0.95 0.97 1.00], 'WordWrap', 'on');
            app.TxtLiveCode = uitextarea(rg, 'Editable', 'off', 'FontName', 'FixedWidth', 'FontSize', 10);
            try
                codeText = fileread(fullfile(app.RootDir, 'core', 'ramjet_hm_guidance.m'));
                app.TxtLiveCode.Value = splitlines(codeText);
            catch
                app.TxtLiveCode.Value = {'See core/ramjet_hm_guidance.m'};
            end
        end

        % =====================================================================
        % UI HELPERS
        % =====================================================================
        function addSectionHeader(~, grid, row, txt)
            lbl = uilabel(grid, 'Text', txt, 'FontWeight', 'bold', 'FontSize', 10.5, ...
                'FontColor', [0.10 0.32 0.72], 'BackgroundColor', [0.93 0.96 1.00]);
            lbl.Layout.Row = row;
            lbl.Layout.Column = [1 2];
        end

        function sp = addSpinnerRow(~, grid, row, labelTxt, val, lims, step, fmt, cb)
            lbl = uilabel(grid, 'Text', labelTxt, 'FontSize', 10.5);
            lbl.Layout.Row = row; lbl.Layout.Column = 1;
            sp = uispinner(grid, 'Value', val, 'Limits', lims, 'Step', step, ...
                'ValueDisplayFormat', fmt, 'ValueChangedFcn', @(s,~) cb(s.Value));
            sp.Layout.Row = row; sp.Layout.Column = 2;
        end

        function styleAxes(~, ax)
            ax.FontSize = 9.5;
            ax.Box      = 'on';
            grid(ax, 'on');
        end

        % =====================================================================
        % EVENT CALLBACKS
        % =====================================================================
        function onGam0Changed(app, val, src)
            app.Cfg.gam0_deg = val;
            if strcmp(src, 'slider')
                app.SimCtrl.gam0_deg.Value = val;
            else
                app.SldGam0.Value = val;
            end
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function onCfgField(app, fieldName, val, syncNom)
            app.Cfg.(fieldName) = val;
            if strcmp(fieldName, 'h0')
                app.Cfg.h0 = min(val, app.Cfg.hd - 2500.0);
                if syncNom, app.Cfg.h0_nom = app.Cfg.h0; end
                app.SimCtrl.h0.Value = app.Cfg.h0;
            elseif strcmp(fieldName, 'M0') && syncNom
                app.Cfg.M0_nom = val;
            elseif strcmp(fieldName, 'hd')
                app.Cfg.hd = max(val, app.Cfg.h0 + 3000.0);
                app.SimCtrl.hd.Value = app.Cfg.hd;
            elseif strcmp(fieldName, 'phi_min')
                app.McCfg.phi_min = val;
                app.McCtrl.phi_min.Value = val;
            elseif strcmp(fieldName, 'tau_phi')
                app.McCfg.tau_phi = val;
                app.McCtrl.tau_phi.Value = val;
            end
            app.McDirty     = true;
            app.ModelsDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.updateFlareTab();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function applySimPreset(app, key)
            c = default_sim_config();
            % Preserve user's mass, S_ref, terminal box, and custom extras
            c.mass         = app.Cfg.mass;
            c.S_ref        = app.Cfg.S_ref;
            c.useLiftTrim  = app.Cfg.useLiftTrim;
            c.useMassBurn  = app.Cfg.useMassBurn;
            c.dh_tol       = app.Cfg.dh_tol;
            c.dM_tol       = app.Cfg.dM_tol;
            c.dgam_tol_deg = app.Cfg.dgam_tol_deg;
            c.modelExtras  = app.Cfg.modelExtras;

            switch key
                case 'nominal'
                case 'hot135'
                    c.thrustScale = 1.35; c.sigma_M = 0.005;
                case 'stickyDemo'
                    c.h0 = 10000; c.M0 = 2.96; c.h0_nom = 2100; c.M0_nom = 2.10;
                    c.gam0_deg = 0.0; c.thrustScale = 1.25; c.sigma_M = 0.005;
                case 'coldArrival'
                    c.thrustScale = 0.90;
                case 'steep50'
                    c.gam0_deg = 50.0; c.M0 = 2.25; c.M0_nom = 2.10;
                case 'unthrottled'
                    c.thrustScale = 1.07; c.dM_flare = 0.00; c.phi_min = 0.90;
            end
            app.Cfg = c;
            app.syncSimControlsFromCfg();
            app.McDirty = true;
            app.recomputeSim(true);
            app.drawTab1();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function syncSimControlsFromCfg(app)
            app.SimCtrl.gam0_deg.Value     = app.Cfg.gam0_deg;
            app.SldGam0.Value              = app.Cfg.gam0_deg;
            app.SimCtrl.h0.Value           = app.Cfg.h0;
            app.SimCtrl.M0.Value           = app.Cfg.M0;
            app.SimCtrl.hd.Value           = app.Cfg.hd;
            app.SimCtrl.Md.Value           = app.Cfg.Md;
            app.SimCtrl.dh_tol.Value       = app.Cfg.dh_tol;
            app.SimCtrl.dM_tol.Value       = app.Cfg.dM_tol;
            app.SimCtrl.dgam_tol_deg.Value = app.Cfg.dgam_tol_deg;
            app.SimCtrl.thrustScale.Value  = app.Cfg.thrustScale;
            app.SimCtrl.dragScale.Value    = app.Cfg.dragScale;
            app.SimCtrl.mass.Value         = app.Cfg.mass;
            app.SimCtrl.phi_min.Value      = app.Cfg.phi_min;
            app.SimCtrl.M_min.Value        = app.Cfg.M_min;
            app.SimCtrl.tau_phi.Value      = app.Cfg.tau_phi;
            app.SimCtrl.dM_guard.Value     = app.Cfg.dM_guard;
            app.SimCtrl.dM_flare.Value     = app.Cfg.dM_flare;
            app.SimCtrl.a_flare_g.Value    = app.Cfg.a_flare_g;
            app.SimCtrl.omega_c.Value      = app.Cfg.omega_c;
            app.SimCtrl.tau_gam.Value      = app.Cfg.tau_gam;
            app.SimCtrl.sigma_M.Value      = app.Cfg.sigma_M;
            app.SimCtrl.lapse.Value        = app.Cfg.lapse;
            app.SimCtrl.useLiftTrim.Value  = app.Cfg.useLiftTrim;
            app.SimCtrl.useMassBurn.Value  = app.Cfg.useMassBurn;

            app.ChkSticky.Value = app.Cfg.stickyBackstopBug;
            app.ChkDhLin.Value  = app.Cfg.buggyCapture;
            app.ChkV21Fl.Value  = app.Cfg.v21Flare;
            app.ChkReseed.Value = app.Cfg.reseedBug;
        end

        function onSyncNominal(app)
            app.Cfg.h0_nom = app.Cfg.h0;
            app.Cfg.M0_nom = app.Cfg.M0;
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.updateEquationsBar();
        end

        function onToggleGhost(app)
            app.ShowGhost = ~app.ShowGhost;
            if app.ShowGhost
                app.GhostRes = app.SimRes;
                app.BtnGhost.Text = 'Ghost: ON';
                app.BtnGhost.BackgroundColor = [0.18 0.42 0.85];
            else
                app.BtnGhost.Text = 'Ghost: OFF';
                app.BtnGhost.BackgroundColor = [0.40 0.44 0.52];
            end
            app.drawTab1();
        end

        function onNewSeed(app)
            app.Cfg.seed = mod(app.Cfg.seed * 1664525 + 1013904223, 2^31 - 1);
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            if app.Tabs.SelectedTab == app.Tabs.Children(2)
                app.runAndDrawMC();
            end
        end

        function onGlobalReset(app)
            app.stopPlayback();
            app.Cfg   = default_sim_config();
            app.McCfg = app.defaultMcConfig();
            app.syncSimControlsFromCfg();
            app.syncMcControlsFromCfg();
            app.McDirty = true;
            app.recomputeSim(true);
            app.GhostRes = app.SimRes;
            app.drawTab1();
            app.updateFlareTab();
            app.updateBodeTab();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function onTabChanged(app, ev)
            sel = ev.NewValue;
            if sel == app.Tabs.Children(2) && app.McDirty
                app.runAndDrawMC();
            elseif sel == app.Tabs.Children(5)
                app.updateModelsTabInfo();
                if app.ModelsDirty
                    app.drawModelMaps();
                end
            elseif sel == app.Tabs.Children(6)
                app.updateCodeTab();
            end
        end

        function onTogglePlay(app)
            if app.Playing
                app.stopPlayback();
            else
                if app.ScrubFrac >= 0.995
                    app.ScrubFrac = 0.0;
                    app.SldScrub.Value = 0.0;
                end
                app.Playing = true;
                app.BtnPlay.Text = 'Pause';
                start(app.PlayTimer);
            end
        end

        function stopPlayback(app)
            app.Playing = false;
            if ~isempty(app.BtnPlay) && isvalid(app.BtnPlay)
                app.BtnPlay.Text = 'Play';
            end
            if ~isempty(app.PlayTimer) && isvalid(app.PlayTimer) && strcmp(app.PlayTimer.Running, 'on')
                stop(app.PlayTimer);
            end
        end

        function onPlayTick(app)
            if ~app.Playing || isempty(app.SimRes) || isempty(app.SimRes.hist.t)
                app.stopPlayback();
                return;
            end
            tEnd = max(app.SimRes.hist.t(end), 1.0);
            app.ScrubFrac = app.ScrubFrac + (0.06 * app.PlaySpeed) / tEnd;
            if app.ScrubFrac >= 1.0
                app.ScrubFrac = 1.0;
                app.SldScrub.Value = 1.0;
                app.drawTab1();
                app.stopPlayback();
            else
                app.SldScrub.Value = app.ScrubFrac;
                app.drawTab1();
            end
        end

        function onRewind(app)
            app.stopPlayback();
            app.ScrubFrac = 0.0;
            app.SldScrub.Value = 0.0;
            app.drawTab1();
        end

        function onSpeedChange(app, strVal)
            app.PlaySpeed = str2double(strrep(strVal, 'x', ''));
        end

        function onScrub(app, frac)
            app.stopPlayback();
            app.ScrubFrac = min(max(frac, 0.0), 1.0);
            app.drawTab1();
            if app.Tabs.SelectedTab == app.Tabs.Children(6)
                app.updateCodeTab();
            end
        end

        % =====================================================================
        % SIMULATION & TAB 1 PLOTTING
        % =====================================================================
        function recomputeSim(app, resetScrub)
            app.SimRes = run_ascent_sim(app.Cfg, app.AeroModel, app.EngineModel);
            if resetScrub
                app.stopPlayback();
                app.ScrubFrac = 1.0;
                app.SldScrub.Value = 1.0;
            end
            app.updateVerificationChecks();
        end

        function idx = currentSampleIdx(app)
            n = numel(app.SimRes.hist.t);
            if n < 1, idx = 1; return; end
            idx = max(1, min(n, round(1 + app.ScrubFrac * (n - 1))));
        end

        function drawTab1(app)
            s = app.SimRes;
            if isempty(s) || isempty(s.hist) || isempty(s.hist.t)
                return;
            end
            H   = s.hist;
            idx = app.currentSampleIdx();
            RAD2DEG = 180.0 / pi;

            % Update Operating Point Balance Card
            op = s.opBalance;
            phiMin = app.Cfg.phi_min;
            erOk   = isfinite(op.phi_cruise) && op.phi_cruise >= phiMin && op.phi_cruise <= app.Cfg.phi_max;
            inletMsg = '';
            if ~op.inletMarginOk
                inletMsg = sprintf('\nWARN Offline Inlet (v3.2): M_ref(h0)=%.2f <= M_min=%.2f!', ...
                    op.M_ref_h0, app.Cfg.M_min);
            end
            dragMsg = '';
            if op.Ad <= 0.4
                dragMsg = '\nWARN Drag too high at target (Ad <= 0.4 m/s^2)!';
            elseif phiMin < app.Cfg.phi_max - 1e-4 && op.phi_cruise < phiMin
                dragMsg = sprintf('\nWARN phi_cruise=%.2f < phi_min=%.2f (overspeed risk)!', op.phi_cruise, phiMin);
            end
            app.LblOpBalance.Text = sprintf([ ...
                'Start (T-D)/m: %+.2f m/s^2  | Target: %+.2f m/s^2\n' ...
                'Cruise ER phi: %.2f (%s)  | alpha=%.1f° L/D=%.1f\n' ...
                's_climb=%.4f/km | M_ref(h0)=%.2f (>%.2f %s)%s%s'], ...
                op.A0, op.Ad, op.phi_cruise, app.okStr(erOk), ...
                op.alpha_cruise_deg, op.LD_cruise, ...
                s.s_climb * 1000, op.M_ref_h0, app.Cfg.M_min, app.okStr(op.inletMarginOk), ...
                inletMsg, dragMsg);

            % Update KPI strip & mode badge
            if s.passed
                vTxt = 'PASS'; vCol = [0.05 0.56 0.30];
            elseif s.minMachViolated
                vTxt = 'M < M_min'; vCol = [0.82 0.14 0.14];
            elseif s.overspeedLocked
                vTxt = 'OVERSPEED'; vCol = [0.82 0.14 0.14];
            else
                vTxt = 'INCOMPLETE'; vCol = [0.78 0.48 0.05];
            end

            app.LblSimKpi.FontColor = vCol;
            app.LblSimKpi.Text = sprintf( ...
                '[%s]  h=%.2fkm  M=%.3f  γ=%.1f°  α=%.1f°  φ=%.2f  Sw=%d(ch:%d)  Fuel=%.2f (%.1fkg)  Over=%.1fm', ...
                vTxt, H.h(idx)/1000, H.M(idx), H.gam(idx)*RAD2DEG, H.alpha_deg(idx), ...
                H.phi(idx), s.mtTransitions, s.rapidChatter, s.climbFuel, s.climbFuelKg, s.overshoot);

            app.LblTime.Text = sprintf('%.1f s', H.t(idx));
            if H.cruise_latched(idx)
                mStr = 'CRUISE LATCH';
            elseif H.er_backstop(idx)
                mStr = 'ER BACKSTOP';
            elseif H.in_flare(idx)
                if H.dh(idx) <= H.dh_lin(idx), mStr = 'C1 LIN'; else, mStr = 'FLARE'; end
            elseif H.in_pushover(idx)
                mStr = 'PUSHOVER';
            elseif H.is_sat(idx)
                mStr = 'SAT';
            else
                mStr = 'CLIMB PI';
            end
            if H.max_thrust(idx)
                app.LblModeBadge.Text = [mStr ' · MAX T'];
                app.LblModeBadge.FontColor = [0.05 0.56 0.30];
            else
                app.LblModeBadge.Text = sprintf('%s · ER φ=%.2f', mStr, H.phi(idx));
                app.LblModeBadge.FontColor = [0.46 0.20 0.88];
            end

            % Insight Banner
            if app.Cfg.stickyBackstopBug && (s.crawlTime > 3.0 || s.rapidChatter > 0)
                app.LblSimInsight.FontColor = [0.82 0.14 0.14];
                app.LblSimInsight.Text = sprintf( ...
                    'Legacy v3.1 Bug Caught! Partial-throttle crawl=%.1fs, max_thrust switches=%d (chatter=%d). Clear legacy flags in Tab 6 to restore clean v3.2.', ...
                    s.crawlTime, s.mtTransitions, s.rapidChatter);
            elseif s.minMachViolated
                app.LblSimInsight.FontColor = [0.82 0.14 0.14];
                app.LblSimInsight.Text = sprintf( ...
                    'Minimum Speed Breach: M dipped to %.3f < M_min=%.2f. Raise M0, reduce gamma0, or lower Drag.', ...
                    s.minM, app.Cfg.M_min);
            elseif s.overspeedLocked
                app.LblSimInsight.FontColor = [0.82 0.14 0.14];
                app.LblSimInsight.Text = sprintf( ...
                    'Overspeed Lockout: ER hit phi_min=%.2f with T > D (M_at_hd=%.3f). Lower phi_min or raise a_flare.', ...
                    app.Cfg.phi_min, s.M_at_hd);
            elseif s.passed
                app.LblSimInsight.FontColor = [0.05 0.52 0.28];
                extraN = '';
                if s.endBeforeMtFalse
                    extraN = ' | v3.2 note: end_flag asserted before h_d (cruise takes ER unconditionally)';
                end
                app.LblSimInsight.Text = sprintf( ...
                    'Clean v3.2 Target Lock at t=%.1fs | Box ±%.0fm, ±%.3fM, ±%.1f° | M_max=%.3f, min φ=%.2f, Sw=%d, Over=%.1fm%s', ...
                    s.endT, app.Cfg.dh_tol, app.Cfg.dM_tol, app.Cfg.dgam_tol_deg, ...
                    s.maxM, s.minPhi, s.mtTransitions, s.overshoot, extraN);
            else
                app.LblSimInsight.FontColor = [0.74 0.44 0.05];
                app.LblSimInsight.Text = 'Did not reach terminal box within simulation time — check (T-D)/m balance or active models.';
            end

            % --- PLOT 1: PHASE PLANE (h, M) ---
            ax = app.AxPhase; cla(ax); hold(ax, 'on');
            hMaxKm = max(18.5, ceil((app.Cfg.hd + 2500)/2000)*2);
            mMin   = min([1.65, app.Cfg.M0 - 0.30, app.Cfg.M_min - 0.18]);
            mMax   = max([3.25, app.Cfg.Md + 0.35]);

            % Tropopause region & M_min floor zone
            patch(ax, [0 11 11 0], [mMin mMin mMax mMax], [0.23 0.51 0.96], 'FaceAlpha', 0.05, 'EdgeColor', 'none');
            patch(ax, [0 hMaxKm hMaxKm 0], [mMin mMin app.Cfg.M_min app.Cfg.M_min], [0.94 0.27 0.27], 'FaceAlpha', 0.10, 'EdgeColor', 'none');
            xline(ax, 11.0, '--', 'Color', [0.5 0.55 0.65], 'LineWidth', 1.0);
            yline(ax, app.Cfg.M_min, '--', 'Color', [0.85 0.18 0.18], 'LineWidth', 1.4);

            % Overspeed zone + Dynamic Green Terminal Capture Box!
            hdKm = app.Cfg.hd / 1000;
            dhKm = app.Cfg.dh_tol / 1000;
            patch(ax, [hdKm-max(dhKm,0.35) hdKm+max(dhKm,0.6) hdKm+max(dhKm,0.6) hdKm-max(dhKm,0.35)], ...
                  [app.Cfg.Md+app.Cfg.dM_tol app.Cfg.Md+app.Cfg.dM_tol mMax mMax], ...
                  [0.94 0.27 0.27], 'FaceAlpha', 0.12, 'EdgeColor', 'none');
            rectangle(ax, 'Position', [hdKm - dhKm, app.Cfg.Md - app.Cfg.dM_tol, 2*dhKm, 2*app.Cfg.dM_tol], ...
                      'FaceColor', [0.08 0.72 0.44 0.28], 'EdgeColor', [0.05 0.58 0.35], 'LineWidth', 1.6);

            % Linear v3.2 M_ref(h) schedule (unclamped!)
            hVec = linspace(0, hMaxKm * 1000, 60);
            mRef = s.M_d_star - s.s_climb * max(app.Cfg.hd - hVec, 0.0);
            plot(ax, hVec/1000, mRef, '--', 'Color', [0.92 0.48 0.08], 'LineWidth', 1.6);

            % Ghost path
            if app.ShowGhost && ~isempty(app.GhostRes) && ~isempty(app.GhostRes.traceH)
                plot(ax, app.GhostRes.traceH/1000, app.GhostRes.traceM, ':', 'Color', [0.45 0.48 0.55], 'LineWidth', 1.4);
            end

            % Active trajectory color-coded by mode (Climb PI blue, Flare red, ER Hold purple)
            plot(ax, H.h/1000, H.M, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.4);
            flIdx = H.in_flare & H.max_thrust;
            if any(flIdx)
                hFl = H.h/1000; mFl = H.M; hFl(~flIdx) = NaN; mFl(~flIdx) = NaN;
                plot(ax, hFl, mFl, 'Color', [0.88 0.22 0.22], 'LineWidth', 2.6);
            end
            erIdx = ~H.max_thrust;
            if any(erIdx)
                hEr = H.h/1000; mEr = H.M; hEr(~erIdx) = NaN; mEr(~erIdx) = NaN;
                plot(ax, hEr, mEr, 'Color', [0.49 0.23 0.93], 'LineWidth', 2.6);
            end

            % Start, Target & Current marker
            plot(ax, app.Cfg.h0/1000, app.Cfg.M0, 'o', 'MarkerFaceColor', [0.15 0.40 0.90], 'MarkerEdgeColor', [1 1 1], 'MarkerSize', 7);
            plot(ax, hdKm, app.Cfg.Md, 's', 'MarkerFaceColor', [0.06 0.62 0.36], 'MarkerEdgeColor', [1 1 1], 'MarkerSize', 7);
            plot(ax, H.h(idx)/1000, H.M(idx), 'o', 'MarkerFaceColor', [0.08 0.10 0.16], 'MarkerEdgeColor', [1 1 1], 'MarkerSize', 8, 'LineWidth', 1.5);

            xlim(ax, [0 hMaxKm]); ylim(ax, [mMin mMax]);
            xlabel(ax, 'Altitude h [km]'); ylabel(ax, 'Mach M [-]');
            title(ax, sprintf('Phase Plane (h, M)  |  Terminal Box: ±%.0f m, ±%.3f M, ±%.1f°  |  Blue=PI, Red=Flare, Purple=ER', ...
                              app.Cfg.dh_tol, app.Cfg.dM_tol, app.Cfg.dgam_tol_deg), 'FontSize', 10);

            % --- PLOT 2: M(t) vs M_ref(t) ---
            ax = app.AxMach; cla(ax); hold(ax, 'on');
            tMax = max(10, H.t(end));
            mLow = min([1.9, app.Cfg.M0 - 0.15, app.Cfg.M_min - 0.12]);
            mHi  = max([3.1, app.Cfg.Md + 0.22]);
            patch(ax, [0 tMax tMax 0], [mLow mLow app.Cfg.M_min app.Cfg.M_min], [0.94 0.27 0.27], 'FaceAlpha', 0.10, 'EdgeColor', 'none');
            patch(ax, [0 tMax tMax 0], [app.Cfg.Md-app.Cfg.dM_tol app.Cfg.Md-app.Cfg.dM_tol app.Cfg.Md+app.Cfg.dM_tol app.Cfg.Md+app.Cfg.dM_tol], ...
                  [0.08 0.72 0.44], 'FaceAlpha', 0.22, 'EdgeColor', 'none');
            yline(ax, app.Cfg.M_min, '--', 'Color', [0.85 0.18 0.18], 'LineWidth', 1.2);
            plot(ax, H.t, H.M_ref, '--', 'Color', [0.92 0.48 0.08], 'LineWidth', 1.4);
            plot(ax, H.t, H.M, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.0);
            xline(ax, H.t(idx), '-', 'Color', [0.15 0.18 0.25], 'LineWidth', 1.2);
            xlim(ax, [0 tMax]); ylim(ax, [mLow mHi]);
            xlabel(ax, 't [s]'); ylabel(ax, 'M [-]');
            title(ax, 'M(t) vs M_{ref}(t)', 'FontSize', 10);

            % --- PLOT 3: gamma, gamma_cmd, gamma_trim, alpha_trim ---
            ax = app.AxGamma; cla(ax); hold(ax, 'on');
            yMaxG = max(32, ceil((max(app.Cfg.gam0_deg, 30) + 4)/10)*10);
            app.shadeMask(ax, H.t, H.in_pushover, -3, yMaxG, [0.96 0.62 0.04], 0.12);
            app.shadeMask(ax, H.t, H.in_flare,    -3, yMaxG, [0.94 0.27 0.27], 0.10);
            plot(ax, H.t, H.gam_trim * RAD2DEG, 'Color', [0.92 0.48 0.08], 'LineWidth', 1.4);
            plot(ax, H.t, H.gam_cmd  * RAD2DEG, '--', 'Color', [0.05 0.62 0.65], 'LineWidth', 1.4);
            plot(ax, H.t, H.gam      * RAD2DEG, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.0);
            if app.Cfg.useLiftTrim
                plot(ax, H.t, H.alpha_deg, ':', 'Color', [0.49 0.23 0.93], 'LineWidth', 1.4);
            end
            xline(ax, H.t(idx), '-', 'Color', [0.15 0.18 0.25], 'LineWidth', 1.2);
            xlim(ax, [0 tMax]); ylim(ax, [-3 yMaxG]);
            xlabel(ax, 't [s]'); ylabel(ax, 'deg');
            title(ax, '\gamma / \gamma_{cmd} / trim / \alpha', 'FontSize', 10);

            % --- PLOT 4: LIVE VEHICLE ATTITUDE & FORCE VECTORS ---
            app.drawVehicleDiagram(H, idx);

            % --- PLOT 5: THRUST, DRAG & CLOSED-LOOP ER phi(t) ---
            ax = app.AxThrust;
            yyaxis(ax, 'right'); cla(ax);
            yyaxis(ax, 'left');  cla(ax); hold(ax, 'on');
            yMaxT = max(24, ceil((max([H.T_full, H.D_m]) + 2)/5)*5);

            % Top max_thrust mode ribbon (green=MAX T, purple=ER HOLD)
            app.shadeMask(ax, H.t,  H.max_thrust, yMaxT*0.92, yMaxT, [0.09 0.64 0.29], 0.85);
            app.shadeMask(ax, H.t, ~H.max_thrust, yMaxT*0.92, yMaxT, [0.49 0.23 0.93], 0.88);

            plot(ax, H.t, H.T_full, '--', 'Color', [0.09 0.64 0.29], 'LineWidth', 1.1);
            plot(ax, H.t, H.D_m,    '-',  'Color', [0.90 0.52 0.08], 'LineWidth', 1.7);
            plot(ax, H.t, H.T_m,    '-',  'Color', [0.06 0.55 0.25], 'LineWidth', 2.0);
            xline(ax, H.t(idx), '-', 'Color', [0.15 0.18 0.25], 'LineWidth', 1.2);
            ylim(ax, [0 yMaxT]); xlim(ax, [0 tMax]);
            ylabel(ax, 'm/s^2'); ax.YColor = [0.12 0.35 0.20];

            yyaxis(ax, 'right'); hold(ax, 'on');
            yline(ax, app.Cfg.phi_min, ':', 'Color', [0.49 0.23 0.93], 'LineWidth', 1.2);
            plot(ax, H.t, H.phi, '-', 'Color', [0.49 0.23 0.93], 'LineWidth', 2.0);
            ylim(ax, [0.15 0.96]); ylabel(ax, '\phi'); ax.YColor = [0.46 0.20 0.88];
            xlabel(ax, 't [s]');
            title(ax, 'T/m, D/m & ER \phi(t)', 'FontSize', 10);
        end

        function drawVehicleDiagram(app, H, idx)
            ax = app.AxVeh; cla(ax); hold(ax, 'on');
            gam     = H.gam(idx);
            gamCmd  = H.gam_cmd(idx);
            alphaD  = H.alpha_deg(idx);
            M       = max(H.M(idx), 1.05);
            phiVal  = H.phi(idx);
            mt      = H.max_thrust(idx);
            RAD2DEG = 180.0 / pi;

            % Horizontal & commanded angle reference
            plot(ax, [-1.4 1.5], [0 0], ':', 'Color', [0.55 0.58 0.65], 'LineWidth', 1.0);
            plot(ax, [0 1.25*cos(gamCmd)], [0 1.25*sin(gamCmd)], '--', 'Color', [0.05 0.62 0.65], 'LineWidth', 1.4);

            % Body rotation matrix (gamma + alpha visual)
            ang = gam + alphaD * (pi/180);
            R   = [cos(ang) -sin(ang); sin(ang) cos(ang)];

            % Mach shock cone from nose
            mu = asin(1.0 / M);
            nose = [0.55; 0];
            c1 = R * (nose + [-1.25*cos(mu);  1.25*sin(mu)]);
            c2 = R * (nose + [-1.25*cos(mu); -1.25*sin(mu)]);
            nW = R * nose;
            plot(ax, [nW(1) c1(1)], [nW(2) c1(2)], '-', 'Color', [0.25 0.55 0.95 0.45], 'LineWidth', 1.3);
            plot(ax, [nW(1) c2(1)], [nW(2) c2(2)], '-', 'Color', [0.25 0.55 0.95 0.45], 'LineWidth', 1.3);

            % Exhaust plume
            pLen = 0.22 + 0.50 * (phiVal / max(app.Cfg.phi_max, 0.1));
            plumePts = R * [-0.50 -0.50-pLen -0.50; -0.07 0 0.07];
            if mt, pCol = [0.95 0.38 0.12]; else, pCol = [0.55 0.25 0.92]; end
            patch(ax, plumePts(1,:), plumePts(2,:), pCol, 'FaceAlpha', 0.85, 'EdgeColor', 'none');

            % Missile fuselage + ramjet intake
            body = R * [0.55 0.24 -0.50 -0.50 0.24; 0 0.09 0.09 -0.09 -0.09];
            patch(ax, body(1,:), body(2,:), [0.14 0.18 0.26], 'EdgeColor', 'none');
            inlet = R * [0.18 0.06 -0.34 -0.38; -0.09 -0.17 -0.17 -0.09];
            patch(ax, inlet(1,:), inlet(2,:), [0.16 0.42 0.88], 'EdgeColor', 'none');

            % Force vectors (T, D, L, -g0*sin(gam))
            sc = 0.036;
            Tx = H.T_m(idx) * sc * cos(gam); Ty = H.T_m(idx) * sc * sin(gam);
            Dx = -H.D_m(idx)* sc * cos(gam); Dy = -H.D_m(idx)* sc * sin(gam);
            Lx = -H.L_m(idx)* sc * sin(gam); Ly =  H.L_m(idx)* sc * cos(gam);
            quiver(ax, 0, 0, Tx, Ty, 0, 'Color', [0.06 0.58 0.28], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
            quiver(ax, 0, 0, Dx, Dy, 0, 'Color', [0.90 0.52 0.08], 'LineWidth', 2.0, 'MaxHeadSize', 0.45);
            if abs(H.L_m(idx)) > 0.2
                quiver(ax, 0, 0, Lx, Ly, 0, 'Color', [0.15 0.42 0.90], 'LineWidth', 1.8, 'MaxHeadSize', 0.45);
            end

            % Compact telemetry text overlay
            text(ax, -1.48, 0.95, sprintf('\\gamma=%.1f° \\alpha=%.1f° \\phi=%.2f', gam*RAD2DEG, alphaD, phiVal), ...
                'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.10 0.14 0.24]);
            text(ax, -1.48, -0.95, sprintf('V̇=%+.1f m/s² | L=%.1fkN', H.A(idx)-H.gravDrag(idx), H.L_N(idx)/1000), ...
                'FontSize', 8.5, 'Color', [0.22 0.28 0.38]);

            xlim(ax, [-1.55 1.65]); ylim(ax, [-1.10 1.10]);
            ax.XTick = []; ax.YTick = [];
            title(ax, 'Vehicle Forces (T, D, L)', 'FontSize', 10);
        end

        function shadeMask(~, ax, t, mask, yLo, yHi, col, alphaVal)
            if ~any(mask), return; end
            d = diff([0, double(mask(:)'), 0]);
            starts = find(d == 1);
            ends   = find(d == -1) - 1;
            for k = 1:numel(starts)
                t1 = t(starts(k)); t2 = t(ends(k));
                if t2 > t1
                    patch(ax, [t1 t2 t2 t1], [yLo yLo yHi yHi], col, 'FaceAlpha', alphaVal, 'EdgeColor', 'none');
                end
            end
        end

        % =====================================================================
        % TAB 2: MONTE CARLO CALLBACKS & PLOTTING
        % =====================================================================
        function onMcField(app, fn, val)
            app.McCfg.(fn) = val;
            app.McDirty = true;
            app.runAndDrawMC();
        end

        function applyMcPreset(app, key)
            mc = app.defaultMcConfig();
            switch key
                case 'nominalSweep'
                case 'extremeStress'
                    mc.N = 120; mc.dT_pct = 15.0; mc.dD_pct = 5.0; mc.dM0 = 0.22; mc.dh0 = 900; mc.dgam0 = 8; mc.tau_phi = 1.50;
                case 'steepSweep'
                    mc.N = 120; mc.dT_pct = 10.0; mc.dD_pct = 4.0; mc.dM0 = 0.14; mc.dh0 = 700; mc.dgam0 = 8; mc.sigma_M = 0.003; mc.a_flare_g = 0.90;
                    app.Cfg.gam0_deg = 45.0; app.syncSimControlsFromCfg(); app.recomputeSim(false); app.drawTab1();
                case 'v30Compare'
                    mc.N = 120; mc.dT_pct = 9.0; mc.dD_pct = 5.0; mc.dM0 = 0.18; mc.dh0 = 800; mc.dgam0 = 6; mc.sigma_M = 0.003; mc.phi_min = 0.90;
            end
            app.McCfg = mc;
            app.syncMcControlsFromCfg();
            app.runAndDrawMC();
        end

        function syncMcControlsFromCfg(app)
            app.DdMcN.Value            = num2str(app.McCfg.N);
            app.McCtrl.dT_pct.Value    = app.McCfg.dT_pct;
            app.McCtrl.dD_pct.Value    = app.McCfg.dD_pct;
            app.McCtrl.dM0.Value       = app.McCfg.dM0;
            app.McCtrl.dh0.Value       = app.McCfg.dh0;
            app.McCtrl.dgam0.Value     = app.McCfg.dgam0;
            app.McCtrl.sigma_M.Value   = app.McCfg.sigma_M;
            app.McCtrl.phi_min.Value   = app.McCfg.phi_min;
            app.McCtrl.tau_phi.Value   = app.McCfg.tau_phi;
            app.McCtrl.a_flare_g.Value = app.McCfg.a_flare_g;
            app.McCtrl.dM_flare.Value  = app.McCfg.dM_flare;
            app.McCtrl.omega_c.Value   = app.McCfg.omega_c;
            app.McCtrl.tau_gam.Value   = app.McCfg.tau_gam;
        end

        function runAndDrawMC(app)
            app.McDirty = false;
            app.McRes   = run_monte_carlo(app.Cfg, app.McCfg, app.AeroModel, app.EngineModel);
            app.SpnMcSelect.Limits = [1 max(1, app.McRes.N)];
            app.SpnMcSelect.Value  = app.McRes.selectedIdx;
            app.drawMcCharts();
            app.updateVerificationChecks();
        end

        function onMcSelectRun(app, idx)
            if isempty(app.McRes), return; end
            app.McRes.selectedIdx = max(1, min(app.McRes.N, round(idx)));
            app.drawMcCharts();
        end

        function onLoadMcRunInSim(app)
            if isempty(app.McRes), return; end
            r = app.McRes.runs{app.McRes.selectedIdx};
            app.Cfg = r.cfg;
            app.syncSimControlsFromCfg();
            app.recomputeSim(true);
            app.drawTab1();
            app.updateEquationsBar();
            app.Tabs.SelectedTab = app.Tabs.Children(1);
        end

        function drawMcCharts(app)
            mc = app.McRes;
            if isempty(mc), return; end

            if mc.passRate >= 95
                pCol = [0.05 0.56 0.30];
            elseif mc.passRate >= 75
                pCol = [0.76 0.46 0.04];
            else
                pCol = [0.82 0.14 0.14];
            end
            app.LblMcKpi.FontColor = pCol;
            app.LblMcKpi.Text = sprintf( ...
                'Pass: %.0f%% (%d/%d) | Overspeed: %d | M<min: %d | Chatter: %d | MaxOver: %.1fm | AvgFuel: %.2f | %.0f ms', ...
                mc.passRate, mc.passCnt, mc.N, mc.osCnt, mc.minMachCnt, mc.chatterRuns, mc.maxOver, mc.avgFuel, mc.computeMs);

            sel = mc.runs{mc.selectedIdx};
            app.LblMcInspect.Text = sprintf( ...
                'Run #%d [%s]: T=%.2fx, D=%.2fx, h0=%.0fm, M0=%.2f, γ0=%.1f° -> M_max=%.3f, minφ=%.2f, Sw=%d, Over=%.1fm', ...
                sel.id, upper(sel.status), sel.cfg.thrustScale, sel.cfg.dragScale, sel.cfg.h0, sel.cfg.M0, sel.cfg.gam0_deg, ...
                sel.maxM, sel.minPhi, sel.mtTransitions, sel.overshoot);

            % 1. Spaghetti Phase Plane
            ax = app.AxMcSpag; cla(ax); hold(ax, 'on');
            hMaxKm = max(18.5, ceil((app.Cfg.hd + 2500)/2000)*2);
            mMin   = min([1.65, app.Cfg.M0_nom - 0.35, app.Cfg.M_min - 0.18]);
            mMax   = max([3.25, app.Cfg.Md + 0.35]);
            yline(ax, app.Cfg.M_min, '--r', 'LineWidth', 1.2);
            hdKm = app.Cfg.hd/1000; dhKm = app.Cfg.dh_tol/1000;
            rectangle(ax, 'Position', [hdKm-dhKm, app.Cfg.Md-app.Cfg.dM_tol, 2*dhKm, 2*app.Cfg.dM_tol], ...
                      'FaceColor', [0.08 0.72 0.44 0.25], 'EdgeColor', [0.05 0.58 0.35], 'LineWidth', 1.5);
            for i = 1:mc.N
                r = mc.runs{i};
                if r.passed, col = [0.08 0.65 0.38 0.35];
                elseif r.overspeedLocked, col = [0.88 0.18 0.18 0.70];
                else, col = [0.90 0.55 0.08 0.65]; end
                plot(ax, r.traceH/1000, r.traceM, 'Color', col, 'LineWidth', 1.1);
            end
            plot(ax, sel.traceH/1000, sel.traceM, 'Color', [0.08 0.12 0.22], 'LineWidth', 2.6);
            xlim(ax, [0 hMaxKm]); ylim(ax, [mMin mMax]);
            xlabel(ax, 'Altitude h [km]'); ylabel(ax, 'Mach M [-]');
            title(ax, sprintf('Ensemble Phase Plane (N=%d, Box ±%.0fm/±%.3fM)', mc.N, app.Cfg.dh_tol, app.Cfg.dM_tol), 'FontSize', 10);

            % 2. Terminal Bullseye
            ax = app.AxMcBull; cla(ax); hold(ax, 'on');
            dhLim = max(220, app.Cfg.dh_tol * 1.45);
            mLoB  = app.Cfg.Md - max(0.12, app.Cfg.dM_tol * 3.0);
            mHiB  = app.Cfg.Md + max(0.22, app.Cfg.dM_tol * 4.5);
            patch(ax, [-dhLim dhLim dhLim -dhLim], [app.Cfg.Md+app.Cfg.dM_tol app.Cfg.Md+app.Cfg.dM_tol mHiB mHiB], ...
                  [0.94 0.27 0.27], 'FaceAlpha', 0.12, 'EdgeColor', 'none');
            rectangle(ax, 'Position', [-app.Cfg.dh_tol, app.Cfg.Md-app.Cfg.dM_tol, 2*app.Cfg.dh_tol, 2*app.Cfg.dM_tol], ...
                      'FaceColor', [0.08 0.72 0.44 0.22], 'EdgeColor', [0.05 0.58 0.35], 'LineWidth', 1.6);
            dhE = zeros(1, mc.N); mE = zeros(1, mc.N); C = zeros(mc.N, 3);
            for i = 1:mc.N
                r = mc.runs{i};
                dhE(i) = min(max(r.dh_end, -dhLim+4), dhLim-4);
                mE(i)  = min(max(r.M_end, mLoB+0.004), mHiB-0.004);
                if r.passed, C(i,:) = [0.08 0.65 0.38];
                elseif r.overspeedLocked, C(i,:) = [0.88 0.18 0.18];
                else, C(i,:) = [0.90 0.55 0.08]; end
            end
            scatter(ax, dhE, mE, 26, C, 'filled');
            plot(ax, dhE(mc.selectedIdx), mE(mc.selectedIdx), 'ko', 'MarkerSize', 9, 'LineWidth', 1.8);
            xlim(ax, [-dhLim dhLim]); ylim(ax, [mLoB mHiB]);
            xlabel(ax, 'dh_{end} = h_d - h [m]'); ylabel(ax, 'M_{end} [-]');
            title(ax, 'Terminal Bullseye Box', 'FontSize', 10);

            % 3. Pass/Fail Envelope (dT% vs M0)
            ax = app.AxMcEnv; cla(ax); hold(ax, 'on');
            dTv = zeros(1, mc.N); m0v = zeros(1, mc.N);
            for i = 1:mc.N
                dTv(i) = mc.runs{i}.dT_pct;
                m0v(i) = mc.runs{i}.cfg.M0;
            end
            scatter(ax, dTv, m0v, 28, C, 'filled');
            plot(ax, dTv(mc.selectedIdx), m0v(mc.selectedIdx), 'ko', 'MarkerSize', 9, 'LineWidth', 1.8);
            xlabel(ax, 'Thrust Dispersion ΔT [%]'); ylabel(ax, 'Initial Mach M_0 [-]');
            title(ax, 'Pass/Fail Envelope (ΔT% vs M_0)', 'FontSize', 10);

            % 4. Overshoot Histogram + Coasting Asymptote
            ax = app.AxMcHist; cla(ax); hold(ax, 'on');
            overs = zeros(1, mc.N);
            for i = 1:mc.N, overs(i) = mc.runs{i}.overshoot; end
            histogram(ax, overs, 12, 'FaceColor', [0.16 0.42 0.88], 'FaceAlpha', 0.78);
            coast = app.McCfg.a_flare_g * 9.80665 * app.McCfg.tau_gam^2;
            xline(ax, coast, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8, ...
                'Label', sprintf('a\\cdot\\tau^2=%.0fm', coast));
            xlabel(ax, 'Altitude Overshoot [m]'); ylabel(ax, 'Runs');
            title(ax, 'Overshoot Distribution & Coasting Limit', 'FontSize', 10);
        end

        % =====================================================================
        % TAB 3: C1 FLARE MICROSCOPE & SURGE
        % =====================================================================
        function onFlareProbe(app, val, src)
            if strcmp(src, 'sld')
                app.FlCtrl.probeDh.Value = val;
            else
                app.SldFlProbe.Value = val;
            end
            app.updateFlareTab();
        end

        function updateFlareTab(app)
            fl = compute_flare_analysis(app.FlCtrl.probeDh.Value, app.FlCtrl.gamClimb.Value, ...
                                        app.FlCtrl.aFlare.Value, app.FlCtrl.surgeGam.Value, ...
                                        app.FlCtrl.surgeA.Value, app.Cfg.dM_tol);

            app.LblFlKpi.Text = sprintf([ ...
                'dh_lin = %.1f m  |  ζ(v3.2) = %.2f  vs  ζ(v2.1) = %.2f\n' ...
                'Overshoot: v3.2 = %.1f m  vs  v2.1 = %.1f m (a·τ²=%.1fm)\n' ...
                'Surge: t_fl=%.1fs | ΔV=+%.1fm/s | ΔM=+%.3f (%.1f× dM_tol)'], ...
                fl.dh_lin, fl.zeta32, fl.zeta21, fl.race32.maxOver, fl.race21.maxOver, fl.coasting, ...
                fl.surge.tFlare, fl.surge.dV, fl.surge.dM, fl.surge.ratio);

            if fl.jumpDeg > 0.01
                app.LblFlInsight.Text = sprintf( ...
                    'Shallow climb (γ_climb < %.2f°): v3.2 keeps min(γ_climb, γ_flare) smooth until dh=0 (eliminating the legacy +%.2f° jump at dh_lin).', ...
                    fl.gAtLinDeg, fl.jumpDeg);
            else
                app.LblFlInsight.Text = sprintf( ...
                    'Smooth C1 splice at dh_lin=%.1fm: holds damping steady at ζ=%.2f and cuts altitude overshoot cleanly compared to v2.1.', ...
                    fl.dh_lin, fl.zeta32);
            end

            % Plot 1: Flare Curve Microscope
            ax = app.AxFlCurve; cla(ax); hold(ax, 'on');
            patch(ax, [0 fl.dh_lin fl.dh_lin 0], [-2.2 -2.2 6.2 6.2], [0.23 0.51 0.96], 'FaceAlpha', 0.09, 'EdgeColor', 'none');
            xline(ax, 0, '-', 'Color', [0.5 0.5 0.5]); yline(ax, 0, '-', 'Color', [0.5 0.5 0.5]);
            xline(ax, fl.dh_lin, '--', 'Color', [0.15 0.42 0.88], 'Label', sprintf('dh_{lin}=%.1fm', fl.dh_lin));
            yline(ax, app.FlCtrl.gamClimb.Value, '--', 'Color', [0.05 0.62 0.65], 'Label', '\gamma_{climb}');
            plot(ax, fl.dhVec, fl.g21Deg, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8, 'DisplayName', 'v2.1 Parabolic');
            plot(ax, fl.dhVec, fl.g32Deg, '-',  'Color', [0.15 0.42 0.88], 'LineWidth', 2.4, 'DisplayName', 'v3.2 C1 Smooth');
            if fl.jumpDeg > 0.01
                plot(ax, [fl.dh_lin fl.dh_lin], [app.FlCtrl.gamClimb.Value fl.gAtLinDeg], '-', 'Color', [0.85 0.16 0.16], 'LineWidth', 3.0);
            end
            xline(ax, fl.probeDh, '-', 'Color', [0.12 0.14 0.20], 'LineWidth', 1.6);
            xlim(ax, [-30 260]); ylim(ax, [-2.2 6.2]);
            xlabel(ax, 'Remaining Altitude dh = h_d - h [m]'); ylabel(ax, '\gamma_{flare} [deg]');
            title(ax, 'C1 Linear-Parabolic Flare Microscope (v3.2 vs v2.1)', 'FontSize', 10);

            % Plot 2: Flare Race
            ax = app.AxFlRace; cla(ax); hold(ax, 'on');
            yline(ax, 0, '-', 'Color', [0.08 0.62 0.35], 'LineWidth', 1.4);
            yline(ax, fl.coasting, ':', 'Color', [0.45 0.48 0.55], 'Label', sprintf('a\\cdot\\tau^2=%.0fm', fl.coasting));
            plot(ax, fl.race21.t, fl.race21.hRel, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8);
            plot(ax, fl.race32.t, fl.race32.hRel, '-',  'Color', [0.15 0.42 0.88], 'LineWidth', 2.2);
            xlim(ax, [0 11.5]); ylim(ax, [-110 max(42, fl.race21.maxOver + 10)]);
            xlabel(ax, 'Time from Flare Entry [s]'); ylabel(ax, 'h - h_d [m]');
            title(ax, 'Flare Race: v3.2 (solid) vs v2.1 (dashed)', 'FontSize', 10);

            % Plot 3: Pull-Up Mach Surge
            ax = app.AxFlSurge; cla(ax); hold(ax, 'on');
            yline(ax, app.Cfg.dM_tol, '--r', 'LineWidth', 1.4, 'Label', sprintf('dM_{tol}=%.3f', app.Cfg.dM_tol));
            plot(ax, fl.surge.gamGrid, fl.surge.dMGrid, '-', 'Color', [0.49 0.23 0.93], 'LineWidth', 2.2);
            plot(ax, app.FlCtrl.surgeGam.Value, fl.surge.dM, 'ro', 'MarkerFaceColor', [0.85 0.16 0.16], 'MarkerSize', 7);
            xlabel(ax, 'Flare Entry Angle \gamma_{entry} [deg]'); ylabel(ax, 'Unthrottled Mach Surge \Delta M [-]');
            title(ax, 'Pull-Up Mach Surge (Why Closed-Loop ER Is Essential)', 'FontSize', 10);
        end

        % =====================================================================
        % TAB 4: ANALYTICAL BODE & TROPOSPHERE
        % =====================================================================
        function updateBodeTab(app)
            bd = compute_bode_tropo(app.BdCtrl.wc.Value, app.BdCtrl.dA.Value, ...
                                    app.BdCtrl.tauG.Value, app.BdCtrl.tauExt.Value, ...
                                    app.BdCtrl.lapse.Value, app.BdCtrl.sClimb.Value);

            app.LblBdKpi.Text = sprintf([ ...
                'Phase Margin: v3.2 = %.1f°  vs  v2.1 = %.1f° (+%.1f°)\n' ...
                'ω_h (rolloff): v3.2 = %.3f  vs  v2.1 = %.3f rad/s\n' ...
                'Troposphere: M_sing = %.2f | G_true/G_used = %.2f–%.2f'], ...
                bd.pm32, bd.pm21, bd.pm32 - bd.pm21, bd.wh32, bd.wh21, bd.M_sing, bd.minR32, bd.maxR32);

            app.LblBdInsight.Text = sprintf( ...
                's_climb·V raises G_sens by %.2fx, boosting Phase Margin and keeping tropospheric gain strictly positive (%.2f–%.2f) with zero sign reversal at M=%.2f.', ...
                bd.gainRatio, bd.minR32, bd.maxR32, bd.M_sing);

            % Bode Magnitude
            ax = app.AxBdMag; cla(ax); hold(ax, 'on');
            semilogx(ax, bd.w, bd.db21, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8);
            semilogx(ax, bd.w, bd.db32, '-',  'Color', [0.15 0.42 0.88], 'LineWidth', 2.2);
            yline(ax, 0, '-', 'Color', [0.45 0.48 0.55]);
            ax.XScale = 'log'; xlim(ax, [0.01 1.5]); ylim(ax, [-35 35]);
            ylabel(ax, 'Magnitude [dB]'); title(ax, 'Open-Loop Bode Magnitude (v3.2 vs v2.1)', 'FontSize', 10);

            % Bode Phase
            ax = app.AxBdPhase; cla(ax); hold(ax, 'on');
            patch(ax, [0.01 1.5 1.5 0.01], [-205 -205 -180 -180], [0.94 0.27 0.27], 'FaceAlpha', 0.10, 'EdgeColor', 'none');
            yline(ax, -180, '-', 'Color', [0.85 0.18 0.18], 'LineWidth', 1.3);
            semilogx(ax, bd.w, bd.ph21, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8);
            semilogx(ax, bd.w, bd.ph32, '-',  'Color', [0.15 0.42 0.88], 'LineWidth', 2.2);
            if isfinite(bd.wc32), plot(ax, [bd.wc32 bd.wc32], [-180 -180+bd.pm32], '-', 'Color', [0.15 0.42 0.88], 'LineWidth', 2.6); end
            if isfinite(bd.wc21), plot(ax, [bd.wc21 bd.wc21], [-180 -180+bd.pm21], '-', 'Color', [0.90 0.52 0.08], 'LineWidth', 2.6); end
            ax.XScale = 'log'; xlim(ax, [0.01 1.5]); ylim(ax, [-205 -85]);
            xlabel(ax, 'Frequency \omega [rad/s]'); ylabel(ax, 'Phase [deg]');
            title(ax, sprintf('Open-Loop Bode Phase | PM: %.1f° (v3.2) vs %.1f° (v2.1)', bd.pm32, bd.pm21), 'FontSize', 10);

            % Troposphere Gain Ratio
            ax = app.AxTropo; cla(ax); hold(ax, 'on');
            patch(ax, [1.6 3.3 3.3 1.6], [-0.5 -0.5 0 0], [0.94 0.27 0.27], 'FaceAlpha', 0.10, 'EdgeColor', 'none');
            yline(ax, 0, '-', 'Color', [0.85 0.18 0.18], 'LineWidth', 1.4);
            xline(ax, bd.M_sing, '--r', 'LineWidth', 1.3, 'Label', sprintf('M_{sing}=%.2f', bd.M_sing));
            plot(ax, bd.MVec, bd.r21, '--', 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8);
            plot(ax, bd.MVec, bd.r32, '-',  'Color', [0.15 0.42 0.88], 'LineWidth', 2.4);
            xlim(ax, [1.6 3.3]); ylim(ax, [-0.5 1.1]);
            xlabel(ax, 'Mach Number M [-]'); ylabel(ax, 'G_{true} / G_{used}');
            title(ax, 'Tropospheric Gain Ratio (No Sign Reversal in v3.2)', 'FontSize', 10);
        end

        % =====================================================================
        % TAB 5: PLUGGABLE MODELS, EXTENSIBLE INPUTS & ENVELOPE MAPS
        % =====================================================================
        function onBrowseModel(app, kind, filterSpec)
            [f, p] = uigetfile(filterSpec, sprintf('Select Custom %s Model File', upper(kind)));
            figure(app.Fig); % bring app back to front
            if isequal(f, 0), return; end
            fullPath = fullfile(p, f);
            try
                if strcmp(kind, 'aero')
                    app.setAeroModel(fullPath);
                else
                    app.setEngineModel(fullPath);
                end
                app.drawTab1();
                app.drawModelMaps();
            catch ME
                uialert(app.Fig, ME.message, sprintf('Failed to Load %s Model', upper(kind)));
            end
        end

        function onLoadExample(app, kind, fileName)
            fp = fullfile(app.RootDir, 'examples', fileName);
            try
                if strcmp(kind, 'aero')
                    app.setAeroModel(fp);
                else
                    app.setEngineModel(fp);
                end
                app.drawTab1();
                app.drawModelMaps();
            catch ME
                uialert(app.Fig, ME.message, 'Example Load Error');
            end
        end

        function onLoadCtxExamples(app)
            try
                app.onApplyExtras();
                app.setAeroModel(fullfile(app.RootDir, 'examples', 'example_aero_extensible_ctx.m'));
                app.setEngineModel(fullfile(app.RootDir, 'examples', 'example_engine_extensible_ctx.m'));
                app.drawTab1();
                app.drawModelMaps();
            catch ME
                uialert(app.Fig, ME.message, 'Example Load Error');
            end
        end

        function onSaveTemplate(app, kind)
            defName = sprintf('my_%s_model.m', kind);
            [f, p] = uiputfile('*.m', sprintf('Save Editable %s Model Template', upper(kind)), defName);
            figure(app.Fig);
            if isequal(f, 0), return; end
            try
                export_model_templates(kind, fullfile(p, f));
                uialert(app.Fig, sprintf('Template saved to:\n%s', fullfile(p, f)), 'Template Exported', 'Icon', 'success');
            catch ME
                uialert(app.Fig, ME.message, 'Template Save Error');
            end
        end

        function onApplyExtras(app)
            % Safe key=value parser (zero eval!) into cfg.modelExtras
            lines = app.TxtExtras.Value;
            S = struct();
            for i = 1:numel(lines)
                ln = strtrim(char(lines{i}));
                if isempty(ln) || ln(1) == '%', continue; end
                eqPos = strfind(ln, '=');
                if isempty(eqPos), continue; end
                k = matlab.lang.makeValidName(strtrim(ln(1:eqPos(1)-1)));
                vStr = strtrim(ln(eqPos(1)+1:end));
                vNum = str2double(vStr);
                if ~isnan(vNum)
                    S.(k) = vNum;
                else
                    S.(k) = vStr;
                end
            end
            app.Cfg.modelExtras = S;
            app.ModelsDirty = true;
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.onEvalProbe();
            if app.Tabs.SelectedTab == app.Tabs.Children(5)
                app.drawModelMaps();
            end
            app.updateEquationsBar();
        end

        function syncExtrasTextArea(app)
            fn = fieldnames(app.Cfg.modelExtras);
            if isempty(fn)
                app.TxtExtras.Value = {'% key = value'};
                return;
            end
            lines = cell(numel(fn), 1);
            for i = 1:numel(fn)
                v = app.Cfg.modelExtras.(fn{i});
                if isnumeric(v) && isscalar(v)
                    lines{i} = sprintf('%s = %g', fn{i}, v);
                else
                    lines{i} = sprintf('%s = %s', fn{i}, char(string(v)));
                end
            end
            app.TxtExtras.Value = lines;
        end

        function updateModelsTabInfo(app)
            app.LblAeroInfo.Text = sprintf('Active: %s\nSig: %s | alphaTrim=%s', ...
                app.AeroModel.name, app.AeroModel.signature, app.okStr(app.AeroModel.hasAlpha));
            app.LblEngInfo.Text  = sprintf('Active: %s\nSig: %s | nativeER=%s', ...
                app.EngineModel.name, app.EngineModel.signature, app.okStr(app.EngineModel.nativeER));
            app.LblActiveModels.Text = sprintf('Aero: %s   |   Engine: %s', ...
                app.AeroModel.name, app.EngineModel.name);
            app.onEvalProbe();
        end

        function onEvalProbe(app)
            h  = app.ProbeCtrl.h.Value;
            M  = app.ProbeCtrl.M.Value;
            aD = app.ProbeCtrl.a.Value;
            ph = app.ProbeCtrl.p.Value;
            atm = isa_atmosphere(h, app.Cfg.lapse);
            V   = M * atm.a;
            ctx = make_model_state(h, M, aD*pi/180, 0, V, atm, ph, app.Cfg.phi_max, app.Cfg.phi_min, ...
                                   ph >= app.Cfg.phi_max-1e-3, app.Cfg.mass, app.Cfg.S_ref, 0, app.Cfg.modelExtras);
            ae = app.AeroModel.evalFn(ctx);
            en = app.EngineModel.evalFn(ctx);
            D  = ae.D * app.Cfg.dragScale;
            L  = ae.L;
            T  = en.T * app.Cfg.thrustScale;
            Tf = en.T_full * app.Cfg.thrustScale;
            A  = (T - D) / max(app.Cfg.mass, 1.0);
            LD = L / max(D, 1e-3);
            app.LblProbeOut.Text = sprintf([ ...
                'Aero:   D = %.2f kN (CD=%.3f) | L = %.2f kN (CL=%.3f) | L/D = %.2f\n' ...
                'Engine: T = %.2f kN (T_full = %.2f kN) | mdot_f = %.3f kg/s\n' ...
                'Net Accel: (T - D)/m = %+.2f m/s^2  (q_bar = %.1f kPa)'], ...
                D/1000, ae.CD, L/1000, ae.CL, LD, T/1000, Tf/1000, en.mdot_f, A, ctx.q_bar/1000);
        end

        function drawModelMaps(app)
            app.ModelsDirty = false;
            hGrid = linspace(0, 22000, 24);
            MGrid = linspace(1.5, 3.5, 24);
            Tmap  = zeros(numel(MGrid), numel(hGrid));
            Dmap  = zeros(numel(MGrid), numel(hGrid));
            Amap  = zeros(numel(MGrid), numel(hGrid));
            g0    = 9.80665;

            for ih = 1:numel(hGrid)
                h = hGrid(ih);
                atm = isa_atmosphere(h, app.Cfg.lapse);
                for im = 1:numel(MGrid)
                    M = MGrid(im);
                    V = M * atm.a;
                    ctx = make_model_state(h, M, 0, 0, V, atm, app.Cfg.phi_max, app.Cfg.phi_max, app.Cfg.phi_min, ...
                                           true, app.Cfg.mass, app.Cfg.S_ref, 0, app.Cfg.modelExtras);
                    % Approximate 1-g alpha trim for envelope map
                    if app.AeroModel.hasAlpha && app.Cfg.useLiftTrim
                        o0 = app.AeroModel.evalFn(ctx);
                        ctx1 = ctx; ctx1.alpha = 0.03; ctx1.alpha_deg = 0.03*180/pi;
                        o1 = app.AeroModel.evalFn(ctx1);
                        dL = (o1.L - o0.L) / 0.03;
                        if abs(dL) > 1
                            aT = min(max((app.Cfg.mass*g0 - o0.L)/dL, -0.25), 0.25);
                            ctx.alpha = aT; ctx.alpha_deg = aT*180/pi;
                        end
                    end
                    ae = app.AeroModel.evalFn(ctx);
                    en = app.EngineModel.evalFn(ctx);
                    D  = ae.D * app.Cfg.dragScale;
                    Tf = en.T_full * app.Cfg.thrustScale;
                    Tmap(im, ih) = Tf / 1000.0;
                    Dmap(im, ih) = D  / 1000.0;
                    Amap(im, ih) = (Tf - D) / max(app.Cfg.mass, 1.0);
                end
            end

            % 1. Net Excess Acceleration (T_full - D)/m Map
            ax = app.AxMapExcess; cla(ax); hold(ax, 'on');
            contourf(ax, hGrid/1000, MGrid, Amap, 14, 'LineColor', 'none');
            contour(ax, hGrid/1000, MGrid, Amap, [0 0], 'r-', 'LineWidth', 2.0);
            colorbar(ax);
            if ~isempty(app.SimRes) && ~isempty(app.SimRes.traceH)
                plot(ax, app.SimRes.traceH/1000, app.SimRes.traceM, 'w-', 'LineWidth', 2.4);
                plot(ax, app.SimRes.traceH/1000, app.SimRes.traceM, 'k--', 'LineWidth', 1.2);
            end
            xlabel(ax, 'Altitude h [km]'); ylabel(ax, 'Mach M [-]');
            title(ax, 'Net Excess Acceleration (T_{full} - D)/m [m/s^2]  (Red = T=D Boundary, White = Trajectory)', 'FontSize', 10);

            % 2. Engine Full-Thrust Map T_full(h, M) [kN]
            ax = app.AxMapThrust; cla(ax); hold(ax, 'on');
            contourf(ax, hGrid/1000, MGrid, Tmap, 12, 'LineColor', 'none');
            colorbar(ax);
            if ~isempty(app.SimRes) && ~isempty(app.SimRes.traceH)
                plot(ax, app.SimRes.traceH/1000, app.SimRes.traceM, 'w-', 'LineWidth', 2.0);
            end
            xlabel(ax, 'Altitude h [km]'); ylabel(ax, 'Mach M [-]');
            title(ax, sprintf('Engine Map T_{full}(h, M) [kN] — %s', app.EngineModel.name), 'Interpreter', 'none', 'FontSize', 9.5);

            % 3. Aero Plot: L/D Polar vs Alpha OR Drag Map D(h, M)
            ax = app.AxMapAero; cla(ax); hold(ax, 'on');
            if strcmp(app.DdAeroMapMode.Value, 'L/D Polar vs Alpha')
                colorbar(ax, 'off');
                aDeg = linspace(-2, 12, 45);
                Ms   = [2.0, 2.5, 2.9];
                cols = [0.15 0.42 0.88; 0.08 0.62 0.35; 0.49 0.23 0.93];
                atmP = isa_atmosphere(app.ProbeCtrl.h.Value, app.Cfg.lapse);
                for k = 1:numel(Ms)
                    LDv = zeros(size(aDeg));
                    for j = 1:numel(aDeg)
                        ctx = make_model_state(app.ProbeCtrl.h.Value, Ms(k), aDeg(j)*pi/180, 0, Ms(k)*atmP.a, atmP, ...
                                               app.Cfg.phi_max, app.Cfg.phi_max, app.Cfg.phi_min, true, app.Cfg.mass, app.Cfg.S_ref, 0, app.Cfg.modelExtras);
                        ae = app.AeroModel.evalFn(ctx);
                        LDv(j) = ae.L / max(ae.D * app.Cfg.dragScale, 1e-3);
                    end
                    plot(ax, aDeg, LDv, 'Color', cols(k,:), 'LineWidth', 2.0, 'DisplayName', sprintf('M=%.1f', Ms(k)));
                end
                legend(ax, 'Location', 'southeast');
                xlabel(ax, 'Angle of Attack \alpha [deg]'); ylabel(ax, 'Lift-to-Drag Ratio L/D [-]');
                title(ax, sprintf('Aero L/D Polar at h=%.1f km — %s', app.ProbeCtrl.h.Value/1000, app.AeroModel.name), 'Interpreter', 'none', 'FontSize', 9.5);
            else
                contourf(ax, hGrid/1000, MGrid, Dmap, 12, 'LineColor', 'none');
                colorbar(ax);
                xlabel(ax, 'Altitude h [km]'); ylabel(ax, 'Mach M [-]');
                title(ax, sprintf('Aero Drag Map D(h, M) [kN] — %s', app.AeroModel.name), 'Interpreter', 'none', 'FontSize', 9.5);
            end
        end

        % =====================================================================
        % TAB 6: AUDIT LAB & LIVE CODE TELEMETRY
        % =====================================================================
        function onAuditFlag(app, fieldName, val)
            app.Cfg.(fieldName) = logical(val);
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function onDemoStickyBug(app)
            app.applySimPreset('stickyDemo');
            app.Cfg.stickyBackstopBug = true;
            app.ChkSticky.Value = true;
            app.McDirty = true;
            app.recomputeSim(true);
            app.drawTab1();
            app.updateCodeTab();
            app.Tabs.SelectedTab = app.Tabs.Children(1);
        end

        function onDemoDhLinBug(app)
            app.applySimPreset('nominal');
            app.Cfg.M0 = 2.00; app.Cfg.M0_nom = 2.10; app.Cfg.thrustScale = 0.89;
            app.Cfg.buggyCapture = true;
            app.syncSimControlsFromCfg();
            app.McDirty = true;
            app.recomputeSim(true);
            app.drawTab1();
            app.updateCodeTab();
            app.Tabs.SelectedTab = app.Tabs.Children(1);
        end

        function onClearLegacyFlags(app)
            app.Cfg.stickyBackstopBug = false;
            app.Cfg.buggyCapture      = false;
            app.Cfg.v21Flare          = false;
            app.Cfg.reseedBug         = false;
            app.syncSimControlsFromCfg();
            app.McDirty = true;
            app.recomputeSim(false);
            app.drawTab1();
            app.updateCodeTab();
            app.updateEquationsBar();
        end

        function updateCodeTab(app)
            if isempty(app.SimRes) || isempty(app.SimRes.hist.t), return; end
            H = app.SimRes.hist;
            i = app.currentSampleIdx();
            R2D = 180.0 / pi;
            app.LblCodeTelemetry.Text = sprintf([ ...
                't=%.2fs | h=%.0fm (dh=%.0fm, dh_lin=%.1fm) | M=%.3f (M_ref=%.3f, e_M=%+.3f)\n' ...
                'γ=%.2f° γ_cmd=%.2f° γ_trim=%.2f° | max_thrust=%d er_backstop=%d cruise_latched=%d | φ=%.2f | end_flag=%d'], ...
                H.t(i), H.h(i), H.dh(i), H.dh_lin(i), H.M(i), H.M_ref(i), H.e_M(i), ...
                H.gam(i)*R2D, H.gam_cmd(i)*R2D, H.gam_trim(i)*R2D, ...
                H.max_thrust(i), H.er_backstop(i), H.cruise_latched(i), H.phi(i), H.end_flag(i));
            app.updateVerificationChecks();
        end

        function updateVerificationChecks(app)
            if isempty(app.TblChecks) || ~isvalid(app.TblChecks), return; end
            s = app.SimRes;
            c1 = 'Ready';
            if ~isempty(s) && app.Cfg.thrustScale >= 1.30 && app.Cfg.sigma_M >= 0.004
                if s.passed && s.rapidChatter == 0 && s.mtTransitions <= 1 && s.maxM <= 2.975
                    c1 = 'PASS';
                else
                    c1 = 'CHECK';
                end
            end
            c2 = 'Ready';
            if ~isempty(app.McRes)
                if app.McRes.passRate >= 95 && app.McRes.chatterRuns == 0
                    c2 = sprintf('PASS (%.0f%%)', app.McRes.passRate);
                else
                    c2 = sprintf('%.0f%% / ch=%d', app.McRes.passRate, app.McRes.chatterRuns);
                end
            end
            bd = compute_bode_tropo(app.BdCtrl.wc.Value, app.BdCtrl.dA.Value, ...
                                    app.BdCtrl.tauG.Value, app.BdCtrl.tauExt.Value, ...
                                    app.BdCtrl.lapse.Value, app.BdCtrl.sClimb.Value);
            if bd.pm32 >= 50.0, c3 = sprintf('PASS (%.1f°)', bd.pm32); else, c3 = sprintf('LOW (%.1f°)', bd.pm32); end

            app.TblChecks.Data = { ...
                '1. Hot 1.35x + Noise (<=1 Sw, 0 chatter)', c1; ...
                '2. Monte Carlo (>=95% pass, 0 chatter)',   c2; ...
                '3. Bode Phase Margin (>=50 deg)',          c3};
        end

        % =====================================================================
        % PERSISTENT ALWAYS-VISIBLE PHYSICAL & GUIDANCE EQUATIONS BAR
        % =====================================================================
        function updateEquationsBar(app)
            app.EqCol1.Text = sprintf([ ...
                '3-DOF EOM & Lift Trim:\n' ...
                '  dh/dt = V·sin(γ)    |  dV/dt = (T(h,M,φ) − D(h,M,α))/m − g₀·sin(γ)\n' ...
                '  dγ/dt = clamp((γ_cmd − γ)/τ_γ, ±1.5g₀/V)\n' ...
                '  L(h,M,α) = m·(g₀·cos(γ) + V·dγ/dt)   [LiftTrim=%s, MassBurn=%s]'], ...
                app.onOffStr(app.Cfg.useLiftTrim), app.onOffStr(app.Cfg.useMassBurn));

            app.EqCol2.Text = sprintf([ ...
                'v3.2 Guidance Law & Closed-Loop ER:\n' ...
                '  M_ref = (M_d−ΔM_fl) − s_climb·max(h_d−h,0) | G_sens = g₀/a + s_climb·V\n' ...
                '  K_p = ω_c/(G_sens·max(cosγ,0.2)) | dh_lin = a_flare/(V²·K_h²)\n' ...
                '  max_thrust = ¬(cruise_latched ∨ er_backstop) | τ_φ·dφ/dt + φ = sat(φ_I+K_p,φ(M_d−M))']);

            app.EqCol3.Text = sprintf([ ...
                'Active Terminal Window & Operating State:\n' ...
                '  end_flag: |h_d−h| ≤ %.0fm, |M_d−M| ≤ %.3f, |γ| ≤ %.2f°\n' ...
                '  IC: h₀=%.1fkm, M₀=%.2f, γ₀=%.1f° -> Target: %.1fkm, M=%.2f\n' ...
                '  m=%.0fkg, S=%.3fm² | Aero: %s | Eng: %s'], ...
                app.Cfg.dh_tol, app.Cfg.dM_tol, app.Cfg.dgam_tol_deg, ...
                app.Cfg.h0/1000, app.Cfg.M0, app.Cfg.gam0_deg, app.Cfg.hd/1000, app.Cfg.Md, ...
                app.Cfg.mass, app.Cfg.S_ref, app.AeroModel.name, app.EngineModel.name);
        end

        % =====================================================================
        % EXPORT & CLEANUP
        % =====================================================================
        function onPopOutFigures(app)
            if isempty(app.SimRes), return; end
            export_sim_figures(app.SimRes, app.Cfg, app.AeroModel, app.EngineModel);
        end

        function onExportWorkspace(app)
            assignin('base', 'ramjet_cfg', app.Cfg);
            assignin('base', 'ramjet_sim', app.SimRes);
            assignin('base', 'ramjet_mc',  app.McRes);
            assignin('base', 'ramjet_aero', app.AeroModel);
            assignin('base', 'ramjet_engine', app.EngineModel);
            uialert(app.Fig, ...
                'Exported to base workspace: ramjet_cfg, ramjet_sim, ramjet_mc, ramjet_aero, ramjet_engine.', ...
                'Exported to Workspace', 'Icon', 'success');
        end

        function onSaveSession(app)
            [f, p] = uiputfile('*.mat', 'Save Ramjet Lab Session', 'ramjet_v32_session.mat');
            figure(app.Fig);
            if isequal(f, 0), return; end
            cfg = app.Cfg; simRes = app.SimRes; mcRes = app.McRes; %#ok<NASGU>
            aeroMeta = rmfield(app.AeroModel, 'evalFn'); %#ok<NASGU>
            engMeta  = rmfield(app.EngineModel, 'evalFn'); %#ok<NASGU>
            save(fullfile(p, f), 'cfg', 'simRes', 'mcRes', 'aeroMeta', 'engMeta');
            uialert(app.Fig, sprintf('Session saved to:\n%s', fullfile(p, f)), 'Saved', 'Icon', 'success');
        end

        function onClose(app)
            app.delete();
        end

        function s = okStr(~, cond)
            if cond, s = 'OK'; else, s = 'WARN'; end
        end

        function s = onOffStr(~, cond)
            if cond, s = 'ON'; else, s = 'OFF'; end
        end
    end
end
