function fig = plot_equations_sheet(cfg, aeroModel, engineModel)
% PLOT_EQUATIONS_SHEET Pop-out publication-quality LaTeX physics & guidance sheet.
%   fig = plot_equations_sheet(cfg, aeroModel, engineModel)
%
%   Renders all active 3-DOF equations of motion, v3.2 guidance laws,
%   closed-loop ER control equations, and terminal window definitions using
%   MATLAB's built-in LaTeX text renderer (100% offline, zero toolboxes).

    if nargin < 1 || isempty(cfg),         cfg         = default_sim_config(); end
    if nargin < 2 || isempty(aeroModel),   aeroModel   = load_aero_model('default'); end
    if nargin < 3 || isempty(engineModel), engineModel = load_engine_model('default'); end

    fig = figure('Name', 'Ramjet Ascent v3.2 — Active Physical & Guidance Equations', ...
                 'NumberTitle', 'off', 'Color', [1 1 1], ...
                 'Position', [120 80 960 720]);
    ax = axes(fig, 'Position', [0.02 0.02 0.96 0.96], 'Visible', 'off');
    xlim(ax, [0 1]); ylim(ax, [0 1]);

    y = 0.96;
    dyTitle = 0.045;
    dyEq    = 0.056;

    % Header
    text(ax, 0.02, y, '\textbf{Phase 2 Ramjet Ascent Guidance (v3.2) — Active Equations}', ...
         'Interpreter', 'latex', 'FontSize', 14, 'Color', [0.08 0.14 0.28]);
    y = y - 0.04;
    line(ax, [0.02 0.98], [y y], 'Color', [0.22 0.45 0.85], 'LineWidth', 1.5);
    y = y - 0.035;

    % Section 1: 3-DOF Equations of Motion
    text(ax, 0.02, y, '\textbf{1. 3-DOF Point-Mass Equations of Motion \& Lift Trim:}', ...
         'Interpreter', 'latex', 'FontSize', 11.5, 'Color', [0.12 0.35 0.72]);
    y = y - dyEq;
    text(ax, 0.04, y, '$$\dot{h} = V\sin\gamma, \qquad \dot{V} = \frac{T(h,M,\phi) - D(h,M,\alpha)}{m} - g_0\sin\gamma, \qquad \dot{\gamma} = \mathrm{clamp}\!\left(\frac{\gamma_{\mathrm{cmd}} - \gamma}{\tau_\gamma},\; \pm \frac{1.5\,g_0}{V}\right)$$', ...
         'Interpreter', 'latex', 'FontSize', 11.5);
    y = y - dyEq;
    text(ax, 0.04, y, '$$L(h, M, \alpha_{\mathrm{trim}}) = m\left(g_0\cos\gamma + V\dot{\gamma}\right), \qquad M = \frac{V}{a(h)}, \qquad \bar{q} = \frac{1}{2}\rho(h)V^2$$', ...
         'Interpreter', 'latex', 'FontSize', 11.5);
    y = y - dyTitle - 0.015;

    % Section 2: v3.2 Guidance Law
    text(ax, 0.02, y, '\textbf{2. Target-Anchored Climb Schedule \& Gain-Scheduled PI Law (v3.2):}', ...
         'Interpreter', 'latex', 'FontSize', 11.5, 'Color', [0.12 0.35 0.72]);
    y = y - dyEq;
    text(ax, 0.04, y, '$$M_{\mathrm{ref}}(h) = (M_d - \Delta M_{\mathrm{flare}}) - s_{\mathrm{climb}}\max(h_d - h,\, 0), \qquad s_{\mathrm{climb}} = \frac{M_d - M_{0,\mathrm{nom}}}{h_d - h_{0,\mathrm{nom}}}$$', ...
         'Interpreter', 'latex', 'FontSize', 11.5);
    y = y - dyEq;
    text(ax, 0.04, y, '$$G_{\mathrm{sens}} = \frac{g_0}{a_{\mathrm{snd}}} + s_{\mathrm{climb}}\,V, \qquad K_p = \frac{\omega_c}{G_{\mathrm{sens}}\max(\cos\gamma,\, 0.2)}, \qquad \gamma_{\mathrm{climb}} = \mathrm{clamp}\!\left(\gamma_{\mathrm{trim}} + K_p (M - M_{\mathrm{ref}}),\; 0^\circ,\, 30^\circ\right)$$', ...
         'Interpreter', 'latex', 'FontSize', 11);
    y = y - dyTitle - 0.015;

    % Section 3: C1 Flare
    text(ax, 0.02, y, '\textbf{3. } $C^1$\textbf{-Smooth Linear-Parabolic Flare Law:}', ...
         'Interpreter', 'latex', 'FontSize', 11.5, 'Color', [0.12 0.35 0.72]);
    y = y - dyEq;
    text(ax, 0.04, y, '$$\Delta h_{\mathrm{lin}} = \frac{a_{\mathrm{flare}}}{V^2 K_h^2}, \qquad \gamma_{\mathrm{flare}}(\Delta h) = \begin{cases} 2\arcsin\!\sqrt{\dfrac{a_{\mathrm{flare}}(\Delta h - 0.5\Delta h_{\mathrm{lin}})}{2V^2}}, & \Delta h > \Delta h_{\mathrm{lin}} \\ \max(K_h\,\Delta h,\; -2^\circ), & \Delta h \le \Delta h_{\mathrm{lin}} \end{cases}$$', ...
         'Interpreter', 'latex', 'FontSize', 11);
    y = y - dyTitle - 0.025;

    % Section 4: ER Arbitration & Closed-Loop ER
    text(ax, 0.02, y, '\textbf{4. Single-Owner ER Arbitration (v3.2) \& Closed-Loop } $\phi(t)$ \textbf{ Control:}', ...
         'Interpreter', 'latex', 'FontSize', 11.5, 'Color', [0.12 0.35 0.72]);
    y = y - dyEq;
    text(ax, 0.04, y, '$$\gamma_{\mathrm{cap,hi}} = \min(\gamma_{\max},\,\gamma_{\mathrm{flare}}), \quad \gamma_{\mathrm{cmd}} = \begin{cases} \gamma_{\mathrm{cap,hi}}, & \mathrm{cruise\_latched} \lor \mathrm{er\_backstop} \\ \min(\gamma_{\mathrm{climb}},\,\gamma_{\mathrm{flare}}), & \mathrm{otherwise} \end{cases}, \quad \mathrm{max\_thrust} = \neg(\mathrm{cruise\_latched} \lor \mathrm{er\_backstop})$$', ...
         'Interpreter', 'latex', 'FontSize', 10.5);
    y = y - dyEq;
    text(ax, 0.04, y, '$$\tau_\phi \dot{\phi} + \phi = \mathrm{clamp}\!\left(\phi_I + K_{p,\phi}(M_d - M),\; \phi_{\min},\; \phi_{\max}\right), \qquad \phi_I\big|_{\mathrm{max\_thrust}} = \mathrm{clamp}\!\left(\phi_{\max} - K_{p,\phi}\max(M_d - M,\, 0),\; \phi_{\min},\; \phi_{\max}\right)$$', ...
         'Interpreter', 'latex', 'FontSize', 10.5);
    y = y - dyTitle - 0.015;

    % Section 5: Active Terminal Capture Window & Models
    text(ax, 0.02, y, '\textbf{5. Active Terminal Capture Box \& Loaded Plant Models:}', ...
         'Interpreter', 'latex', 'FontSize', 11.5, 'Color', [0.12 0.35 0.72]);
    y = y - dyEq;
    termEq = sprintf('$$\\mathrm{end\\_flag}:\\quad |h_d - h| \\le %.0f\\,\\mathrm{m}, \\quad |M_d - M| \\le %.3f, \\quad |\\gamma| \\le %.2f^\\circ \\qquad (h_d=%.1f\\,\\mathrm{km},\\; M_d=%.2f,\\; \\gamma_0=%.1f^\\circ)$$', ...
                     cfg.dh_tol, cfg.dM_tol, cfg.dgam_tol_deg, cfg.hd/1000, cfg.Md, cfg.gam0_deg);
    text(ax, 0.04, y, termEq, 'Interpreter', 'latex', 'FontSize', 11);
    y = y - 0.055;

    % Plain-text model metadata (no LaTeX underscore issues)
    infoStr = sprintf(['Vehicle: m = %.1f kg, S_ref = %.3f m^2, Lift Trim = %s, Mass Burn = %s\n' ...
                       'Aero Model:   %s  [%s]\n' ...
                       'Engine Model: %s  [%s]'], ...
                      cfg.mass, cfg.S_ref, onoff(cfg.useLiftTrim), onoff(cfg.useMassBurn), ...
                      aeroModel.name, aeroModel.signature, engineModel.name, engineModel.signature);
    text(ax, 0.04, y, infoStr, 'Interpreter', 'none', 'FontName', 'FixedWidth', ...
         'FontSize', 9.5, 'VerticalAlignment', 'top', 'Color', [0.15 0.18 0.24]);
end

function s = onoff(b)
    if b, s = 'ON'; else, s = 'OFF'; end
end
