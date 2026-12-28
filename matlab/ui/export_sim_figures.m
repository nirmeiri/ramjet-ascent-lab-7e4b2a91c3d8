function fig = export_sim_figures(simRes, cfg, aeroModel, engineModel)
% EXPORT_SIM_FIGURES Pop out a publication-quality 2x2 figure of the active 3-DOF run.
%   fig = export_sim_figures(simRes, cfg, aeroModel, engineModel)
%
%   Produces a standalone MATLAB figure suitable for reports or exportgraphics().

    H = simRes.hist;
    RAD2DEG = 180.0 / pi;

    fig = figure('Name', sprintf('Ramjet Ascent v3.2 — 3-DOF Summary (%s)', upper(simRes.status)), ...
                 'NumberTitle', 'off', 'Color', [1 1 1], 'Position', [90 70 1220 760]);
    tl = tiledlayout(fig, 2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, sprintf('Ramjet Ascent v3.2 | Status: %s | Aero: %s | Engine: %s', ...
                      upper(simRes.status), aeroModel.name, engineModel.name), ...
          'Interpreter', 'none', 'FontWeight', 'bold');

    % 1. Phase Plane (h, M)
    ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on');
    hGrid = linspace(0, max(cfg.hd + 2500, 18500), 100);
    mRefLine = simRes.M_d_star - simRes.s_climb * max(cfg.hd - hGrid, 0);
    xline(ax1, 11.0, '--', 'Color', [0.45 0.5 0.6], 'Label', '11 km');
    yline(ax1, cfg.M_min, '--r', 'LineWidth', 1.3, 'Label', sprintf('M_{min}=%.2f', cfg.M_min));
    rectangle(ax1, 'Position', [(cfg.hd - cfg.dh_tol)/1000, cfg.Md - cfg.dM_tol, 2*cfg.dh_tol/1000, 2*cfg.dM_tol], ...
              'FaceColor', [0.1 0.72 0.45 0.25], 'EdgeColor', [0.05 0.6 0.35], 'LineWidth', 1.5);
    plot(ax1, hGrid/1000, mRefLine, '--', 'Color', [0.92 0.45 0.1], 'LineWidth', 1.5, 'DisplayName', 'M_{ref}(h)');
    plot(ax1, H.h/1000, H.M, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.2, 'DisplayName', 'Trajectory');
    erMask = ~H.max_thrust;
    if any(erMask)
        plot(ax1, H.h(erMask)/1000, H.M(erMask), '.', 'Color', [0.49 0.23 0.93], 'MarkerSize', 6, 'DisplayName', 'ER Hold');
    end
    plot(ax1, cfg.h0/1000, cfg.M0, 'bo', 'MarkerFaceColor', [0.15 0.40 0.90], 'MarkerSize', 7, 'DisplayName', 'Start');
    plot(ax1, cfg.hd/1000, cfg.Md, 'gs', 'MarkerFaceColor', [0.06 0.65 0.40], 'MarkerSize', 7, 'DisplayName', 'Target');
    xlabel(ax1, 'Altitude h [km]'); ylabel(ax1, 'Mach M [-]');
    title(ax1, sprintf('Phase Plane (h, M) | Box: \\pm%.0fm, \\pm%.3fM', cfg.dh_tol, cfg.dM_tol));
    legend(ax1, 'Location', 'southeast');

    % 2. Mach vs Time
    ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on');
    tEnd = max(H.t(end), 10);
    patch(ax2, [0 tEnd tEnd 0], [cfg.Md-cfg.dM_tol cfg.Md-cfg.dM_tol cfg.Md+cfg.dM_tol cfg.Md+cfg.dM_tol], ...
          [0.1 0.75 0.45], 'FaceAlpha', 0.20, 'EdgeColor', 'none', 'DisplayName', 'M_d \pm dM_{tol}');
    yline(ax2, cfg.M_min, '--r', 'LineWidth', 1.2, 'DisplayName', 'M_{min}');
    plot(ax2, H.t, H.M_ref, '--', 'Color', [0.92 0.45 0.1], 'LineWidth', 1.5, 'DisplayName', 'M_{ref}(t)');
    plot(ax2, H.t, H.M, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.0, 'DisplayName', 'M(t)');
    xlabel(ax2, 'Time t [s]'); ylabel(ax2, 'Mach M [-]');
    title(ax2, 'Mach Tracking M(t) vs M_{ref}(t)');
    legend(ax2, 'Location', 'southeast');

    % 3. Angles (gamma, gamma_cmd, gamma_trim, alpha_trim)
    ax3 = nexttile(tl); hold(ax3, 'on'); grid(ax3, 'on');
    plot(ax3, H.t, H.gam * RAD2DEG, 'Color', [0.15 0.40 0.90], 'LineWidth', 2.0, 'DisplayName', '\gamma');
    plot(ax3, H.t, H.gam_cmd * RAD2DEG, '--', 'Color', [0.05 0.65 0.65], 'LineWidth', 1.4, 'DisplayName', '\gamma_{cmd}');
    plot(ax3, H.t, H.gam_trim * RAD2DEG, 'Color', [0.92 0.45 0.1], 'LineWidth', 1.4, 'DisplayName', '\gamma_{trim}');
    plot(ax3, H.t, H.alpha_deg, ':', 'Color', [0.49 0.23 0.93], 'LineWidth', 1.6, 'DisplayName', '\alpha_{trim}');
    xlabel(ax3, 'Time t [s]'); ylabel(ax3, 'Angle [deg]');
    title(ax3, 'Flight-Path & Trim Angle of Attack [deg]');
    legend(ax3, 'Location', 'northeast');

    % 4. Thrust, Drag & Closed-Loop ER phi(t)
    ax4 = nexttile(tl); grid(ax4, 'on');
    yyaxis(ax4, 'left'); hold(ax4, 'on');
    plot(ax4, H.t, H.T_full, '--', 'Color', [0.10 0.68 0.38 0.55], 'LineWidth', 1.2, 'DisplayName', 'T_{full}/m');
    plot(ax4, H.t, H.T_m, 'Color', [0.08 0.62 0.30], 'LineWidth', 2.0, 'DisplayName', 'T/m');
    plot(ax4, H.t, H.D_m, 'Color', [0.90 0.52 0.08], 'LineWidth', 1.8, 'DisplayName', 'D/m');
    ylabel(ax4, 'Specific Force [m/s^2]');
    yyaxis(ax4, 'right'); hold(ax4, 'on');
    plot(ax4, H.t, H.phi, 'Color', [0.49 0.23 0.93], 'LineWidth', 2.0, 'DisplayName', '\phi(t)');
    yline(ax4, cfg.phi_min, ':', 'Color', [0.49 0.23 0.93], 'LineWidth', 1.2, 'DisplayName', '\phi_{min}');
    ylim(ax4, [0.15 0.96]); ylabel(ax4, 'Equivalence Ratio \phi [-]');
    xlabel(ax4, 'Time t [s]');
    title(ax4, 'Specific Thrust/Drag & Closed-Loop ER \phi(t)');
    legend(ax4, 'Location', 'southwest');
end
