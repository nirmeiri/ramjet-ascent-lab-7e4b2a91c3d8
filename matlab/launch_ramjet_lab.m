function app = launch_ramjet_lab()
% LAUNCH_RAMJET_LAB Launch the offline MATLAB R2023b+ Ramjet Ascent Lab (v3.2).
%   app = launch_ramjet_lab()
%
%   Automatically adds core/, models/, ui/, and examples/ to the MATLAB path,
%   verifies MATLAB release compatibility (R2023b+ recommended), and opens the
%   interactive 6-tab UI with pluggable Aero (Drag+Lift) and Engine models.
%
%   100% pure base MATLAB — zero external toolboxes, zero internet access needed.

    rootDir = fileparts(mfilename('fullpath'));
    addpath(rootDir, ...
            fullfile(rootDir, 'core'), ...
            fullfile(rootDir, 'models'), ...
            fullfile(rootDir, 'ui'), ...
            fullfile(rootDir, 'examples'));

    % Friendly version check (R2023b = MATLAB 23.2)
    try
        if verLessThan('matlab', '23.2') %#ok<VERLESSMATLAB>
            warning('RamjetLab:MatlabVersion', ...
                'This app targets MATLAB R2023b (23.2) or newer. Detected %s; proceeding anyway.', version('-release'));
        end
    catch
    end

    app = RamjetAscentLabApp();
end
