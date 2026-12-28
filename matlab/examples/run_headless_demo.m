%% RUN_HEADLESS_DEMO Batch (no-GUI) script demonstrating v3.2 + pluggable models.
% Run from the matlab/ directory:
%   addpath(genpath(pwd));
%   run_headless_demo

clear; clc;

% 1. Default built-in models (exact v3.2 reference)
cfg = default_sim_config();
cfg.gam0_deg     = 15.0;
cfg.dh_tol       = 150.0;
cfg.dM_tol       = 0.03;
cfg.dgam_tol_deg = 1.0;

aeroDefault = load_aero_model('default');
engDefault  = load_engine_model('default');
resDefault  = run_ascent_sim(cfg, aeroDefault, engDefault);

fprintf('[Default v3.2] status=%s, endT=%.1fs, maxM=%.3f, minPhi=%.2f, Sw=%d, over=%.1fm\n', ...
    resDefault.status, resDefault.endT, resDefault.maxM, resDefault.minPhi, ...
    resDefault.mtTransitions, resDefault.overshoot);

% 2. Custom .m Aero (h, M, alpha) + Simple .m Engine (h, M) -> T
rootDir = fileparts(fileparts(mfilename('fullpath')));
aeroCustom = load_aero_model(fullfile(rootDir, 'examples', 'example_aero_simple_hm_alpha.m'));
engCustom  = load_engine_model(fullfile(rootDir, 'examples', 'example_engine_simple_hm.m'));
resCustom  = run_ascent_sim(cfg, aeroCustom, engCustom);

fprintf('[Custom .m]    status=%s, endT=%.1fs, maxM=%.3f, minPhi=%.2f, maxAlpha=%.2f deg\n', ...
    resCustom.status, resCustom.endT, resCustom.maxM, resCustom.minPhi, resCustom.maxAlphaDeg);

% 3. Custom CSV lookup tables
aeroCsv = load_aero_model(fullfile(rootDir, 'examples', 'example_aero_table.csv'));
engCsv  = load_engine_model(fullfile(rootDir, 'examples', 'example_engine_table.csv'));
resCsv  = run_ascent_sim(cfg, aeroCsv, engCsv);

fprintf('[Custom CSV]   status=%s, endT=%.1fs, maxM=%.3f, minPhi=%.2f\n', ...
    resCsv.status, resCsv.endT, resCsv.maxM, resCsv.minPhi);

% 4. Upgraded extensible ctx models with custom ctx.extras parameters
cfgExt = cfg;
cfgExt.modelExtras = struct('roughnessFactor', 1.02, 'inletEfficiency', 0.98);
aeroExt = load_aero_model(fullfile(rootDir, 'examples', 'example_aero_extensible_ctx.m'));
engExt  = load_engine_model(fullfile(rootDir, 'examples', 'example_engine_extensible_ctx.m'));
resExt  = run_ascent_sim(cfgExt, aeroExt, engExt);

fprintf('[Extensible]   status=%s, endT=%.1fs, maxM=%.3f, minPhi=%.2f, fuel=%.1f kg\n', ...
    resExt.status, resExt.endT, resExt.maxM, resExt.minPhi, resExt.climbFuelKg);
