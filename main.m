%% ========================================================================
%  WEEK 4 - COMPLETE MISSILE GUIDANCE SIMULATION
%  3D | PN/APN/OGL | Seeker+Filter+Dynamics | Monte Carlo + CEP
%  Zarchan Convention: ft, ft/s, ft/s^2 | g = 32.2 ft/s^2
%  Emircan Surucu - GNC Roadmap
%  ========================================================================
clear; clc; close all;
fprintf('============================================\n');
fprintf('  COMPLETE MISSILE GUIDANCE SIMULATION\n');
fprintf('============================================\n\n');

%% ========================================================================
%  DEFAULT CONFIGURATION
%  ========================================================================
cfg = struct();

% --- Missile ---
cfg.VM        = 3000;            % missile speed (ft/s)
cfg.a_max     = 30 * 32.2;      % max accel 30g (ft/s^2)
cfg.tau_auto  = 0.2;            % autopilot time constant (s)
cfg.msl_pos0  = [0; 0; 10000];  % initial position (ft)

% --- Target ---
cfg.VT          = 1000;           % target speed (ft/s)
cfg.nT          = 3 * 32.2;      % target maneuver 3g (ft/s^2)
cfg.nT_est      = 3 * 32.2;      % estimated nT for APN/OGL
cfg.tgt_pos0    = [40000; 0; 10000];  % target initial position (ft)
cfg.tgt_beta0   = pi;            % target heading: toward missile
cfg.tgt_gamma0  = 0;             % level flight
cfg.maneuver_type = 'pullup';    % 'pullup', 'weave_horiz', 'weave_vert'

% --- Seeker ---
cfg.skr_tau   = 0.1;            % gimbal time constant (s)
cfg.skr_fov   = 30 * pi/180;    % FOV half-angle (rad) = 30 deg
cfg.skr_noise = 1e-3;           % thermal noise sigma (rad) = 1 mrad

% --- Radome Error ---
cfg.radome_enabled = 0;          % 0=off, 1=on
cfg.radome_Rs      = 0.02;       % radome slope (dimensionless)

% --- Glint Noise ---
cfg.glint_enabled  = 0;          % 0=off, 1=on
cfg.glint_L        = 20;         % target size (ft)
cfg.glint_tau      = 0.1;        % glint correlation time (s)

% --- Guidance Filter ---
cfg.filter_type = 'alphabeta';   % 'alphabeta' or 'kalman'
cfg.flt_alpha = 0.5;
cfg.flt_beta  = 0.5^2 / (2 - 0.5);  % optimal alpha-beta relation
cfg.filter_Ts = 0.01;           % filter sample period (s) = 100 Hz

% --- Kalman Filter (when filter_type = 'kalman') ---
cfg.kf_Phi_s  = 4000;           % process noise spectral density

% --- Guidance Law ---
cfg.law_type  = 'PN';
cfg.Nprime    = 4;

% --- Initial Errors ---
cfg.HE_az     = -20 / 57.3;     % heading error azimuth (rad)
cfg.HE_el     = 0;              % heading error elevation (rad)
cfg.HE_az_sigma = 5 / 57.3;     % MC randomization std (rad)
cfg.HE_el_sigma = 2 / 57.3;
cfg.nT_sigma    = 2 * 32.2;     % MC nT randomization range (ft/s^2)

% --- Simulation ---
cfg.dt        = 0.01;           % normal time step (s)
cfg.dt_fine   = 0.0002;         % fine time step near intercept (s)
cfg.t_max     = 30;             % max sim time (s)
cfg.log_dt    = 0.05;           % data logging interval (s)

%% ========================================================================
%  SECTION 1: SINGLE RUN COMPARISON - PN vs APN vs OGL
%  ========================================================================
fprintf('--- Section 1: PN vs APN vs OGL (3g maneuver, HE=-20 deg) ---\n');

laws = {'PN', 'APN', 'OGL'};
colors = {'b', 'r', 'k'};

figure('Name','Guidance Comparison - Trajectory'); hold on; grid on;
figure('Name','Guidance Comparison - Accel'); hold on; grid on;
figure('Name','Guidance Comparison - Range'); hold on; grid on;

for i = 1:3
    cfg_run = cfg;
    cfg_run.law_type = laws{i};
    
    [miss, data] = sim_engine(cfg_run);
    fprintf('  %s | Miss = %.3f ft | Peak Accel = %.1f g\n', ...
            laws{i}, miss, max(data.aactual));
    
    % Trajectory (downrange vs altitude)
    figure(1);
    plot(data.msl_pos(1,:), data.msl_pos(3,:), colors{i}, 'LineWidth', 1.5);
    if i == 1
        plot(data.tgt_pos(1,:), data.tgt_pos(3,:), 'g--', 'LineWidth', 1.5);
    end
    
    % Acceleration (use achieved = after autopilot lag + saturation)
    figure(2);
    plot(data.T, data.aactual, colors{i}, 'LineWidth', 1.5);
    
    % Range
    figure(3);
    plot(data.T, data.R, colors{i}, 'LineWidth', 1.5);
end

figure(1); xlabel('Downrange [ft]'); ylabel('Altitude [ft]');
           title('Trajectories - 3g Maneuver + HE=-20 deg');
           legend('PN','Target','APN','OGL'); 
figure(2); xlabel('Time [s]'); ylabel('Achieved Accel [g]');
           title('Acceleration Profiles');
           legend(laws{:});
figure(3); xlabel('Time [s]'); ylabel('Range [ft]');
           title('Range vs Time');
           legend(laws{:});

%% ========================================================================
%  SECTION 2: SEEKER + FILTER EFFECT
%  ========================================================================
fprintf('\n--- Section 2: Effect of Seeker Noise + Filter ---\n');

figure('Name','Noise Effect - Accel'); hold on; grid on;

% Run 1: Ideal seeker (no noise)
cfg_ideal = cfg;
cfg_ideal.law_type = 'APN';
cfg_ideal.skr_noise = 0;
[miss_ideal, d_ideal] = sim_engine(cfg_ideal);

% Run 2: Noisy seeker with filter
cfg_noisy = cfg;
cfg_noisy.law_type = 'APN';
cfg_noisy.skr_noise = 1e-3;
[miss_noisy, d_noisy] = sim_engine(cfg_noisy);

% Run 3: Noisy seeker, aggressive filter
cfg_aggr = cfg;
cfg_aggr.law_type = 'APN';
cfg_aggr.skr_noise = 1e-3;
cfg_aggr.flt_alpha = 0.9;
cfg_aggr.flt_beta  = 0.9^2 / (2 - 0.9);
[miss_aggr, d_aggr] = sim_engine(cfg_aggr);

fprintf('  Ideal seeker      | Miss = %.3f ft\n', miss_ideal);
fprintf('  Noisy + filter 0.5| Miss = %.3f ft\n', miss_noisy);
fprintf('  Noisy + filter 0.9| Miss = %.3f ft\n', miss_aggr);

figure(4);
plot(d_ideal.T, d_ideal.aactual, 'b', 'LineWidth', 1.5);
plot(d_noisy.T, d_noisy.aactual, 'r', 'LineWidth', 1);
plot(d_aggr.T, d_aggr.aactual, 'k', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('Achieved Accel [g]');
title('Seeker Noise Effect on Acceleration');
legend('Ideal','Noise + \alpha=0.5','Noise + \alpha=0.9');

%% ========================================================================
%  SECTION 3: AUTOPILOT LAG EFFECT
%  ========================================================================
fprintf('\n--- Section 3: Autopilot Lag Effect ---\n');

figure('Name','Lag Effect'); hold on; grid on;

taus = [0, 0.1, 0.3, 0.5];
lag_colors = {'b','g','r','k'};

for i = 1:4
    cfg_lag = cfg;
    cfg_lag.law_type = 'APN';
    cfg_lag.skr_noise = 0;  % isolate lag effect
    cfg_lag.tau_auto = taus(i);
    
    [miss_lag, d_lag] = sim_engine(cfg_lag);
    fprintf('  tau = %.1fs | Miss = %.3f ft\n', taus(i), miss_lag);
    
    figure(5);
    plot(d_lag.T, d_lag.aactual, lag_colors{i}, 'LineWidth', 1.5);
end

xlabel('Time [s]'); ylabel('Achieved Accel [g]');
title('Effect of Autopilot Time Constant');
legend('\tau=0','\tau=0.1','\tau=0.3','\tau=0.5');

%% ========================================================================
%  SECTION 4: MONTE CARLO ANALYSIS
%  ========================================================================
fprintf('\n--- Section 4: Monte Carlo (200 runs per law) ---\n');

N_mc = 200;

figure('Name','Monte Carlo Results');

for i = 1:3
    cfg_mc = cfg;
    cfg_mc.law_type = laws{i};
    cfg_mc.skr_noise = 1e-3;
    
    fprintf('\n  Running %s Monte Carlo...\n', laws{i});
    mc = monte_carlo_run(cfg_mc, N_mc);
    
    fprintf('  %s: Mean=%.2f ft | CEP=%.2f ft | 95%%=%.2f ft | Max=%.2f ft\n', ...
            laws{i}, mc.mean_miss, mc.CEP, mc.miss_95, mc.max_miss);
    
    % Histogram
    subplot(2,2,i);
    histogram(mc.miss, 30, 'FaceAlpha', 0.7);
    xlabel('Miss Distance [ft]'); ylabel('Count');
    title(sprintf('%s: CEP=%.2f ft', laws{i}, mc.CEP));
    grid on;
    
    % Store for combined plot
    mc_results{i} = mc;
end

% Combined boxplot
subplot(2,2,4);
mc_all = [mc_results{1}.miss(:), mc_results{2}.miss(:), mc_results{3}.miss(:)];
boxplot(mc_all, laws);
ylabel('Miss Distance [ft]');
title('Miss Distance Comparison');
grid on;

%% ========================================================================
%  SECTION 5: 3D TRAJECTORY VISUALIZATION
%  ========================================================================
fprintf('\n--- Section 5: 3D Trajectory (Best Case: APN) ---\n');

cfg_3d = cfg;
cfg_3d.law_type = 'APN';
cfg_3d.skr_noise = 0.5e-3;
cfg_3d.HE_az = -15/57.3;
cfg_3d.HE_el = 5/57.3;
cfg_3d.nT = 5*32.2;
cfg_3d.nT_est = 5*32.2;

[miss_3d, d_3d] = sim_engine(cfg_3d);
fprintf('  APN 3D | Miss = %.3f ft\n', miss_3d);
plot_results(d_3d, 'APN 3D Engagement');

%% ========================================================================
%  SECTION 6: KALMAN FILTER vs ALPHA-BETA COMPARISON
%  ========================================================================
fprintf('\n--- Section 6: Kalman vs Alpha-Beta Filter (APN, 5g maneuver) ---\n');

figure('Name','KF vs AB - Accel'); hold on; grid on;
figure('Name','KF vs AB - nT Estimate'); hold on; grid on;

% Alpha-beta with APN (nT_est = known)
cfg_ab = cfg;
cfg_ab.law_type = 'APN';
cfg_ab.filter_type = 'alphabeta';
cfg_ab.nT = 5*32.2;
cfg_ab.nT_est = 5*32.2;
cfg_ab.skr_noise = 1e-3;
[miss_ab, d_ab] = sim_engine(cfg_ab);

% Kalman with APN (nT_est comes from filter)
cfg_kf = cfg;
cfg_kf.law_type = 'APN';
cfg_kf.filter_type = 'kalman';
cfg_kf.nT = 5*32.2;
cfg_kf.nT_est = 0;  % ignored, KF estimates it
cfg_kf.skr_noise = 1e-3;
cfg_kf.kf_Phi_s = 4000;
[miss_kf, d_kf] = sim_engine(cfg_kf);

fprintf('  Alpha-Beta (known nT) | Miss = %.3f ft\n', miss_ab);
fprintf('  Kalman (estimated nT) | Miss = %.3f ft\n', miss_kf);

figure(findobj('Name','KF vs AB - Accel'));
plot(d_ab.T, d_ab.aactual, 'b', 'LineWidth', 1.5);
plot(d_kf.T, d_kf.aactual, 'r', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('Achieved Accel [g]');
title('Kalman vs Alpha-Beta: Acceleration');
legend('AB (known nT)', 'Kalman (estimated nT)');

figure(findobj('Name','KF vs AB - nT Estimate'));
plot(d_ab.T, d_ab.nT_est, 'b', 'LineWidth', 1.5);
plot(d_kf.T, d_kf.nT_est, 'r', 'LineWidth', 1.5);
yline(5, 'k--', 'True nT = 5g', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('nT Estimate [g]');
title('Target Accel Estimation: Kalman vs Known');
legend('AB (constant)', 'Kalman (learning)', 'Truth');

%% ========================================================================
%  SECTION 7: RADOME + GLINT EFFECT
%  ========================================================================
fprintf('\n--- Section 7: Parasitic Effects (Radome + Glint) ---\n');

figure('Name','Parasitic Effects - Accel'); hold on; grid on;

% Baseline: no parasitic effects
cfg_clean = cfg;
cfg_clean.law_type = 'APN';
cfg_clean.filter_type = 'alphabeta';
cfg_clean.radome_enabled = 0;
cfg_clean.glint_enabled = 0;
[miss_clean, d_clean] = sim_engine(cfg_clean);

% With radome only
cfg_rad = cfg_clean;
cfg_rad.radome_enabled = 1;
cfg_rad.radome_Rs = 0.02;
[miss_rad, d_rad] = sim_engine(cfg_rad);

% With glint only
cfg_glt = cfg_clean;
cfg_glt.glint_enabled = 1;
cfg_glt.glint_L = 20;
[miss_glt, d_glt] = sim_engine(cfg_glt);

% With both
cfg_both = cfg_clean;
cfg_both.radome_enabled = 1;
cfg_both.radome_Rs = 0.02;
cfg_both.glint_enabled = 1;
cfg_both.glint_L = 20;
[miss_both, d_both] = sim_engine(cfg_both);

fprintf('  Clean           | Miss = %.3f ft\n', miss_clean);
fprintf('  Radome (Rs=.02) | Miss = %.3f ft\n', miss_rad);
fprintf('  Glint (L=20ft)  | Miss = %.3f ft\n', miss_glt);
fprintf('  Radome + Glint  | Miss = %.3f ft\n', miss_both);

figure(findobj('Name','Parasitic Effects - Accel'));
plot(d_clean.T, d_clean.aactual, 'b', 'LineWidth', 1.5);
plot(d_rad.T, d_rad.aactual, 'r', 'LineWidth', 1);
plot(d_glt.T, d_glt.aactual, 'g', 'LineWidth', 1);
plot(d_both.T, d_both.aactual, 'k', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('Achieved Accel [g]');
title('Parasitic Effects on Acceleration');
legend('Clean','Radome','Glint','Both');

%% ========================================================================
%  SUMMARY
%  ========================================================================
fprintf('\n============================================\n');
fprintf('  SIMULATION COMPLETE\n');
fprintf('============================================\n');
fprintf('  Modules: Target, Geometry, Seeker, Filter, Guidance, Dynamics\n');
fprintf('  Guidance Laws: PN, APN, OGL\n');
fprintf('  Filters: Alpha-Beta, 3-State Kalman\n');
fprintf('  Parasitic Effects: Radome error, Glint noise\n');
fprintf('  Features: 3D, Monte Carlo, CEP\n');
fprintf('============================================\n');
