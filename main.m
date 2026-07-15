%% ========================================================================
%  3B FUZE GUDUM SIMULASYONU - ANA CALISTIRMA DOSYASI
%  PN / APN / OGL  +  seeker + filtre + otopilot  +  Monte Carlo
%  Birim: ft, ft/s, ft/s^2 (Zarchan konvansiyonu), g = 32.2 ft/s^2
%  Emircan Surucu
%  ========================================================================
clear; clc; close all;
fprintf('============================================\n');
fprintf('  FUZE GUDUM SIMULASYONU\n');
fprintf('============================================\n\n');

%% ========================================================================
%  VARSAYILAN KONFIGURASYON
%  ========================================================================
cfg = struct();

% --- Fuze ---
cfg.VM        = 3000;            % fuze hizi (ft/s)
cfg.a_max     = 30 * 32.2;      % maksimum ivme 30g (ft/s^2)
cfg.tau_auto  = 0.2;            % otopilot zaman sabiti (s)
cfg.msl_pos0  = [0; 0; 10000];  % baslangic konumu (ft)

% --- Hedef ---
cfg.VT          = 1000;           % hedef hizi (ft/s)
cfg.nT          = 3 * 32.2;      % hedef manevrasi 3g (ft/s^2)
cfg.nT_est      = 3 * 32.2;      % APN/OGL icin nT kestirimi
cfg.tgt_pos0    = [40000; 0; 10000];  % hedef baslangic konumu (ft)
cfg.tgt_beta0   = pi;            % hedef basi: fuzeye dogru
cfg.tgt_gamma0  = 0;             % duz ucus
cfg.maneuver_type = 'pullup';    % 'pullup', 'weave_horiz', 'weave_vert'

% --- Arayici (seeker) ---
cfg.skr_tau   = 0.1;            % gimbal zaman sabiti (s)
cfg.skr_fov   = 30 * pi/180;    % FOV yari acisi (rad) = 30 derece
cfg.skr_noise = 1e-3;           % termal gurultu sigma (rad) = 1 mrad

% --- Radome hatasi ---
cfg.radome_enabled = 0;          % 0=kapali, 1=acik
cfg.radome_Rs      = 0.02;       % radome egimi (boyutsuz)

% --- Glint gurultusu ---
cfg.glint_enabled  = 0;          % 0=kapali, 1=acik
cfg.glint_L        = 20;         % hedef boyu (ft)
cfg.glint_tau      = 0.1;        % glint korelasyon suresi (s)

% --- Gudum filtresi ---
cfg.filter_type = 'alphabeta';   % 'alphabeta' veya 'kalman'
cfg.flt_alpha = 0.5;
cfg.flt_beta  = 0.5^2 / (2 - 0.5);  % optimal alpha-beta bagintisi
cfg.filter_Ts = 0.01;           % filtre ornekleme periyodu (s) = 100 Hz

% --- Kalman filtresi (filter_type = 'kalman' oldugunda) ---
cfg.kf_Phi_s  = 4000;           % surec gurultusu spektral yogunlugu

% --- Gudum yasasi ---
cfg.law_type  = 'PN';
cfg.Nprime    = 4;

% --- Baslangic hatalari ---
cfg.HE_az     = -20 / 57.3;     % yonelme hatasi azimut (rad)
cfg.HE_el     = 0;              % yonelme hatasi elevasyon (rad)
cfg.HE_az_sigma = 5 / 57.3;     % MC icin dagilim std (rad)
cfg.HE_el_sigma = 2 / 57.3;
cfg.nT_sigma    = 2 * 32.2;     % MC icin nT dagilim araligi (ft/s^2)

% --- Simulasyon ---
cfg.dt        = 0.01;           % normal zaman adimi (s)
cfg.dt_fine   = 0.0002;         % carpisma anina yakin ince adim (s)
cfg.t_max     = 30;             % maksimum sim suresi (s)
cfg.log_dt    = 0.05;           % veri kayit araligi (s)

%% ========================================================================
%  BOLUM 1: TEK KOSU KARSILASTIRMA - PN vs APN vs OGL
%  ========================================================================
fprintf('--- Bolum 1: PN vs APN vs OGL (3g manevra, HE=-20 derece) ---\n');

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

    % Yorunge (downrange - irtifa)
    figure(1);
    plot(data.msl_pos(1,:), data.msl_pos(3,:), colors{i}, 'LineWidth', 1.5);
    if i == 1
        plot(data.tgt_pos(1,:), data.tgt_pos(3,:), 'g--', 'LineWidth', 1.5);
    end

    % Ivme (gerceklesen = gecikme + doygunluk sonrasi)
    figure(2);
    plot(data.T, data.aactual, colors{i}, 'LineWidth', 1.5);

    % Menzil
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
%  BOLUM 2: SEEKER + FILTRE ETKISI
%  ========================================================================
fprintf('\n--- Bolum 2: Seeker gurultusu + filtre etkisi ---\n');

figure('Name','Noise Effect - Accel'); hold on; grid on;

% Kosu 1: ideal seeker (gurultu yok)
cfg_ideal = cfg;
cfg_ideal.law_type = 'APN';
cfg_ideal.skr_noise = 0;
[miss_ideal, d_ideal] = sim_engine(cfg_ideal);

% Kosu 2: gurultulu seeker + filtre
cfg_noisy = cfg;
cfg_noisy.law_type = 'APN';
cfg_noisy.skr_noise = 1e-3;
[miss_noisy, d_noisy] = sim_engine(cfg_noisy);

% Kosu 3: gurultulu seeker, agresif filtre
cfg_aggr = cfg;
cfg_aggr.law_type = 'APN';
cfg_aggr.skr_noise = 1e-3;
cfg_aggr.flt_alpha = 0.9;
cfg_aggr.flt_beta  = 0.9^2 / (2 - 0.9);
[miss_aggr, d_aggr] = sim_engine(cfg_aggr);

fprintf('  Ideal seeker      | Miss = %.3f ft\n', miss_ideal);
fprintf('  Gurultu + filtre 0.5| Miss = %.3f ft\n', miss_noisy);
fprintf('  Gurultu + filtre 0.9| Miss = %.3f ft\n', miss_aggr);

figure(4);
plot(d_ideal.T, d_ideal.aactual, 'b', 'LineWidth', 1.5);
plot(d_noisy.T, d_noisy.aactual, 'r', 'LineWidth', 1);
plot(d_aggr.T, d_aggr.aactual, 'k', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('Achieved Accel [g]');
title('Seeker Noise Effect on Acceleration');
legend('Ideal','Noise + \alpha=0.5','Noise + \alpha=0.9');

%% ========================================================================
%  BOLUM 3: OTOPILOT GECIKME ETKISI
%  ========================================================================
fprintf('\n--- Bolum 3: Otopilot gecikme etkisi ---\n');

figure('Name','Lag Effect'); hold on; grid on;

taus = [0, 0.1, 0.3, 0.5];
lag_colors = {'b','g','r','k'};

for i = 1:4
    cfg_lag = cfg;
    cfg_lag.law_type = 'APN';
    cfg_lag.skr_noise = 0;  % sadece gecikme etkisini gormek icin gurultuyu kapat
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
%  BOLUM 4: MONTE CARLO ANALIZI
%  ========================================================================
fprintf('\n--- Bolum 4: Monte Carlo (yasa basina 200 kosu) ---\n');

N_mc = 200;

figure('Name','Monte Carlo Results');

for i = 1:3
    cfg_mc = cfg;
    cfg_mc.law_type = laws{i};
    cfg_mc.skr_noise = 1e-3;

    fprintf('\n  %s Monte Carlo kosuyor...\n', laws{i});
    mc = monte_carlo_run(cfg_mc, N_mc);

    fprintf('  %s: Ort=%.2f ft | CEP=%.2f ft | 95%%=%.2f ft | Max=%.2f ft\n', ...
            laws{i}, mc.mean_miss, mc.CEP, mc.miss_95, mc.max_miss);

    % Histogram
    subplot(2,2,i);
    histogram(mc.miss, 30, 'FaceAlpha', 0.7);
    xlabel('Miss Distance [ft]'); ylabel('Count');
    title(sprintf('%s: CEP=%.2f ft', laws{i}, mc.CEP));
    grid on;

    % Ortak grafik icin sakla
    mc_results{i} = mc;
end

% Ortak boxplot
subplot(2,2,4);
mc_all = [mc_results{1}.miss(:), mc_results{2}.miss(:), mc_results{3}.miss(:)];
boxplot(mc_all, laws);
ylabel('Miss Distance [ft]');
title('Miss Distance Comparison');
grid on;

%% ========================================================================
%  BOLUM 5: 3B YORUNGE GORSELLESTIRME
%  ========================================================================
fprintf('\n--- Bolum 5: 3B yorunge (APN) ---\n');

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
%  BOLUM 6: KALMAN vs ALPHA-BETA FILTRE
%  ========================================================================
fprintf('\n--- Bolum 6: Kalman vs Alpha-Beta (APN, 5g manevra) ---\n');

figure('Name','KF vs AB - Accel'); hold on; grid on;
figure('Name','KF vs AB - nT Estimate'); hold on; grid on;

% Alpha-beta + APN (nT_est biliniyor)
cfg_ab = cfg;
cfg_ab.law_type = 'APN';
cfg_ab.filter_type = 'alphabeta';
cfg_ab.nT = 5*32.2;
cfg_ab.nT_est = 5*32.2;
cfg_ab.skr_noise = 1e-3;
[miss_ab, d_ab] = sim_engine(cfg_ab);

% Kalman + APN (nT_est'i filtre kestiriyor)
cfg_kf = cfg;
cfg_kf.law_type = 'APN';
cfg_kf.filter_type = 'kalman';
cfg_kf.nT = 5*32.2;
cfg_kf.nT_est = 0;  % onemsiz, KF kestiriyor
cfg_kf.skr_noise = 1e-3;
cfg_kf.kf_Phi_s = 4000;
[miss_kf, d_kf] = sim_engine(cfg_kf);

fprintf('  Alpha-Beta (nT biliniyor) | Miss = %.3f ft\n', miss_ab);
fprintf('  Kalman (nT kestiriliyor)  | Miss = %.3f ft\n', miss_kf);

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
%  BOLUM 7: RADOME + GLINT ETKISI
%  ========================================================================
fprintf('\n--- Bolum 7: Parazitik etkiler (Radome + Glint) ---\n');

figure('Name','Parasitic Effects - Accel'); hold on; grid on;

% Referans: parazitik etki yok
cfg_clean = cfg;
cfg_clean.law_type = 'APN';
cfg_clean.filter_type = 'alphabeta';
cfg_clean.radome_enabled = 0;
cfg_clean.glint_enabled = 0;
[miss_clean, d_clean] = sim_engine(cfg_clean);

% Sadece radome
cfg_rad = cfg_clean;
cfg_rad.radome_enabled = 1;
cfg_rad.radome_Rs = 0.02;
[miss_rad, d_rad] = sim_engine(cfg_rad);

% Sadece glint
cfg_glt = cfg_clean;
cfg_glt.glint_enabled = 1;
cfg_glt.glint_L = 20;
[miss_glt, d_glt] = sim_engine(cfg_glt);

% Ikisi birden
cfg_both = cfg_clean;
cfg_both.radome_enabled = 1;
cfg_both.radome_Rs = 0.02;
cfg_both.glint_enabled = 1;
cfg_both.glint_L = 20;
[miss_both, d_both] = sim_engine(cfg_both);

fprintf('  Temiz           | Miss = %.3f ft\n', miss_clean);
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
%  OZET
%  ========================================================================
fprintf('\n============================================\n');
fprintf('  SIMULASYON TAMAMLANDI\n');
fprintf('============================================\n');
