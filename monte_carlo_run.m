function [results] = monte_carlo_run(cfg_base, N_runs)
% N adet rastgele angajman kosturur, istatistikleri toplar.
% Her kosuda baslangic hatalarini ve hedef manevrasini rastgeleleyip
% miss dagilimini, CEP ve yuzdelik degerleri cikariyorum.

    results.miss = zeros(1, N_runs);

    for i = 1:N_runs
        cfg = cfg_base;

        % Yonelme hatasini rastgelele (Gauss)
        cfg.HE_az = cfg_base.HE_az + cfg_base.HE_az_sigma * randn;
        cfg.HE_el = cfg_base.HE_el + cfg_base.HE_el_sigma * randn;

        % Hedef manevrasini rastgelele (nominal etrafinda duzgun dagilim)
        cfg.nT = cfg_base.nT + cfg_base.nT_sigma * (2*rand - 1);

        % APN/OGL icin nT_est gercek degeri takip ediyor (iyi kestirici varsayimi)
        % PN'de nT kullanilmiyor, onemsiz
        if strcmpi(cfg.law_type, 'APN') || strcmpi(cfg.law_type, 'OGL')
            cfg.nT_est = cfg.nT;
        end

        % Otopilot zaman sabitini rastgelele (uretim toleransi)
        cfg.tau_auto = cfg_base.tau_auto + 0.05 * (2*rand - 1);
        cfg.tau_auto = max(cfg.tau_auto, 0.05);   % pozitif kalsin

        [miss, ~] = sim_engine(cfg);
        results.miss(i) = miss;

        if mod(i, 50) == 0
            fprintf('  MC kosu %d/%d | miss = %.2f ft\n', i, N_runs, miss);
        end
    end

    % Istatistikler
    results.mean_miss = mean(results.miss);
    results.max_miss  = max(results.miss);
    results.std_miss  = std(results.miss);
    results.CEP       = median(results.miss);        % 50. yuzdelik
    results.miss_95   = prctile(results.miss, 95);   % 95. yuzdelik
end
