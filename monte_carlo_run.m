function [results] = monte_carlo_run(cfg_base, N_runs)
% MONTE_CARLO_RUN  Execute N randomized engagement simulations.
%
%   results = monte_carlo_run(cfg_base, N_runs)
%
%   cfg_base:  baseline configuration struct
%   N_runs:    number of Monte Carlo runs
%
%   results struct:
%     miss       [1 x N_runs]  miss distances (ft)
%     mean_miss  scalar
%     max_miss   scalar
%     std_miss   scalar
%     CEP        Circular Error Probable (50th percentile)
%     miss_95    95th percentile miss distance

    results.miss = zeros(1, N_runs);
    
    for i = 1:N_runs
        cfg = cfg_base;
        
        % Randomize heading error (Gaussian)
        cfg.HE_az = cfg_base.HE_az + cfg_base.HE_az_sigma * randn;
        cfg.HE_el = cfg_base.HE_el + cfg_base.HE_el_sigma * randn;
        
        % Randomize target maneuver (Uniform around nominal)
        cfg.nT = cfg_base.nT + cfg_base.nT_sigma * (2*rand - 1);
        
        % For APN/OGL: nT_est tracks true nT (assumes good estimator)
        % For PN: nT_est is irrelevant (not used in PN formula)
        if strcmpi(cfg.law_type, 'APN') || strcmpi(cfg.law_type, 'OGL')
            cfg.nT_est = cfg.nT;  % perfect knowledge
        end
        
        % Randomize autopilot time constant (manufacturing tolerance)
        cfg.tau_auto = cfg_base.tau_auto + 0.05 * (2*rand - 1);
        cfg.tau_auto = max(cfg.tau_auto, 0.05);  % keep positive
        
        % Run simulation
        [miss, ~] = sim_engine(cfg);
        results.miss(i) = miss;
        
        % Progress
        if mod(i, 50) == 0
            fprintf('  MC run %d/%d | miss = %.2f ft\n', i, N_runs, miss);
        end
    end
    
    % Statistics
    results.mean_miss = mean(results.miss);
    results.max_miss  = max(results.miss);
    results.std_miss  = std(results.miss);
    results.CEP       = median(results.miss);          % 50th percentile
    results.miss_95   = prctile(results.miss, 95);     % 95th percentile
end
