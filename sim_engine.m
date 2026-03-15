function [miss, data] = sim_engine(cfg)
% SIM_ENGINE  Run one complete 3D missile-target engagement.
%
%   [miss, data] = sim_engine(cfg)
%
%   cfg struct: all configuration parameters (see main.m for defaults)
%
%   Returns:
%     miss   miss distance (ft)
%     data   struct with logged time histories

    dt = cfg.dt;
    
    % =====================================================================
    %  INITIALIZE TARGET
    % =====================================================================
    tgt.speed = cfg.VT;
    tgt.nT    = cfg.nT;
    tgt.beta  = cfg.tgt_beta0;
    tgt.gamma = cfg.tgt_gamma0;
    tgt.pos   = cfg.tgt_pos0(:);
    tgt.vel   = [tgt.speed * cos(tgt.gamma) * cos(tgt.beta);
                 tgt.speed * cos(tgt.gamma) * sin(tgt.beta);
                 tgt.speed * sin(tgt.gamma)];
    tgt.maneuver_type = cfg.maneuver_type;
    
    % =====================================================================
    %  INITIALIZE MISSILE
    % =====================================================================
    % Compute initial LOS and lead angle for collision triangle
    dr0 = tgt.pos - cfg.msl_pos0(:);
    lam_az0 = atan2(dr0(2), dr0(1));
    rho0    = sqrt(dr0(1)^2 + dr0(2)^2);
    lam_el0 = atan2(dr0(3), rho0 + 1e-10);
    
    % Lead angle (law of sines, simplified 3D)
    % For 3D, compute lead in azimuth plane
    VT_perp = tgt.speed * sin(tgt.beta - lam_az0 + pi);
    lead_az = asin(max(min(VT_perp / cfg.VM, 0.99), -0.99));
    
    msl.speed = cfg.VM;
    msl.beta  = lam_az0 + lead_az + cfg.HE_az;
    msl.gamma = lam_el0 + cfg.HE_el;
    msl.pos   = cfg.msl_pos0(:);
    msl.vel   = [msl.speed * cos(msl.gamma) * cos(msl.beta);
                 msl.speed * cos(msl.gamma) * sin(msl.beta);
                 msl.speed * sin(msl.gamma)];
    msl.a_actual_az = 0;
    msl.a_actual_el = 0;
    msl.tau_auto    = cfg.tau_auto;
    msl.a_max       = cfg.a_max;
    
    % =====================================================================
    %  INITIALIZE SEEKER
    % =====================================================================
    skr.gim_az      = lam_az0;
    skr.gim_el      = lam_el0;
    skr.tau         = cfg.skr_tau;
    skr.fov         = cfg.skr_fov;
    skr.noise_sigma = cfg.skr_noise;
    skr.lock        = 1;
    skr.lam_az_meas = lam_az0;
    skr.lam_el_meas = lam_el0;
    % Radome error
    skr.radome_enabled = cfg.radome_enabled;
    skr.Rs             = cfg.radome_Rs;
    skr.boresight_az   = msl.beta;   % missile heading = seeker boresight
    skr.boresight_el   = msl.gamma;
    % Glint noise
    skr.glint_enabled  = cfg.glint_enabled;
    skr.glint_L        = cfg.glint_L;
    skr.glint_tau      = cfg.glint_tau;
    skr.glint_state_az = 0;
    skr.glint_state_el = 0;
    
    % =====================================================================
    %  INITIALIZE FILTER (alpha-beta or Kalman, based on cfg.filter_type)
    % =====================================================================
    if strcmpi(cfg.filter_type, 'kalman')
        kf.x = [0; 0; 0];
        kf.P = diag([1000^2, 500^2, (10*32.2)^2]);
        kf.Phi_s = cfg.kf_Phi_s;
        kf.R_meas = cfg.skr_noise^2;
        kf.initialized = 0;
        kf.lamd_est = 0;
        kf.nT_est = 0;
        flt = [];  % not used
    else
        flt.lam_az_est  = lam_az0;
        flt.lamd_az_est = 0;
        flt.lam_el_est  = lam_el0;
        flt.lamd_el_est = 0;
        flt.alpha       = cfg.flt_alpha;
        flt.beta        = cfg.flt_beta;
        flt.initialized = 0;
        kf = [];  % not used
    end
    
    % =====================================================================
    %  PREALLOCATE DATA LOG
    % =====================================================================
    max_steps = ceil(cfg.t_max / dt);
    log_interval = round(cfg.log_dt / dt);
    n_log = ceil(max_steps / log_interval) + 1;
    
    data.T      = zeros(1, n_log);
    data.R      = zeros(1, n_log);
    data.Vc     = zeros(1, n_log);
    data.acmd   = zeros(1, n_log);  % total acmd magnitude
    data.aactual= zeros(1, n_log);  % total achieved accel
    data.lamd   = zeros(1, n_log);  % total LOS rate
    data.nT_est = zeros(1, n_log);  % estimated target accel
    data.msl_pos= zeros(3, n_log);
    data.tgt_pos= zeros(3, n_log);
    data.lock   = zeros(1, n_log);
    
    % =====================================================================
    %  SIMULATION LOOP
    % =====================================================================
    T = 0;
    step = 0;
    log_idx = 0;
    R_prev = 1e12;
    sample_counter = 0;
    filter_Ts = cfg.filter_Ts;
    
    while T < cfg.t_max
        step = step + 1;
        
        % Adaptive time step (refine near intercept)
        geo_check = engagement_geometry(msl, tgt);
        if geo_check.R < 1000
            dt = cfg.dt_fine;
        else
            dt = cfg.dt;
        end
        
        % --- 1. Target Update ---
        tgt = target_update(tgt, dt);
        
        % --- 2. Engagement Geometry ---
        geo = engagement_geometry(msl, tgt);
        
        % --- 3. Termination Check ---
        if geo.R > R_prev && step > 10
            break;
        end
        R_prev = geo.R;
        
        if geo.Vc < -100   % diverging rapidly
            break;
        end
        
        % --- 4. Seeker Model ---
        skr.boresight_az = msl.beta;   % update boresight to current heading
        skr.boresight_el = msl.gamma;
        skr = seeker_model(skr, geo, dt);
        
        % --- 5. Guidance Filter (at sample rate) ---
        sample_counter = sample_counter + dt;
        if sample_counter >= filter_Ts - 1e-8
            if strcmpi(cfg.filter_type, 'kalman')
                % Kalman filter: use elevation channel measurement
                % Feed achieved acceleration as known input
                a_achieved_total = sqrt(msl.a_actual_az^2 + msl.a_actual_el^2);
                kf = kalman_guidance_filter(kf, skr.lam_el_meas, geo.R, ...
                                            a_achieved_total, filter_Ts);
                % Also run a simple filter on azimuth channel
                % (Kalman is 2D linearized, use alpha-beta for az)
                if isempty(flt)
                    flt.lam_az_est = skr.lam_az_meas;
                    flt.lamd_az_est = 0;
                    flt.alpha = cfg.flt_alpha;
                    flt.beta = cfg.flt_beta;
                    flt.lam_el_est = 0; flt.lamd_el_est = 0;
                    flt.initialized = 1;
                end
                % Simple az filter
                lam_az_pred = flt.lam_az_est + flt.lamd_az_est * filter_Ts;
                res_az = atan2(sin(skr.lam_az_meas - lam_az_pred), cos(skr.lam_az_meas - lam_az_pred));
                flt.lam_az_est = lam_az_pred + flt.alpha * res_az;
                flt.lamd_az_est = flt.lamd_az_est + (flt.beta / filter_Ts) * res_az;
            else
                flt = guidance_filter(flt, skr, filter_Ts);
            end
            sample_counter = 0;
        end
        
        % --- 6. Guidance Law ---
        if skr.lock
            if strcmpi(cfg.filter_type, 'kalman')
                lamd_az_use = flt.lamd_az_est;
                lamd_el_use = kf.lamd_est;
                nT_use = kf.nT_est;
            else
                lamd_az_use = flt.lamd_az_est;
                lamd_el_use = flt.lamd_el_est;
                nT_use = cfg.nT_est;
            end
            [acmd_az, acmd_el] = guidance_law(cfg.law_type, cfg.Nprime, ...
                                               geo.Vc, ...
                                               lamd_az_use, ...
                                               lamd_el_use, ...
                                               geo.tgo, nT_use);
        else
            acmd_az = 0;
            acmd_el = 0;
        end
        
        % Cap commanded accel for logging (pre-dynamics view)
        acmd_mag = sqrt(acmd_az^2 + acmd_el^2);
        if acmd_mag > msl.a_max
            acmd_az_log = acmd_az * msl.a_max / acmd_mag;
            acmd_el_log = acmd_el * msl.a_max / acmd_mag;
        else
            acmd_az_log = acmd_az;
            acmd_el_log = acmd_el;
        end
        
        % --- 7. Missile Dynamics (lag + saturation) ---
        msl = missile_dynamics(msl, acmd_az, acmd_el, dt);
        
        % --- 8. Missile Kinematics ---
        msl = missile_update(msl, dt);
        
        % --- 9. Log Data ---
        T = T + dt;
        if mod(step, log_interval) == 0
            log_idx = log_idx + 1;
            if log_idx <= n_log
                data.T(log_idx)        = T;
                data.R(log_idx)        = geo.R;
                data.Vc(log_idx)       = geo.Vc;
                data.acmd(log_idx)     = sqrt(acmd_az_log^2 + acmd_el_log^2) / 32.2;
                data.aactual(log_idx)  = sqrt(msl.a_actual_az^2 + msl.a_actual_el^2) / 32.2;
                if strcmpi(cfg.filter_type, 'kalman')
                    data.lamd(log_idx)   = abs(kf.lamd_est);
                    data.nT_est(log_idx) = kf.nT_est / 32.2;  % in g
                else
                    data.lamd(log_idx)   = sqrt(flt.lamd_az_est^2 + flt.lamd_el_est^2);
                    data.nT_est(log_idx) = cfg.nT_est / 32.2;
                end
                data.msl_pos(:,log_idx)= msl.pos;
                data.tgt_pos(:,log_idx)= tgt.pos;
                data.lock(log_idx)     = skr.lock;
            end
        end
    end
    
    % Trim unused log entries
    if log_idx > 0 && log_idx < n_log
        fields = fieldnames(data);
        for f = 1:length(fields)
            sz = size(data.(fields{f}));
            if sz(2) == n_log
                if sz(1) == 1
                    data.(fields{f}) = data.(fields{f})(1:log_idx);
                else
                    data.(fields{f}) = data.(fields{f})(:, 1:log_idx);
                end
            end
        end
    end
    
    % Miss distance
    miss = geo.R;
end
