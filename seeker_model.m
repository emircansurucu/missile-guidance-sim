function skr = seeker_model(skr, geo, dt)
% SEEKER_MODEL  Simulate seeker with gimbal dynamics, FOV, noise,
%               radome error, and glint noise.
%
%   skr = seeker_model(skr, geo, dt)
%
%   Error sources modeled:
%     1. Gimbal dynamics (first-order lag)
%     2. FOV limit (lock loss if target outside cone)
%     3. Radome refraction error (proportional to gimbal angle)
%     4. Glint noise (correlated, range-dependent)
%     5. Thermal noise (white Gaussian)

    % --- Gimbal Dynamics (first-order lag tracking true LOS) ---
    gim_az_dot = (geo.lam_az - skr.gim_az) / skr.tau;
    gim_el_dot = (geo.lam_el - skr.gim_el) / skr.tau;
    
    skr.gim_az = skr.gim_az + gim_az_dot * dt;
    skr.gim_el = skr.gim_el + gim_el_dot * dt;
    
    % --- FOV Check ---
    look_err_az = abs(geo.lam_az - skr.gim_az);
    look_err_el = abs(geo.lam_el - skr.gim_el);
    look_err_total = sqrt(look_err_az^2 + look_err_el^2);
    
    if look_err_total > skr.fov
        skr.lock = 0;
    else
        skr.lock = 1;
    end
    
    % --- Measurement with all error sources ---
    if skr.lock
        lam_az_true = geo.lam_az;
        lam_el_true = geo.lam_el;
        
        % 1. Radome error: delta = Rs * gimbal_offset_from_boresight
        if skr.radome_enabled
            q_az = skr.gim_az - skr.boresight_az;
            q_el = skr.gim_el - skr.boresight_el;
            radome_err_az = skr.Rs * q_az;
            radome_err_el = skr.Rs * q_el;
        else
            radome_err_az = 0;
            radome_err_el = 0;
        end
        
        % 2. Glint noise: first-order Markov, sigma = L_target / R
        if skr.glint_enabled && geo.R > 1
            sigma_glint = skr.glint_L / geo.R;
            alpha_g = exp(-dt / skr.glint_tau);
            w_drive = sigma_glint * sqrt(1 - alpha_g^2);
            skr.glint_state_az = alpha_g * skr.glint_state_az + w_drive * randn;
            skr.glint_state_el = alpha_g * skr.glint_state_el + w_drive * randn;
        else
            skr.glint_state_az = 0;
            skr.glint_state_el = 0;
        end
        
        % 3. Thermal noise: white Gaussian
        thermal_az = skr.noise_sigma * randn;
        thermal_el = skr.noise_sigma * randn;
        
        % Total measurement = true + radome + glint + thermal
        skr.lam_az_meas = lam_az_true + radome_err_az + skr.glint_state_az + thermal_az;
        skr.lam_el_meas = lam_el_true + radome_err_el + skr.glint_state_el + thermal_el;
    end
end
