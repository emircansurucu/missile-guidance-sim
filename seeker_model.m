function skr = seeker_model(skr, geo, dt)
% SEEKER_MODEL  Simulate seeker with gimbal dynamics, FOV, and noise.
%
%   skr = seeker_model(skr, geo, dt)
%
%   skr struct fields:
%     gim_az, gim_el     current gimbal angles (rad)
%     tau                 gimbal time constant (s)
%     fov                 half-angle FOV limit (rad)
%     noise_sigma         LOS angle noise std dev (rad)
%     lock               1 = locked, 0 = lost
%     lam_az_meas         measured LOS azimuth (rad)
%     lam_el_meas         measured LOS elevation (rad)
%
%   geo struct (from engagement_geometry):
%     lam_az, lam_el     true LOS angles (rad)

    % --- Gimbal Dynamics (first-order lag tracking true LOS) ---
    gim_az_dot = (geo.lam_az - skr.gim_az) / skr.tau;
    gim_el_dot = (geo.lam_el - skr.gim_el) / skr.tau;
    
    skr.gim_az = skr.gim_az + gim_az_dot * dt;
    skr.gim_el = skr.gim_el + gim_el_dot * dt;
    
    % --- FOV Check ---
    % Look angle = difference between true LOS and missile boresight
    % For simplicity, use gimbal angle error as proxy
    look_err_az = abs(geo.lam_az - skr.gim_az);
    look_err_el = abs(geo.lam_el - skr.gim_el);
    look_err_total = sqrt(look_err_az^2 + look_err_el^2);
    
    if look_err_total > skr.fov
        skr.lock = 0;  % target outside FOV, lock lost
    else
        skr.lock = 1;
    end
    
    % --- Measurement with Noise ---
    if skr.lock
        skr.lam_az_meas = geo.lam_az + skr.noise_sigma * randn;
        skr.lam_el_meas = geo.lam_el + skr.noise_sigma * randn;
    else
        % Hold last measurement when lock is lost
        % (lam_az_meas and lam_el_meas keep previous values)
    end
end
