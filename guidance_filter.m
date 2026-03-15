function flt = guidance_filter(flt, skr, Ts)
% GUIDANCE_FILTER  Alpha-beta filter for LOS rate estimation.
%
%   flt = guidance_filter(flt, skr, Ts)
%
%   flt struct fields:
%     lam_az_est    estimated LOS azimuth (rad)
%     lamd_az_est   estimated LOS azimuth rate (rad/s)
%     lam_el_est    estimated LOS elevation (rad)
%     lamd_el_est   estimated LOS elevation rate (rad/s)
%     alpha         position correction gain (0-1)
%     beta          rate correction gain (0-1)
%     initialized   0 or 1
%
%   skr struct:
%     lam_az_meas   measured LOS azimuth (from seeker)
%     lam_el_meas   measured LOS elevation
%     lock          1 if locked
%
%   Ts: sampling period (s)
%
%   Alpha-Beta Filter Equations:
%     PREDICT:
%       lam_pred = lam_est + lamd_est * Ts
%     UPDATE:
%       residual = lam_meas - lam_pred
%       lam_est  = lam_pred + alpha * residual
%       lamd_est = lamd_est + (beta / Ts) * residual

    if ~skr.lock
        % No measurement available, coast (predict only)
        flt.lam_az_est = flt.lam_az_est + flt.lamd_az_est * Ts;
        flt.lam_el_est = flt.lam_el_est + flt.lamd_el_est * Ts;
        return;
    end
    
    if ~flt.initialized
        % First measurement: initialize estimates
        flt.lam_az_est  = skr.lam_az_meas;
        flt.lam_el_est  = skr.lam_el_meas;
        flt.lamd_az_est = 0;
        flt.lamd_el_est = 0;
        flt.initialized = 1;
        return;
    end
    
    % --- Azimuth Channel ---
    % Predict
    lam_az_pred = flt.lam_az_est + flt.lamd_az_est * Ts;
    % Update
    res_az = skr.lam_az_meas - lam_az_pred;
    % Wrap residual to [-pi, pi]
    res_az = atan2(sin(res_az), cos(res_az));
    flt.lam_az_est  = lam_az_pred + flt.alpha * res_az;
    flt.lamd_az_est = flt.lamd_az_est + (flt.beta / Ts) * res_az;
    
    % --- Elevation Channel ---
    % Predict
    lam_el_pred = flt.lam_el_est + flt.lamd_el_est * Ts;
    % Update
    res_el = skr.lam_el_meas - lam_el_pred;
    res_el = atan2(sin(res_el), cos(res_el));
    flt.lam_el_est  = lam_el_pred + flt.alpha * res_el;
    flt.lamd_el_est = flt.lamd_el_est + (flt.beta / Ts) * res_el;
end
