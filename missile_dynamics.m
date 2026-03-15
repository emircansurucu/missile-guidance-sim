function msl = missile_dynamics(msl, acmd_az, acmd_el, dt)
% MISSILE_DYNAMICS  Apply autopilot lag and acceleration saturation.
%
%   msl = missile_dynamics(msl, acmd_az, acmd_el, dt)
%
%   msl struct fields (dynamics related):
%     a_actual_az   actual achieved azimuth accel (ft/s^2)
%     a_actual_el   actual achieved elevation accel (ft/s^2)
%     tau_auto      autopilot time constant (s)
%     a_max         max acceleration magnitude (ft/s^2)
%
%   Autopilot model: first-order lag
%     da/dt = (a_cmd - a_actual) / tau
%
%   Saturation: |a_total| <= a_max

    % --- Autopilot Lag (first-order for each channel) ---
    a_az_dot = (acmd_az - msl.a_actual_az) / msl.tau_auto;
    a_el_dot = (acmd_el - msl.a_actual_el) / msl.tau_auto;
    
    msl.a_actual_az = msl.a_actual_az + a_az_dot * dt;
    msl.a_actual_el = msl.a_actual_el + a_el_dot * dt;
    
    % --- Saturation (total acceleration magnitude) ---
    a_total = sqrt(msl.a_actual_az^2 + msl.a_actual_el^2);
    
    if a_total > msl.a_max
        scale = msl.a_max / a_total;
        msl.a_actual_az = msl.a_actual_az * scale;
        msl.a_actual_el = msl.a_actual_el * scale;
    end
end
