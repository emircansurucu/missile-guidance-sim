function msl = missile_update(msl, dt)
% MISSILE_UPDATE  Propagate missile state using achieved acceleration.
%
%   msl = missile_update(msl, dt)
%
%   msl struct fields:
%     pos    [3x1]  position (ft)
%     vel    [3x1]  velocity (ft/s)
%     speed  scalar velocity magnitude (ft/s) - constant
%     beta   azimuth flight-path angle (rad)
%     gamma  elevation flight-path angle (rad)
%     a_actual_az  achieved azimuth accel (ft/s^2)
%     a_actual_el  achieved elevation accel (ft/s^2)
%
%   Acceleration is perpendicular to velocity vector.
%   a_actual_az changes beta (heading in horizontal plane).
%   a_actual_el changes gamma (heading in vertical plane).
%
%   beta_dot  = a_az / (speed * cos(gamma))
%   gamma_dot = a_el / speed

    % Flight-path angle rates from lateral acceleration
    cos_gamma = cos(msl.gamma);
    if abs(cos_gamma) < 1e-6
        cos_gamma = sign(cos_gamma) * 1e-6;
    end
    
    beta_dot  = msl.a_actual_az / (msl.speed * cos_gamma);
    gamma_dot = msl.a_actual_el / msl.speed;
    
    % Update angles
    msl.beta  = msl.beta  + beta_dot  * dt;
    msl.gamma = msl.gamma + gamma_dot * dt;
    
    % Velocity from angles (constant speed)
    msl.vel(1) = msl.speed * cos(msl.gamma) * cos(msl.beta);
    msl.vel(2) = msl.speed * cos(msl.gamma) * sin(msl.beta);
    msl.vel(3) = msl.speed * sin(msl.gamma);
    
    % Update position
    msl.pos = msl.pos + msl.vel * dt;
end
