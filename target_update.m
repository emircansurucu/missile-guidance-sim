function tgt = target_update(tgt, dt)
% TARGET_UPDATE  Propagate target state by one time step.
%
%   tgt = target_update(tgt, dt)
%
%   tgt struct fields:
%     pos   [3x1] position  (ft)      [x; y; z]  (x=downrange, y=crossrange, z=altitude)
%     vel   [3x1] velocity  (ft/s)
%     speed scalar           (ft/s)    constant
%     nT    scalar           (ft/s^2)  maneuver accel magnitude
%     beta  scalar           (rad)     flight-path azimuth angle
%     gamma scalar           (rad)     flight-path elevation angle
%     maneuver_dir  [3x1]             unit vector of maneuver (LOS-perp)
%
%   Target flies at constant speed. Maneuver acceleration nT changes
%   the flight-path angles beta (azimuth) and gamma (elevation).
%   For simplicity we apply nT as a constant pull-up (z-direction)
%   unless maneuver_dir is specified.

    % Flight-path angle rates from maneuver
    % nT applied perpendicular to velocity vector
    % beta_dot  = (nT * sin(maneuver_plane)) / (speed * cos(gamma))
    % gamma_dot = (nT * cos(maneuver_plane)) / speed
    %
    % Default: pure pull-up maneuver (gamma changes, beta stays)
    
    if isfield(tgt,'maneuver_type')
        switch tgt.maneuver_type
            case 'pullup'
                gamma_dot = tgt.nT / tgt.speed;
                beta_dot  = 0;
            case 'weave_horiz'
                gamma_dot = 0;
                beta_dot  = tgt.nT / (tgt.speed * cos(tgt.gamma) + 1e-10);
            case 'weave_vert'
                gamma_dot = tgt.nT / tgt.speed;
                beta_dot  = 0;
            otherwise
                gamma_dot = tgt.nT / tgt.speed;
                beta_dot  = 0;
        end
    else
        gamma_dot = tgt.nT / tgt.speed;
        beta_dot  = 0;
    end
    
    % Update flight-path angles
    tgt.gamma = tgt.gamma + gamma_dot * dt;
    tgt.beta  = tgt.beta  + beta_dot  * dt;
    
    % Velocity components from angles
    tgt.vel(1) = tgt.speed * cos(tgt.gamma) * cos(tgt.beta);   % x (downrange)
    tgt.vel(2) = tgt.speed * cos(tgt.gamma) * sin(tgt.beta);   % y (crossrange)
    tgt.vel(3) = tgt.speed * sin(tgt.gamma);                   % z (altitude)
    
    % Update position
    tgt.pos = tgt.pos + tgt.vel * dt;
end
