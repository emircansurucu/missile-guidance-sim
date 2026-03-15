function geo = engagement_geometry(msl, tgt)
% ENGAGEMENT_GEOMETRY  Compute 3D relative quantities.
%
%   geo = engagement_geometry(msl, tgt)
%
%   Inputs:
%     msl.pos [3x1], msl.vel [3x1]  - missile state
%     tgt.pos [3x1], tgt.vel [3x1]  - target state
%
%   Outputs (geo struct):
%     R        range (ft)
%     Vc       closing velocity (ft/s)
%     lam_az   LOS azimuth angle (rad)
%     lam_el   LOS elevation angle (rad)
%     lamd_az  LOS azimuth rate (rad/s)
%     lamd_el  LOS elevation rate (rad/s)
%     tgo      time-to-go estimate (s)
%     dr       [3x1] relative position (target - missile)
%     dv       [3x1] relative velocity

    % Relative position and velocity
    dr = tgt.pos - msl.pos;     % [3x1] target relative to missile
    dv = tgt.vel - msl.vel;     % [3x1] relative velocity
    
    % Range
    R = norm(dr);
    if R < 0.01   % avoid division by zero
        R = 0.01;
    end
    
    % LOS angles
    %   lam_az  = atan2(dy, dx)          azimuth in horizontal plane
    %   lam_el  = atan2(dz, sqrt(dx^2+dy^2))  elevation
    geo.lam_az = atan2(dr(2), dr(1));
    rho_horiz  = sqrt(dr(1)^2 + dr(2)^2);
    geo.lam_el = atan2(dr(3), rho_horiz + 1e-10);
    
    % Closing velocity: Vc = -dR/dt = -(dr . dv) / R
    geo.Vc = -(dr' * dv) / R;
    
    % LOS rates using vector cross product approach
    %   omega_LOS = (dr x dv) / R^2
    %   This gives angular velocity vector of LOS
    omega = cross(dr, dv) / (R^2);
    
    % Decompose into azimuth and elevation rates
    %   omega(3) = LOS azimuth rate   (rotation about z-axis)
    %   Combined omega(1),omega(2) = elevation rate
    % More precise decomposition:
    %   lamd_az = (dr(1)*dv(2) - dr(2)*dv(1)) / rho_horiz^2
    %   lamd_el = (rho_horiz*dv(3) - dr(3)*(dr(1)*dv(1)+dr(2)*dv(2))/rho_horiz) / R^2
    
    if rho_horiz > 0.01
        geo.lamd_az = (dr(1)*dv(2) - dr(2)*dv(1)) / (rho_horiz^2);
    else
        geo.lamd_az = 0;
    end
    
    % Elevation rate
    geo.lamd_el = (rho_horiz * dv(3) - dr(3) * (dr(1)*dv(1) + dr(2)*dv(2)) / (rho_horiz + 1e-10)) / (R^2);
    
    % Time-to-go estimate
    if geo.Vc > 1
        geo.tgo = R / geo.Vc;
    else
        geo.tgo = 999;  % not closing, set large
    end
    
    % Store extras
    geo.R  = R;
    geo.dr = dr;
    geo.dv = dv;
    geo.omega = omega;
end
