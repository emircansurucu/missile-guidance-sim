function [acmd_az, acmd_el] = guidance_law(law_type, Nprime, Vc, ...
                                           lamd_az, lamd_el, tgo, nT)
% GUIDANCE_LAW  Compute acceleration commands for azimuth and elevation.
%
%   [acmd_az, acmd_el] = guidance_law(law_type, Nprime, Vc, ...
%                                      lamd_az, lamd_el, tgo, nT)
%
%   Inputs:
%     law_type   'PN', 'APN', or 'OGL'
%     Nprime     effective navigation ratio
%     Vc         closing velocity (ft/s)
%     lamd_az    estimated LOS azimuth rate (rad/s)
%     lamd_el    estimated LOS elevation rate (rad/s)
%     tgo        time-to-go (s)
%     nT         estimated target maneuver accel (ft/s^2)
%
%   Outputs:
%     acmd_az    azimuth acceleration command (ft/s^2)
%     acmd_el    elevation acceleration command (ft/s^2)
%
%   Formulas:
%     PN:   acmd = N' * Vc * lamd
%     APN:  acmd = N' * Vc * lamd + (N'/2) * nT
%     OGL:  acmd = 3 * ZEM / tgo^2
%           where ZEM = Vc * lamd * tgo^2 + 0.5 * nT * tgo^2

    % Protect against tgo too small
    if tgo < 0.01
        tgo = 0.01;
    end

    switch upper(law_type)
        case 'PN'
            acmd_az = Nprime * Vc * lamd_az;
            acmd_el = Nprime * Vc * lamd_el;
            
        case 'APN'
            % nT augmentation only in elevation (pull-up maneuver)
            acmd_az = Nprime * Vc * lamd_az;
            acmd_el = Nprime * Vc * lamd_el + (Nprime/2) * nT;
            
        case 'OGL'
            % ZEM for each channel (nT only in elevation for pull-up)
            ZEM_az = Vc * lamd_az * tgo^2;
            ZEM_el = Vc * lamd_el * tgo^2 + 0.5 * nT * tgo^2;
            N_ogl  = 3;  % Optimal N'
            acmd_az = N_ogl * ZEM_az / (tgo^2);
            acmd_el = N_ogl * ZEM_el / (tgo^2);
            
        otherwise
            error('Unknown guidance law: %s. Use PN, APN, or OGL.', law_type);
    end
end
