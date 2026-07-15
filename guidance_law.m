function [acmd_az, acmd_el] = guidance_law(law_type, Nprime, Vc, ...
                                           lamd_az, lamd_el, tgo, nT)
% Azimut ve elevasyon icin ivme komutu uretir.
% Uc yasa var:
%   PN:   acmd = N' * Vc * lamd
%   APN:  acmd = N' * Vc * lamd + (N'/2) * nT
%   OGL:  acmd = 3 * ZEM / tgo^2,  ZEM = Vc*lamd*tgo^2 + 0.5*nT*tgo^2
%
% nT terimi manevra yonunde (pullup icin sadece elevasyon kanalinda) ekleniyor.

    % tgo cok kuculunce OGL patliyor, alt sinir koydum
    if tgo < 0.01
        tgo = 0.01;
    end

    switch upper(law_type)
        case 'PN'
            acmd_az = Nprime * Vc * lamd_az;
            acmd_el = Nprime * Vc * lamd_el;

        case 'APN'
            % nT ileri-besleme terimi sadece elevasyonda (pullup manevrasi)
            acmd_az = Nprime * Vc * lamd_az;
            acmd_el = Nprime * Vc * lamd_el + (Nprime/2) * nT;

        case 'OGL'
            % Her kanal icin ZEM (sifir cabayla kalan sapma)
            ZEM_az = Vc * lamd_az * tgo^2;
            ZEM_el = Vc * lamd_el * tgo^2 + 0.5 * nT * tgo^2;
            N_ogl  = 3;   % OGL'nin dogal navigasyon orani
            acmd_az = N_ogl * ZEM_az / (tgo^2);
            acmd_el = N_ogl * ZEM_el / (tgo^2);

        otherwise
            error('Bilinmeyen gudum yasasi: %s. PN, APN veya OGL kullan.', law_type);
    end
end
