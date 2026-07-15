function skr = seeker_model(skr, geo, dt)
% Arayici basligi (seeker) modeli.
% Gercek LOS acisini olcerken uzerine su hata kaynaklarini biniyorum:
%   1. Gimbal gecikmesi (mekanik platform aninda donemiyor)
%   2. FOV limiti (hedef koniden cikarsa kilit kaybi)
%   3. Radome kirilma hatasi (gimbal acisiyla orantili)
%   4. Glint gurultusu (korelasyonlu, menzile bagli)
%   5. Termal gurultu (beyaz Gauss)

    % Gimbal, gercek LOS'u 1. derece gecikmeyle takip ediyor
    gim_az_dot = (geo.lam_az - skr.gim_az) / skr.tau;
    gim_el_dot = (geo.lam_el - skr.gim_el) / skr.tau;

    skr.gim_az = skr.gim_az + gim_az_dot * dt;
    skr.gim_el = skr.gim_el + gim_el_dot * dt;

    % FOV kontrolu: bakis hatasi koni yari acisini asarsa kilit dusuyor
    look_err_az = abs(geo.lam_az - skr.gim_az);
    look_err_el = abs(geo.lam_el - skr.gim_el);
    look_err_total = sqrt(look_err_az^2 + look_err_el^2);

    if look_err_total > skr.fov
        skr.lock = 0;
    else
        skr.lock = 1;
    end

    % Olcum: gercek acinin uzerine hata kaynaklarini ekle
    if skr.lock
        lam_az_true = geo.lam_az;
        lam_el_true = geo.lam_el;

        % 1. Radome hatasi: delta = Rs * (gimbalin boresight'tan sapmasi)
        if skr.radome_enabled
            q_az = skr.gim_az - skr.boresight_az;
            q_el = skr.gim_el - skr.boresight_el;
            radome_err_az = skr.Rs * q_az;
            radome_err_el = skr.Rs * q_el;
        else
            radome_err_az = 0;
            radome_err_el = 0;
        end

        % 2. Glint: 1. derece Markov surec, sigma = hedef boyu / menzil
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

        % 3. Termal gurultu: beyaz Gauss
        thermal_az = skr.noise_sigma * randn;
        thermal_el = skr.noise_sigma * randn;

        % Toplam olcum = gercek + radome + glint + termal
        skr.lam_az_meas = lam_az_true + radome_err_az + skr.glint_state_az + thermal_az;
        skr.lam_el_meas = lam_el_true + radome_err_el + skr.glint_state_el + thermal_el;
    end
end
