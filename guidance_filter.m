function flt = guidance_filter(flt, skr, Ts)
% LOS hizi kestirimi icin alpha-beta filtresi (azimut + elevasyon).
% Gurultulu LOS acisi olcumunden temiz bir lamd (LOS rate) cikariyor.
%
% Filtre denklemleri:
%   tahmin:  lam_pred = lam_est + lamd_est * Ts
%   duzeltme: res = lam_meas - lam_pred
%            lam_est  = lam_pred + alpha * res
%            lamd_est = lamd_est + (beta/Ts) * res

    if ~skr.lock
        % Olcum yoksa sadece tahminle ilerle (coast)
        flt.lam_az_est = flt.lam_az_est + flt.lamd_az_est * Ts;
        flt.lam_el_est = flt.lam_el_est + flt.lamd_el_est * Ts;
        return;
    end

    if ~flt.initialized
        % Ilk olcumu dogrudan baslangic degeri olarak al
        flt.lam_az_est  = skr.lam_az_meas;
        flt.lam_el_est  = skr.lam_el_meas;
        flt.lamd_az_est = 0;
        flt.lamd_el_est = 0;
        flt.initialized = 1;
        return;
    end

    % Azimut kanali
    lam_az_pred = flt.lam_az_est + flt.lamd_az_est * Ts;
    res_az = skr.lam_az_meas - lam_az_pred;
    % Artigi [-pi, pi] araligina sar (aci surekliligi)
    res_az = atan2(sin(res_az), cos(res_az));
    flt.lam_az_est  = lam_az_pred + flt.alpha * res_az;
    flt.lamd_az_est = flt.lamd_az_est + (flt.beta / Ts) * res_az;

    % Elevasyon kanali
    lam_el_pred = flt.lam_el_est + flt.lamd_el_est * Ts;
    res_el = skr.lam_el_meas - lam_el_pred;
    res_el = atan2(sin(res_el), cos(res_el));
    flt.lam_el_est  = lam_el_pred + flt.alpha * res_el;
    flt.lamd_el_est = flt.lamd_el_est + (flt.beta / Ts) * res_el;
end
