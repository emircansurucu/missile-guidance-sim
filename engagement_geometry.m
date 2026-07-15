function geo = engagement_geometry(msl, tgt)
% Fuze ile hedef arasindaki 3B bagil geometriyi hesaplar.
% Menzil, kapanma hizi, LOS acilari ve LOS acisal hizlari buradan cikiyor.
% Butun gudum mantigi bu fonksiyonun urettigi lamd (LOS rate) uzerine kurulu.
%
% geo alanlari: R, Vc, lam_az, lam_el, lamd_az, lamd_el, tgo, dr, dv, omega

    % Bagil konum ve hiz (hedefi fuzeye gore yaziyoruz)
    dr = tgt.pos - msl.pos;
    dv = tgt.vel - msl.vel;

    % Menzil - sifira bolmeyi engellemek icin alt sinir koydum
    R = norm(dr);
    if R < 0.01
        R = 0.01;
    end

    % LOS acilari: azimut yatay duzlemde, elevasyon yatay menzile gore yukselis
    geo.lam_az = atan2(dr(2), dr(1));
    rho_horiz  = sqrt(dr(1)^2 + dr(2)^2);
    geo.lam_el = atan2(dr(3), rho_horiz + 1e-10);

    % Kapanma hizi Vc = -dR/dt = -(dr . dv)/R
    % Yaklasirken pozitif, uzaklasirken negatif oluyor
    geo.Vc = -(dr' * dv) / R;

    % LOS'un acisal hizi: omega = (dr x dv)/R^2
    % Birim LOS vektorunun donme hizini veriyor
    omega = cross(dr, dv) / (R^2);

    % omega'yi iki kanala ayiriyorum cunku fuzenin manevra kanallari ayri
    % azimut hizini yatay duzleme, elevasyon hizini dusey duzleme projekte ediyorum
    if rho_horiz > 0.01
        geo.lamd_az = (dr(1)*dv(2) - dr(2)*dv(1)) / (rho_horiz^2);
    else
        geo.lamd_az = 0;
    end

    % Elevasyon LOS hizi
    geo.lamd_el = (rho_horiz * dv(3) - dr(3) * (dr(1)*dv(1) + dr(2)*dv(2)) / (rho_horiz + 1e-10)) / (R^2);

    % Kalan sure tahmini - mevcut kapanma hiziyla kaba hesap
    if geo.Vc > 1
        geo.tgo = R / geo.Vc;
    else
        geo.tgo = 999;   % kapanmiyorsa buyuk tut
    end

    geo.R  = R;
    geo.dr = dr;
    geo.dv = dv;
    geo.omega = omega;
end
