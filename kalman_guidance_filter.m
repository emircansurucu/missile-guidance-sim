function kf = kalman_guidance_filter(kf, z_lambda, R_TM, nc_achieved, Ts)
% Gudum dongusu icin 3 durumlu Kalman filtresi.
% Alpha-beta'dan farki, hedef ivmesini (nT) de bir durum olarak kestirmesi;
% boylece APN icin nT'yi disaridan vermeye gerek kalmiyor.
%
% Durum: x = [y; ydot; nT]
%   y     = LOS'a dik bagil konum (ft)
%   ydot  = LOS'a dik bagil hiz (ft/s)
%   nT    = hedef manevra ivmesi (ft/s^2)
%
% Dinamik:  ydot = ydot,  yddot = nT - nc,  nT_dot = 0 + surec gurultusu
% Olcum:    z = y / R_TM + gurultu (LOS acisi)

    % Menzil sifira gitmesin
    if R_TM < 1
        R_TM = 1;
    end

    % Ilk olcumde filtreyi baslat
    if ~kf.initialized
        kf.x = [z_lambda * R_TM; 0; 0];   % y olcumden, ydot ve nT sifir
        kf.P = diag([1000^2, 500^2, (10*32.2)^2]);   % baslangicta genis belirsizlik
        kf.initialized = 1;
        kf.lamd_est = 0;
        kf.nT_est = 0;
        return;
    end

    % Durum gecis matrisi (ayrik, birinci derece yaklasim)
    F = [1, Ts, Ts^2/2;
         0, 1,  Ts;
         0, 0,  1];

    % Kontrol girisi: nc, ikinci duruma (ydot) etki ediyor -> yddot = nT - nc
    B = [0; -Ts; 0];

    % Olcum matrisi: z = y / R_TM
    H = [1/R_TM, 0, 0];

    % Surec gurultu kovaryansi Q (nT_dot uzerindeki surekli beyaz gurultuden)
    ps = kf.Phi_s;
    Q = ps * [Ts^5/20, Ts^4/8, Ts^3/6;
              Ts^4/8,  Ts^3/3, Ts^2/2;
              Ts^3/6,  Ts^2/2, Ts];

    % Olcum gurultusu
    R = kf.R_meas;

    % Tahmin adimi
    x_pred = F * kf.x + B * nc_achieved;
    P_pred = F * kf.P * F' + Q;

    % Duzeltme adimi
    z_pred = H * x_pred;
    innov = z_lambda - z_pred;          % yenilik (residual)

    S = H * P_pred * H' + R;            % yenilik kovaryansi
    K = P_pred * H' / S;               % Kalman kazanci

    kf.x = x_pred + K * innov;
    kf.P = (eye(3) - K * H) * P_pred;

    % P'yi simetrik tut (sayisal kararlilik)
    kf.P = 0.5 * (kf.P + kf.P');

    % Kestirimleri disari ver
    kf.lamd_est = kf.x(2) / R_TM;      % LOS hizi = ydot / R
    kf.nT_est = kf.x(3);               % hedef ivme kestirimi
end
