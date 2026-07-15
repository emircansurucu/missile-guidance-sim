function tgt = target_update(tgt, dt)
% Hedefi bir zaman adimi ilerletir.
% Hedef sabit hizla ucuyor, nT manevra ivmesi sadece ucus acilarini
% (beta = azimut, gamma = elevasyon) degistiriyor. Hiz buyuklugu sabit.
%
% pos [3x1] konum, vel [3x1] hiz, speed skaler hiz, nT manevra ivmesi

    % nT hiza dik uygulaniyor, manevra tipine gore acilardan hangisini
    % dondurdugunu seciyorum
    if isfield(tgt,'maneuver_type')
        switch tgt.maneuver_type
            case 'pullup'
                gamma_dot = tgt.nT / tgt.speed;    % dikey cekis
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

    % Ucus acilarini guncelle
    tgt.gamma = tgt.gamma + gamma_dot * dt;
    tgt.beta  = tgt.beta  + beta_dot  * dt;

    % Acilardan hiz bilesenleri (x downrange, y crossrange, z irtifa)
    tgt.vel(1) = tgt.speed * cos(tgt.gamma) * cos(tgt.beta);
    tgt.vel(2) = tgt.speed * cos(tgt.gamma) * sin(tgt.beta);
    tgt.vel(3) = tgt.speed * sin(tgt.gamma);

    % Konumu ilerlet
    tgt.pos = tgt.pos + tgt.vel * dt;
end
