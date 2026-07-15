function msl = missile_update(msl, dt)
% Fuzeyi elde edilen ivmeyle bir adim ilerletir.
% Ivme hiza dik uygulaniyor: azimut ivmesi beta'yi, elevasyon ivmesi
% gamma'yi degistiriyor. Hiz buyuklugu sabit kaliyor.
%
% beta_dot  = a_az / (speed * cos(gamma))
% gamma_dot = a_el / speed

    % gamma 90 dereceye yaklasirsa cos(gamma) sifira gidiyor, patlamayi onle
    cos_gamma = cos(msl.gamma);
    if abs(cos_gamma) < 1e-6
        cos_gamma = sign(cos_gamma) * 1e-6;
    end

    beta_dot  = msl.a_actual_az / (msl.speed * cos_gamma);
    gamma_dot = msl.a_actual_el / msl.speed;

    % Acilari guncelle
    msl.beta  = msl.beta  + beta_dot  * dt;
    msl.gamma = msl.gamma + gamma_dot * dt;

    % Sabit hizla hiz vektorunu tekrar kur
    msl.vel(1) = msl.speed * cos(msl.gamma) * cos(msl.beta);
    msl.vel(2) = msl.speed * cos(msl.gamma) * sin(msl.beta);
    msl.vel(3) = msl.speed * sin(msl.gamma);

    % Konumu ilerlet
    msl.pos = msl.pos + msl.vel * dt;
end
