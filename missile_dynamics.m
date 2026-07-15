function msl = missile_dynamics(msl, acmd_az, acmd_el, dt)
% Otopilot gecikmesi ve ivme doygunlugunu uygular.
% Komut edilen ivme ile gerceklesen ivme arasina 1. derece gecikme koyuyorum,
% sonra toplam ivmeyi a_max ile sinirliyorum.
%
% Gecikme modeli: da/dt = (a_cmd - a_actual) / tau

    % Her kanal icin 1. derece gecikme
    a_az_dot = (acmd_az - msl.a_actual_az) / msl.tau_auto;
    a_el_dot = (acmd_el - msl.a_actual_el) / msl.tau_auto;

    msl.a_actual_az = msl.a_actual_az + a_az_dot * dt;
    msl.a_actual_el = msl.a_actual_el + a_el_dot * dt;

    % Toplam ivme buyuklugunu yapisal g limitinde tut
    a_total = sqrt(msl.a_actual_az^2 + msl.a_actual_el^2);

    if a_total > msl.a_max
        scale = msl.a_max / a_total;
        msl.a_actual_az = msl.a_actual_az * scale;
        msl.a_actual_el = msl.a_actual_el * scale;
    end
end
