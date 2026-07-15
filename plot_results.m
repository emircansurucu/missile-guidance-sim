function plot_results(data, run_label)
% Tek angajman icin standart analiz grafikleri.
% 3B ve 2B yorunge, menzil, ivme ve LOS hizi ciziyor.

    if nargin < 2, run_label = ''; end

    % 3B yorunge
    figure('Name',['Trajectory ' run_label]);
    plot3(data.msl_pos(1,:), data.msl_pos(2,:), data.msl_pos(3,:), ...
          'b', 'LineWidth', 1.5); hold on;
    plot3(data.tgt_pos(1,:), data.tgt_pos(2,:), data.tgt_pos(3,:), ...
          'r--', 'LineWidth', 1.5);
    plot3(data.msl_pos(1,1), data.msl_pos(2,1), data.msl_pos(3,1), ...
          'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
    plot3(data.tgt_pos(1,1), data.tgt_pos(2,1), data.tgt_pos(3,1), ...
          'rs', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
    xlabel('Downrange [ft]'); ylabel('Crossrange [ft]'); zlabel('Altitude [ft]');
    title(['3D Trajectory ' run_label]); legend('Missile','Target');
    grid on; view(30, 20);

    % 2B yorunge (downrange - irtifa)
    figure('Name',['Traj 2D ' run_label]);
    plot(data.msl_pos(1,:), data.msl_pos(3,:), 'b', 'LineWidth', 1.5); hold on;
    plot(data.tgt_pos(1,:), data.tgt_pos(3,:), 'r--', 'LineWidth', 1.5);
    xlabel('Downrange [ft]'); ylabel('Altitude [ft]');
    title(['Downrange-Altitude ' run_label]); legend('Missile','Target');
    grid on;

    % Menzil - zaman
    figure('Name',['Range ' run_label]);
    plot(data.T, data.R, 'k', 'LineWidth', 1.5);
    xlabel('Time [s]'); ylabel('Range [ft]');
    title(['Range vs Time ' run_label]); grid on;

    % Ivme - zaman (gerceklesen vs komut)
    figure('Name',['Acceleration ' run_label]);
    plot(data.T, data.aactual, 'r', 'LineWidth', 1.2); hold on;
    plot(data.T, data.acmd, 'b--', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('Acceleration [g]');
    title(['Acceleration ' run_label]);
    legend('Achieved', 'Commanded (capped)'); grid on;

    % LOS hizi - zaman
    figure('Name',['LOS Rate ' run_label]);
    plot(data.T, data.lamd * 180/pi, 'b', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('LOS Rate [deg/s]');
    title(['LOS Rate ' run_label]); grid on;
end
