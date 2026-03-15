function kf = kalman_guidance_filter(kf, z_lambda, R_TM, nc_achieved, Ts)
% KALMAN_GUIDANCE_FILTER  3-state Kalman filter for guidance loop.
%
%   kf = kalman_guidance_filter(kf, z_lambda, R_TM, nc_achieved, Ts)
%
%   3-State model: x = [y; ydot; nT]
%     y     = relative position perpendicular to LOS (ft)
%     ydot  = relative velocity perpendicular to LOS (ft/s)
%     nT    = target maneuver acceleration (ft/s^2)
%
%   System dynamics (continuous):
%     ydot  = ydot
%     yddot = nT - nc
%     nT_dot = 0 + process noise
%
%   Measurement: z = y / R_TM + noise  (LOS angle)
%
%   Inputs:
%     kf            filter state struct
%     z_lambda      measured LOS angle (rad) from seeker
%     R_TM          current range (ft)
%     nc_achieved   achieved missile acceleration (ft/s^2), known input
%     Ts            sampling period (s)
%
%   kf struct fields:
%     x         [3x1] state estimate [y; ydot; nT]
%     P         [3x3] error covariance
%     Phi_s     scalar, process noise spectral density (ft/s^2)^2 / Hz
%     R_meas    scalar, measurement noise variance (rad^2)
%     initialized  0 or 1
%
%   Outputs (updated in kf struct):
%     x, P              updated estimates
%     lamd_est          estimated LOS rate (rad/s)
%     nT_est            estimated target accel (ft/s^2)

    % Guard against zero range
    if R_TM < 1
        R_TM = 1;
    end

    % --- First measurement: initialize ---
    if ~kf.initialized
        kf.x = [z_lambda * R_TM; 0; 0];  % y from measurement, ydot=0, nT=0
        kf.P = diag([1000^2, 500^2, (10*32.2)^2]);  % large initial uncertainty
        kf.initialized = 1;
        kf.lamd_est = 0;
        kf.nT_est = 0;
        return;
    end

    % --- System matrices ---
    % State transition (discrete, first-order approximation)
    %   F = [1  Ts  Ts^2/2]
    %       [0  1   Ts    ]
    %       [0  0   1     ]
    F = [1, Ts, Ts^2/2;
         0, 1,  Ts;
         0, 0,  1];

    % Control input: nc affects ydot (second state)
    %   yddot = nT - nc  =>  control input = -nc on second state
    B = [0; -Ts; 0];

    % Measurement matrix: z = y / R_TM
    H = [1/R_TM, 0, 0];

    % --- Process noise covariance Q ---
    % Derived from continuous white noise on nT_dot
    % Q = Phi_s * [Ts^5/20  Ts^4/8  Ts^3/6]
    %             [Ts^4/8   Ts^3/3  Ts^2/2]
    %             [Ts^3/6   Ts^2/2  Ts    ]
    ps = kf.Phi_s;
    Q = ps * [Ts^5/20, Ts^4/8, Ts^3/6;
              Ts^4/8,  Ts^3/3, Ts^2/2;
              Ts^3/6,  Ts^2/2, Ts];

    % Measurement noise
    R = kf.R_meas;

    % =====================================================================
    %  PREDICT
    % =====================================================================
    x_pred = F * kf.x + B * nc_achieved;
    P_pred = F * kf.P * F' + Q;

    % =====================================================================
    %  UPDATE
    % =====================================================================
    % Innovation (residual)
    z_pred = H * x_pred;
    innov = z_lambda - z_pred;

    % Innovation covariance
    S = H * P_pred * H' + R;

    % Kalman gain
    K = P_pred * H' / S;

    % State update
    kf.x = x_pred + K * innov;
    kf.P = (eye(3) - K * H) * P_pred;

    % Ensure P stays symmetric (numerical stability)
    kf.P = 0.5 * (kf.P + kf.P');

    % =====================================================================
    %  EXTRACT ESTIMATES
    % =====================================================================
    % LOS rate estimate: lamd = ydot / R_TM
    kf.lamd_est = kf.x(2) / R_TM;

    % Target acceleration estimate
    kf.nT_est = kf.x(3);
end
