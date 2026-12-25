clear; clc; close all;
fprintf('Preparing plots...\n\n');

%% 1. FILE PATHS
% Data folder: data/closed_loop in this repository
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'closed_loop');
file_P   = fullfile(data_dir, 'P.txt');
file_PI  = fullfile(data_dir, 'PI.txt');
file_PID = fullfile(data_dir, 'PID.txt');

t_max = 6.0; % Show the first 6 seconds

%% 2. MODEL PARAMETERS
% Ideal Q7 model: G(s) = 4.13055 / (0.05960*s^2 + s)
model_q7.K   = 4.13055;
model_q7.tau = 0.05960;
model_q7.dz  = 0.0;
model_q7.db  = 0.0;

% Updated model + deadzone (static friction, PWM=39)
model_upd.K   = 5.216;
model_upd.tau = 0.0912;
model_upd.dz  = 39.0;
model_upd.db  = 0.5;

%% 3. READ THE LOGS AND PLOT EACH TEST (P, PI, PID)
dP   = analyze_and_plot(file_P,   'P',   12.0, 0.0, 0.0, t_max, model_q7, model_upd);
dPI  = analyze_and_plot(file_PI,  'PI',  12.0, 4.0, 0.0, t_max, model_q7, model_upd);
dPID = analyze_and_plot(file_PID, 'PID', 16.0, 4.0, 0.8, t_max, model_q7, model_upd);

%% 4. COMBINED COMPARISON PLOT (P vs PI vs PID)
if ~isempty(dP) && ~isempty(dPI) && ~isempty(dPID)
    figure('Name', 'P - PI - PID comparison', 'Color', 'w', 'Position', [150 60 950 720]);

    % Panel 1: angle
    subplot(3,1,1);
    plot(dP.t,   dP.y,   'r--', 'LineWidth', 1.8); hold on;
    plot(dPI.t,  dPI.y,  'g-.', 'LineWidth', 1.8);
    plot(dPID.t, dPID.y, 'b-',  'LineWidth', 2.0);
    yline(25.0, 'k:', 'LineWidth', 1.3);
    grid on;
    ylabel('\theta_{out} (deg)');
    title('Real system: P -> PI -> PID tuning comparison (Ref = 25.0°)');
    legend('P (Kp=12)', 'PI (Kp=12, Ki=4)', 'PID (Kp=16, Ki=4, Kd=0.8)', 'Reference (25°)', ...
           'Location', 'southeast');

    % Panel 2: error
    subplot(3,1,2);
    plot(dP.t,   dP.e,   'r--', 'LineWidth', 1.6); hold on;
    plot(dPI.t,  dPI.e,  'g-.', 'LineWidth', 1.6);
    plot(dPID.t, dPID.e, 'b-',  'LineWidth', 1.8);
    yline(0, 'k:', 'LineWidth', 1.0);
    grid on;
    ylabel('Error e(t) (deg)');

    % Panel 3: PWM
    subplot(3,1,3);
    plot(dP.t,   dP.u,   'r--', 'LineWidth', 1.5); hold on;
    plot(dPI.t,  dPI.u,  'g-.', 'LineWidth', 1.5);
    plot(dPID.t, dPID.u, 'b-',  'LineWidth', 1.7);
    yline(39, 'k--', 'LineWidth', 1.0);
    grid on;
    xlabel('Time (s)');
    ylabel('PWM (0-1023)');
    legend('P PWM', 'PI PWM', 'PID PWM', 'Static friction threshold (~PWM 39)', 'Location', 'northeast');
end

drawnow;
fprintf('Done.\n');

%% --- HELPER FUNCTIONS ---
function out = analyze_and_plot(filename, mode, Kp, Ki, Kd, t_max, m_q7, m_upd)
    out = [];
    if ~isfile(filename)
        fprintf('ERROR: file not found -> %s\n', filename);
        return;
    end

    fid = fopen(filename, 'r');
    if fid == -1
        fprintf('ERROR: could not open file -> %s\n', filename);
        return;
    end

    data = [];
    reading = false;
    while ~feof(fid)
        raw = fgetl(fid);
        if ~ischar(raw), break; end
        line = strtrim(raw);
        if startsWith(line, 'time_ms,')
            reading = true;
            continue;
        end
        if reading
            if isempty(line) || startsWith(line, 'STOP')
                break;
            end
            vals = sscanf(line, '%f,%f,%f,%f,%f,%f');
            if numel(vals) == 6
                data = [data; vals']; %#ok<AGROW>
            end
        end
    end
    fclose(fid);

    if isempty(data)
        fprintf('ERROR: no data read -> %s\n', filename);
        return;
    end

    t_all   = data(:,1) / 1000.0;
    ref_all = data(:,2);
    ang_all = data(:,4);
    err_all = data(:,5);
    pwm_all = data(:,6);

    mask = t_all <= t_max;
    t    = t_all(mask);
    ref  = ref_all(mask);
    y_r  = ang_all(mask);
    e_r  = err_all(mask);
    u_r  = pwm_all(mask);

    out.t = t; out.ref = ref; out.y = y_r; out.e = e_r; out.u = u_r;

    [y_q7,  u_q7] = sim_closed_loop(t, ref(1), y_r(1), Kp, Ki, Kd, mode, m_q7);
    [y_upd, ~]    = sim_closed_loop(t, ref(1), y_r(1), Kp, Ki, Kd, mode, m_upd);

    y_ss     = mean(y_r(t >= t(end) - 2.0));
    e_ss     = ref(1) - y_ss;
    os_pct   = max(0, (max(y_r) - ref(1)) / ref(1) * 100);
    rmse_q7  = sqrt(mean((y_q7  - y_r).^2));
    rmse_upd = sqrt(mean((y_upd - y_r).^2));

    fprintf('=== %s (Kp=%.1f, Ki=%.1f, Kd=%.2f) ===\n', mode, Kp, Ki, Kd);
    fprintf('  Real   -> y_ss=%.2f deg | e_ss=%.2f deg | OS=%.1f%% | MaxPWM=%.0f\n', ...
            y_ss, e_ss, os_pct, max(abs(u_r)));
    fprintf('  Fit    -> Q7 RMSE=%.2f deg | Updated+deadzone RMSE=%.2f deg\n\n', ...
            rmse_q7, rmse_upd);

    figure('Name', ['Q10 Test: ' mode], 'Color', 'w', 'Position', [100 100 950 600]);

    subplot(3,1,[1 2]);
    plot(t, ref,   'k:',  'LineWidth', 1.5); hold on;
    plot(t, y_r,   'b-',  'LineWidth', 2.0);
    plot(t, y_q7,  'r--', 'LineWidth', 1.7);
    plot(t, y_upd, 'm:',  'LineWidth', 2.0);
    grid on;
    ylabel('\theta_{out} (deg)');
    title(sprintf('%s controller (Kp=%.1f, Ki=%.1f, Kd=%.2f)', mode, Kp, Ki, Kd));
    ylim([-2, max(33, max(y_q7) + 2)]);
    legend('Target (step)', ...
           'Real system (PIC + pot)', ...
           'Simulation (ideal Q7 model)', ...
           'Updated model + deadzone (PWM=39)', ...
           'Location', 'southeast');

    subplot(3,1,3);
    plot(t, u_r,  'b-',  'LineWidth', 1.6); hold on;
    plot(t, u_q7, 'r--', 'LineWidth', 1.4);
    yline(0, 'k-', 'LineWidth', 0.8);
    grid on;
    xlabel('Time (s)  [t = 0: step]');
    ylabel('PWM (0-1023)');
    legend('Real PWM', 'Simulated PWM (Q7)', 'Location', 'northeast');
end

function [y_out, u_out] = sim_closed_loop(t_eval, ref, y0, Kp, Ki, Kd, mode, m)
    dt = 0.001;
    Ts = 0.05;
    pwm_max = 450.0;

    n_steps = round(t_eval(end) / dt) + 1;
    theta = y0; omega = 0.0;
    i_term = 0.0; d_filt = 0.0; prev_angle = y0; pwm_cmd = 0.0;

    y_out = zeros(size(t_eval));
    u_out = zeros(size(t_eval));
    eval_idx = 1;
    next_ctrl_t = 0.0;

    for k = 0:(n_steps - 1)
        t = k * dt;

        if t >= next_ctrl_t - 1e-9
            err = ref - theta;
            d_raw = -(theta - prev_angle) / Ts;
            d_filt = 0.7 * d_filt + 0.3 * d_raw;
            prev_angle = theta;

            if m.db > 0 && abs(err) < m.db
                pwm_cmd = 0.0;
            else
                u = Kp * err;
                if strcmp(mode, 'PI') || strcmp(mode, 'PID')
                    i_term = max(-pwm_max, min(pwm_max, i_term + Ki * err * Ts));
                    u = u + i_term;
                end
                if strcmp(mode, 'PID')
                    u = u + Kd * d_filt;
                end
                pwm_cmd = max(-pwm_max, min(pwm_max, u));
            end
            next_ctrl_t = next_ctrl_t + Ts;
        end

        if eval_idx <= numel(t_eval) && abs(t - t_eval(eval_idx)) < (dt/2 + 1e-9)
            y_out(eval_idx) = theta;
            u_out(eval_idx) = pwm_cmd;
            eval_idx = eval_idx + 1;
        end

        if abs(pwm_cmd) <= m.dz
            pwm_eff = 0.0;
        else
            pwm_eff = sign(pwm_cmd) * (abs(pwm_cmd) - m.dz);
        end
        V_eff = (pwm_eff / 1023.0) * 12.0;
        omega = omega + ((m.K * V_eff - omega) / m.tau) * dt;
        theta = theta + omega * dt;
    end
end