clear; clc;

%% 1. PANODAN (CTRL+C) VERIYI AL VE OTOMATIK KAYDET
raw_txt = clipboard('paste');
if isempty(strtrim(raw_txt))
    error('Panoda veri yok! Serial Monitor ciktisini secip Ctrl+C yap.');
end

lines = splitlines(string(raw_txt));

% Varsayilanlar (metinde OK-> satiri yoksa bunlar kullanilir)
mode = '';
Kp = 12.0; Ki = 4.0; Kd = 0.8;

data = [];
reading = false;

for i = 1:numel(lines)
    ln = strtrim(lines(i));
    if ln == "", continue; end

    % Parametreleri OK -> satirlarindan otomatik yakala
    tM = regexp(ln, 'MODE=(PID|PI|P)\b', 'tokens', 'once');
    if ~isempty(tM), mode = char(tM{1}); end

    tP = regexp(ln, 'KP=([0-9.]+)', 'tokens', 'once');
    if ~isempty(tP), Kp = str2double(tP{1}); end

    tI = regexp(ln, 'KI=([0-9.]+)', 'tokens', 'once');
    if ~isempty(tI), Ki = str2double(tI{1}); end

    tD = regexp(ln, 'KD=([0-9.]+)', 'tokens', 'once');
    if ~isempty(tD), Kd = str2double(tD{1}); end

    % CSV baslangici
    if startsWith(ln, "time_ms,")
        reading = true;
        continue;
    end

    if reading
        if startsWith(ln, "STOP"), break; end
        parts = split(ln, ',');
        if numel(parts) >= 7
            vals = str2double(parts(1:6));
            if all(~isnan(vals))
                data = [data; vals']; %#ok<AGROW>
                if isempty(mode)
                    mode = char(strtrim(parts(7)));
                end
            end
        end
    end
end

if isempty(data)
    error('Panodaki metinde CSV verisi (time_ms,...) bulunamadi!');
end

if strcmp(mode, 'P'),  Ki = 0; Kd = 0; end
if strcmp(mode, 'PI'), Kd = 0; end

% Testi otomatik dosyaya yedekle
ts_str = char(datetime('now', 'Format', 'HHmmss'));
save_name = sprintf('log_%s_%s.txt', mode, ts_str);
fid = fopen(save_name, 'w');
if fid ~= -1
    fwrite(fid, raw_txt);
    fclose(fid);
    fprintf('Kayit yedeklendi: %s\n', save_name);
end

%% 2. ZAMAN EKSENINI STEP ANINA (t = 0) HIZALA
t_all   = data(:,1) / 1000.0;
ref_all = data(:,2);
ang_all = data(:,4);
pwm_all = data(:,6);

% Kayit icinde REF degistiyse son zıplama anini t=0 yap (ileri-geri test icin)
idx_jump = find(abs(diff(ref_all)) > 0.5, 1, 'last');
if ~isempty(idx_jump)
    step_idx = idx_jump + 1;
else
    step_idx = 1;
end

t_plot = t_all - t_all(step_idx);

% Simulasyon sadece t >= 0 (step anindan sonra) calisir
t_sim_rel = t_plot(step_idx:end);
ref_step  = ref_all(step_idx);
y0_step   = ang_all(step_idx);

%% 3. MODEL SIMULASYONLARI
model_q7.K = 4.13055; model_q7.tau = 0.05960; model_q7.dz = 0.0;  model_q7.db = 0.0;
model_upd.K = 5.216;  model_upd.tau = 0.0912; model_upd.dz = 39.0; model_upd.db = 0.5;

[y_q7,  u_q7] = sim_cl(t_sim_rel, ref_step, y0_step, Kp, Ki, Kd, mode, model_q7);
[y_upd, ~]    = sim_cl(t_sim_rel, ref_step, y0_step, Kp, Ki, Kd, mode, model_upd);

%% 4. METRIKLER (t >= 0 bolumu)
y_seg = ang_all(step_idx:end);
u_seg = pwm_all(step_idx:end);
y_ss  = mean(y_seg(t_sim_rel >= max(0, t_sim_rel(end) - 2.0)));
e_ss  = ref_step - y_ss;
step_amp = abs(ref_step - y0_step);
if ref_step >= y0_step
    os_pct = max(0, (max(y_seg) - ref_step) / max(step_amp, 1e-6) * 100);
else
    os_pct = max(0, (ref_step - min(y_seg)) / max(step_amp, 1e-6) * 100);
end
rmse_q7  = sqrt(mean((y_q7  - y_seg).^2));
rmse_upd = sqrt(mean((y_upd - y_seg).^2));

fprintf('=== %s (Kp=%.1f, Ki=%.1f, Kd=%.2f | Step: %.1f -> %.1f deg) ===\n', ...
        mode, Kp, Ki, Kd, y0_step, ref_step);
fprintf('  y_ss = %.2f deg | e_ss = %.2f deg | OS = %.1f%% | MaxPWM = %.0f\n', ...
        y_ss, e_ss, os_pct, max(abs(u_seg)));
fprintf('  Q7 RMSE = %.2f deg | Guncel+OluBolge RMSE = %.2f deg\n\n', ...
        rmse_q7, rmse_upd);

%% 5. GRAFIK (UST: ACI, ALT: PWM)
figure('Name', sprintf('Canli Test: %s', mode), 'Color', 'w', 'Position', [120 90 960 620]);

subplot(3,1,[1 2]);
stairs(t_plot, ref_all, 'k:', 'LineWidth', 1.5); hold on;
plot(t_plot, ang_all, 'b-', 'LineWidth', 2.0);
plot(t_sim_rel, y_q7,  'r--', 'LineWidth', 1.7);
plot(t_sim_rel, y_upd, 'm:',  'LineWidth', 2.0);
xline(0, 'k-', 'LineWidth', 0.9);
grid on;
ylabel('\theta_{out} (derece)');
title(sprintf('%s Kontrolcu (Kp=%.1f, Ki=%.1f, Kd=%.2f)', mode, Kp, Ki, Kd));
legend('Hedef (Step)', 'Gercek sistem (PIC + Pot)', ...
       'Q8 simulasyonu (Q7 modeli)', 'Guncel model + olu bolge (PWM=39)', ...
       'Location', 'best');

subplot(3,1,3);
plot(t_plot, pwm_all, 'b-', 'LineWidth', 1.6); hold on;
plot(t_sim_rel, u_q7, 'r--', 'LineWidth', 1.4);
xline(0, 'k-', 'LineWidth', 0.9);
yline(0, 'k-', 'LineWidth', 0.8);
grid on;
xlabel('Zaman (s)  [t = 0: step]');
ylabel('PWM');
legend('Gercek PWM', 'Simulasyon PWM (Q7)', 'Location', 'best');

%% --- SIMULASYON FONKSIYONU ---
function [y_out, u_out] = sim_cl(t_eval, ref, y0, Kp, Ki, Kd, mode, m)
    dt = 0.001; Ts = 0.05; pwm_max = 450.0;
    n_steps = round(t_eval(end) / dt) + 1;
    theta = y0; omega = 0.0;
    i_term = 0.0; d_filt = 0.0; prev_angle = y0; pwm_cmd = 0.0;
    y_out = zeros(size(t_eval)); u_out = zeros(size(t_eval));
    eval_idx = 1; next_ctrl_t = 0.0;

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
            y_out(eval_idx) = theta; u_out(eval_idx) = pwm_cmd;
            eval_idx = eval_idx + 1;
        end
        if abs(pwm_cmd) <= m.dz, pwm_eff = 0.0;
        else, pwm_eff = sign(pwm_cmd) * (abs(pwm_cmd) - m.dz); end
        V_eff = (pwm_eff / 1023.0) * 12.0;
        omega = omega + ((m.K * V_eff - omega) / m.tau) * dt;
        theta = theta + omega * dt;
    end
end