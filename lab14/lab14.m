clc; clear; close all;

% 1. LOAD DATA
fid = fopen('data.txt', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);
ang_exp = ang_exp - ang_exp(1);
figure;
plot(t_exp, ang_exp, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Angle - Setpoint (deg)');
title('Experimental Disturbance Response');
grid on;

% 2. PHYSICAL PARAMETERS — tune h to match
m  = 0.15;
g  = 9.81;
h  = 2.4;    % <-- TUNE THIS until simulated oscillates
J  = m * h^2;

% 3. PID GAINS
Kp = 15;
Ki = 3;
Kd = 3.0;

% 4. CLOSED-LOOP MODEL
a_coef = (m*g*h) / J;   % = g/h
b_coef = 1 / J;

s     = tf('s');
Plant = b_coef / (s^2 - a_coef);
C_pid = Kp + Ki/s + Kd*s;
CL    = feedback(C_pid * Plant, 1);

p = pole(CL);
fprintf('m=%.3f h=%.3f J=%.5f\n', m, h, J);
fprintf('Poles:\n'); disp(p);

% 5. CHECK IF COMPLEX POLES EXIST
if any(imag(p) ~= 0)
    fprintf('Complex poles found — system will oscillate\n');
else
    fprintf('WARNING: all real poles — overdamped, no oscillation\n');
    fprintf('Increase h and try again\n');
end

% 6. IMPULSE RESPONSE
t_sim = linspace(0, 2.5, 500);
[y_imp, t_imp] = impulse(CL, t_sim);

% Scale to match experimental peak
exp_peak = max(abs(ang_exp));
sim_peak = max(abs(y_imp));
y_scaled = y_imp * (-exp_peak / sim_peak);

% 7. PLOT
figure;
subplot(2,1,1);
plot(t_exp, ang_exp, 'b-',  'LineWidth', 1.5); hold on;
plot(t_imp, y_scaled, 'r--','LineWidth', 2);
legend('Experimental','Simulated');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | m=%.2f h=%.3f J=%.5f', m, h, J));
grid on; xlim([0 2.5]);

subplot(2,1,2);
y_interp = interp1(t_imp, y_scaled, t_exp, 'linear', 0);
err = ang_exp - y_interp;
plot(t_exp, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 2.5]);

fprintf('RMSE = %.4f deg\n', rms(err));

% 8. POLE ZERO MAP
figure; pzmap(CL); grid on;
title('Closed-Loop Pole-Zero Map');

%%
clc; clear;

g  = 9.81;
Kp = 15; Ki = 3; Kd = 3.0;

m_vals = [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.5, 2.0];
h_vals = [0.3, 0.5, 0.7, 0.9, 1.2, 1.5, 2.0, 2.5, 3.0];

fprintf('%-6s %-6s %-8s %-20s %-20s %-10s\n', ...
    'm','h','J','Pole1 (complex)','Pole2 (complex)','Imag part');
fprintf('%s\n', repmat('-',1,75));

for m = m_vals
    for h = h_vals
        J = m * h^2;
        a = (m*g*h)/J;
        b = 1/J;
        s  = tf('s');
        Plant = b/(s^2 - a);
        C_pid = Kp + Ki/s + Kd*s;
        CL    = feedback(C_pid*Plant, 1);
        p = pole(CL);
        
        % find complex poles
        cp = p(imag(p) ~= 0);
        if ~isempty(cp)
            re = real(cp(1));
            im = imag(cp(1));
            fprintf('m=%.2f h=%.2f J=%.4f | poles: %.3f±%.3fi | |imag|=%.3f\n', ...
                m, h, J, re, abs(im), abs(im));
        end
    end
end


%%
clc; clear;
g  = 9.81;
Kp = 15.5; Ki = 2.5; Kd = 3.0;

m_vals = 0.1:0.05:0.5;
h_vals = 0.5:0.1:2.5;

best_re = inf; best_im = 0;
best_m = 0; best_h = 0;

for m = m_vals
    for h = h_vals
        J = m * h^2;
        s = tf('s');
        Plant = (1/J) / (s^2 - (m*g*h)/J);
        CL = feedback((Kp + Ki/s + Kd*s)*Plant, 1);
        p = pole(CL);
        cp = p(imag(p) > 0);
        if ~isempty(cp)
            re = real(cp(1));
            im = imag(cp(1));
            % we want imag close to 4.8 AND real close to -1.5
            score = abs(im - 4.8) + abs(re + 1.5);
            if score < best_re
                best_re = score;
                best_im = im;
                best_m  = m;
                best_h  = h;
                best_J  = J;
                best_pole_re = re;
            end
        end
    end
end

fprintf('Best match:\n');
fprintf('m=%.3f h=%.3f J=%.5f\n', best_m, best_h, best_J);
fprintf('Poles: %.4f ± %.4fi\n', best_pole_re, best_im);

%%
clc; clear; close all;

% 1. LOAD EXPERIMENTAL DATA
fid = fopen('data.txt', 'r');
if fid == -1
    error('Could not open data.txt. Make sure it is in your current MATLAB directory.');
end

t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);

t_exp   = t_exp(:);
ang_exp = ang_exp(:);

% Align time axis so the response starts exactly at t = 0
t_exp   = t_exp - t_exp(1);

% Crop data to 2.5 seconds to capture the core transient impulse behavior
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);

% Remove any static sensor offset relative to its baseline/setpoint
ang_exp = ang_exp - ang_exp(1);


% 2. DEFINING TRUE PHYSICAL PARAMETERS
m = 0.41;           % True measured mass of your robot (kg)
h = 0.081;          % True measured height to Center of Mass (m)
g = 9.81;           % Acceleration due to gravity (m/s^2)

% FIX 1: Model the body as a distributed physical chassis instead of a pure point mass.
% The 1/3 factor models it accurately as a uniform rod pivoted about its base wheel axis.
J = (1/3) * m * h^2; 

% FIX 2: Plant parameters mapping based on correct physical equations
a = (m * g * h) / J;   % Angular acceleration constant from gravity
b = 1 / J;             % Input scaling factor (torque to angular acceleration)


% 3. REPLICATING ARDUINO CONTROLLER GAINS
% FIX 3: Extracted directly from your lab14.ino firmware constants
Kp = 15.0; 
Ki = 3.0; 
Kd = 3.0; 


% 4. CLOSED-LOOP TRANSFER FUNCTION MODELING
s = tf('s');

% Open loop plant: G(s) = b / (s^2 - a)
Plant = b / (s^2 - a);

% Continuous-time representation of your parallel PID controller
C_pid = Kp + Ki/s + Kd*s;

% Closed-loop feedback loop tracking an impulse disturbance
CL = feedback(Plant, C_pid);


% 5. SIMULATION AND COMPARISON PLOT
figure('Color', 'w', 'Position', [100, 100, 800, 500]);

% Plot the experimental baseline
plot(t_exp, ang_exp, 'b-', 'LineWidth', 2, 'DisplayName', 'Experimental Data');
hold on;

% Simulate an impulse disturbance acting directly on the plant output
[y_sim, t_sim] = impulse(CL, t_exp);

% Scale the simulated output to visually match the initial displacement peak 
% of your disturbance inside your data.txt file
scale_factor = max(abs(ang_exp)) / max(abs(y_sim));
y_sim_scaled = y_sim * scale_factor;

% Plot the mathematically corrected model response
plot(t_sim, y_sim_scaled, 'r--', 'LineWidth', 2, 'DisplayName', 'Corrected Mathematical Model');

% Formatting and labels
xlabel('Time (seconds)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Tilt Angle Error (degrees)', 'FontSize', 11, 'FontWeight', 'bold');
title('Model Validation: Experimental vs. Simulated Closed-Loop Impulse Response', 'FontSize', 12);
grid on;
legend('Location', 'best', 'FontSize', 10);

% 6. SYSTEM STABILITY DIAGNOSTICS
p = pole(CL);
fprintf('\n================== DIAGNOSTIC ANALYSIS ==================\n');
fprintf('Calculated Moment of Inertia (J): %.6f kg*m^2\n', J);
fprintf('Linearized Plant Poles (Open Loop): s = ±%.3f\n', sqrt(a));
fprintf('Closed-Loop System Poles:\n');
for idx = 1:length(p)
    fprintf('  Pole %d: %.3f + %.3fi\n', idx, real(p(idx)), imag(p(idx)));
end
fprintf('=========================================================\n');

%%
clc; clear; close all;

% 1. LOAD DATA
fid = fopen('robot_data.csv', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);
ang_exp = ang_exp - ang_exp(1);

% 2. PHYSICAL PARAMETERS — tune these two only
m  = 0.2;    % kg  — your robot mass
g  = 9.81;
h  = 1.2;   % m   — start here, tune up/down
J  = m * h^2;  % keep this relationship

% 3. PID GAINS — from your code
Kp = 15.5;
Ki = 2.5;
Kd = 3.0;

% 4. MODEL
a_coef = (m * g * h) / J;   % simplifies to g/h
b_coef = 1 / J;

s   = tf('s');
Plant = b_coef / (s^2 - a_coef);
C_pid = Kp + Ki/s + Kd*s;
CL    = feedback(C_pid * Plant, 1);

p = pole(CL);
wn_hz = abs(imag(p(1))) / (2*pi);   % oscillation frequency in Hz
zeta  = -real(p(1)) / abs(p(1));    % damping ratio

fprintf('=== Parameters ===\n');
fprintf('m=%.3f kg  h=%.3f m  J=%.5f kg.m2\n', m, h, J);
fprintf('Simulated frequency = %.3f Hz\n', wn_hz);
fprintf('Damping ratio zeta  = %.4f\n', zeta);
fprintf('Target frequency    ~ 2.0 Hz\n');

% 5. IMPULSE RESPONSE
t_sim = linspace(0, 2.5, 500);
[y_imp, t_imp] = impulse(CL, t_sim);

% Scale to match experimental amplitude
exp_peak = max(abs(ang_exp));
sim_peak = max(abs(y_imp));
y_scaled = y_imp * (exp_peak / sim_peak);

% 6. PLOT
figure;
subplot(2,1,1);
plot(t_exp, ang_exp, 'b-',  'LineWidth', 1.5); hold on;
plot(t_imp, y_scaled, 'r--','LineWidth', 2);
legend('Experimental','Simulated');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | m=%.2f h=%.3f J=%.5f', m, h, J));
grid on; xlim([0 2.5]);

subplot(2,1,2);
y_interp = interp1(t_imp, y_scaled, t_exp, 'linear', 0);
err = ang_exp - y_interp;
plot(t_exp, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 2.5]);

fprintf('RMSE = %.4f deg\n', rms(err));
%%
clc; clear; close all;

% Your known values
Kp = 15.5;
Ki = 2.5;
Kd = 3.0;
g  = 9.81;

% Sweep ranges
m_vals = [0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8];
h_vals = [0.5, 0.8, 1.0, 1.2, 1.5, 1.8, 2.0, 2.5, 3.0];

fprintf('%-6s %-6s %-8s %-10s %-10s %-8s\n', ...
        'm','h','J','Freq(Hz)','Zeta','Status');
fprintf('%s\n', repmat('-',1,55));

for m = m_vals
    for h = h_vals
        J = m * h^2;

        a_coef = (m * g * h) / J;   % = g/h
        b_coef = 1 / J;

        s     = tf('s');
        Plant = b_coef / (s^2 - a_coef);
        C_pid = Kp + Ki/s + Kd*s;
        CL    = feedback(C_pid * Plant, 1);

        p = pole(CL);

        % find complex poles
        complex_poles = p(imag(p) ~= 0);

        if isempty(complex_poles)
            fprintf('%-6.2f %-6.2f %-8.4f %-10s %-10s %-8s\n', ...
                    m, h, J, 'NO OSC', 'NO OSC', 'OVERDAMPED');
        else
            dominant = complex_poles(1);
            freq_hz  = abs(imag(dominant)) / (2*pi);
            zeta     = -real(dominant) / abs(dominant);

            % flag good candidates
            freq_ok = (freq_hz >= 1.5 && freq_hz <= 3.0);
            zeta_ok = (zeta >= 0.05  && zeta <= 0.40);

            if freq_ok && zeta_ok
                status = '<<< GOOD';
            elseif freq_ok
                status = '< freq OK';
            elseif zeta_ok
                status = '< zeta OK';
            else
                status = '';
            end

            fprintf('%-6.2f %-6.2f %-8.4f %-10.3f %-10.4f %-8s\n', ...
                    m, h, J, freq_hz, zeta, status);
        end
    end
end

fprintf('\n--- Target: Freq 1.5-3.0 Hz | Zeta 0.05-0.40 ---\n');
fprintf('--- Good candidates marked with <<< GOOD       ---\n');

%%
clc; clear; close all;

Kp = 15;
Ki = 3;
Kd = 3.0;
g  = 9.81;

% Fix m to your measured value
m = 0.20;   % change to your actual measured mass

% Sweep h finely AND sweep a J correction factor
h_vals      = 0.5:0.1:3.0;
J_factors   = [1, 2, 5, 10, 20, 50];  % J = factor * m * h^2

fprintf('%-6s %-6s %-5s %-8s %-10s %-10s %-10s\n', ...
        'm','h','Jfac','J','Freq(Hz)','Zeta','Status');
fprintf('%s\n', repmat('-',1,65));

best_score = inf;
best_m=0; best_h=0; best_Jf=0;

for h = h_vals
    for Jf = J_factors
        J = Jf * m * h^2;

        a_coef = (m * g * h) / J;
        b_coef = 1 / J;

        s     = tf('s');
        Plant = b_coef / (s^2 - a_coef);
        C_pid = Kp + Ki/s + Kd*s;
        CL    = feedback(C_pid * Plant, 1);
        p     = pole(CL);

        complex_poles = p(imag(p) ~= 0);

        if ~isempty(complex_poles)
            dominant = complex_poles(1);
            freq_hz  = abs(imag(dominant)) / (2*pi);
            zeta     = -real(dominant) / abs(dominant);

            freq_ok = (freq_hz >= 1.5 && freq_hz <= 3.0);
            zeta_ok = (zeta   >= 0.05 && zeta   <= 0.30);

            % score = distance from ideal (2 Hz, zeta 0.10)
            score = abs(freq_hz - 2.0) + abs(zeta - 0.10)*10;

            if freq_ok && zeta_ok
                status = '<<< GOOD';
                if score < best_score
                    best_score = score;
                    best_m=m; best_h=h; best_Jf=Jf;
                end
            else
                status = '';
            end

            if freq_ok || zeta_ok
                fprintf('%-6.2f %-6.2f %-5.0f %-8.4f %-10.3f %-10.4f %s\n', ...
                        m, h, Jf, J, freq_hz, zeta, status);
            end
        end
    end
end

fprintf('\n=== BEST CANDIDATE ===\n');
fprintf('m=%.2f  h=%.2f  J_factor=%.0f  J=%.4f\n', ...
        best_m, best_h, best_Jf, best_Jf*best_m*best_h^2);

%%
clc; clear; close all;

% 1. LOAD DATA
fid = fopen('robot_data.csv', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);
ang_exp = ang_exp - ang_exp(1);

% 2. BEST PARAMETERS
m  = 0.20;
g  = 9.81;
h  = 0.9;
Jf = 10;
J  = Jf * m * h^2;   % = 2.000

fprintf('=== Final Parameters ===\n');
fprintf('m  = %.2f kg\n', m);
fprintf('h  = %.2f m\n',  h);
fprintf('J  = %.4f kg.m2  (= %dx m*h^2)\n', J, Jf);

% 3. PID GAINS
Kp = 15;
Ki = 3;
Kd = 3.0;

% 4. MODEL
a_coef = (m * g * h) / J;
b_coef = 1 / J;

s     = tf('s');
Plant = b_coef / (s^2 - a_coef);
C_pid = Kp + Ki/s + Kd*s;
CL    = feedback(C_pid * Plant, 1);

p = pole(CL);
dominant  = p(imag(p) ~= 0);
dominant  = dominant(1);
freq_hz   = abs(imag(dominant)) / (2*pi);
zeta      = -real(dominant) / abs(dominant);
fprintf('m=%.3f h=%.3f J=%.5f\n', m, h, J);
fprintf('Poles:\n'); disp(p);
fprintf('Frequency = %.3f Hz\n', freq_hz);
fprintf('Zeta      = %.4f\n',    zeta);

% 5. IMPULSE RESPONSE
t_sim = linspace(0, 2.5, 500);
[y_imp, t_imp] = impulse(CL, t_sim);

exp_peak = max(abs(ang_exp));
sim_peak = max(abs(y_imp));
y_scaled = y_imp * (exp_peak / sim_peak);

% 6. PLOT
figure;
subplot(2,1,1);
plot(t_exp, ang_exp, 'b-',  'LineWidth', 1.5); hold on;
plot(t_imp, y_scaled, 'r--','LineWidth', 2);
legend('Experimental','Simulated');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | m=%.2f h=%.2f J=%.3f (Jf=%dx)', m, h, J, Jf));
grid on; xlim([0 2.5]);

subplot(2,1,2);
y_interp = interp1(t_imp, y_scaled, t_exp, 'linear', 0);
err = ang_exp - y_interp;
plot(t_exp, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 2.5]);

fprintf('RMSE = %.4f deg\n', rms(err));

% 7. POLE ZERO MAP
figure;
pzmap(CL); grid on;
title('Closed-Loop Pole-Zero Map');



%%
clc; clear; close all;

% 1. LOAD DATA
fid = fopen('data.txt', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);
% DON'T subtract ang_exp(1) — keep the actual starting angle
% Just subtract setpoint (-6 degrees)
ang_exp = ang_exp - (-6.0);

% 2. PLOT EXPERIMENTAL DATA
figure;
plot(t_exp, ang_exp, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Angle - Setpoint (deg)');
title('Experimental Disturbance Response');
grid on;

% 3. PHYSICAL PARAMETERS
m  = 0.2;
g  = 9.81;
h  = 3;
J  = m * h^2;

% 4. PID GAINS
Kp = 15.0;
Ki = 3.0;
Kd = 3.0;

fprintf('m=%.3f h=%.3f J=%.5f\n', m, h, J);

% 5. CLOSED-LOOP MODEL
a_coef = (m*g*h) / J;
b_coef = 1 / J;
s      = tf('s');
Plant  = b_coef / (s^2 - a_coef);
C_pid  = Kp + Ki/s + Kd*s;
CL     = feedback(C_pid * Plant, 1);

p = pole(CL);
fprintf('Poles:\n'); disp(p);
if any(imag(p) ~= 0)
    fprintf('Complex poles found — system will oscillate\n');
else
    fprintf('WARNING: all real poles — overdamped\n');
end

% 6. SIMULATE WITH LSIM + INITIAL CONDITION
cl_num = cell2mat(CL.Numerator);
cl_den = cell2mat(CL.Denominator);
cl_den = cl_den / cl_den(1);
cl_num = cl_num / cl_den(1);

[A, B, C, D] = tf2ss(cl_num, cl_den);
sys_manual = ss(A, B, C, D);

% Set initial condition to match experimental starting angle
theta0 = ang_exp(1);
x0 = pinv(C) * theta0;

fprintf('Verify: C*x0 = %.4f (should be %.4f)\n', C*x0, theta0);

t_sim  = linspace(0, 2.5, length(t_exp));
u_zero = zeros(length(t_sim), 1);
[y_sim, t_out] = lsim(sys_manual, u_zero, t_sim, x0);

fprintf('Max simulated response: %.4f deg\n', max(abs(y_sim)));

% 7. COMPARISON PLOT
figure;
subplot(2,1,1);
plot(t_exp, ang_exp, 'b-',  'LineWidth', 1.5); hold on;
plot(t_out, y_sim,   'r--', 'LineWidth', 2);
legend('Experimental', 'Simulated');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | m=%.2f h=%.3f J=%.5f', m, h, J));
grid on; xlim([0 2.5]);

subplot(2,1,2);
err = ang_exp - y_sim;
plot(t_exp, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 2.5]);

fprintf('RMSE = %.4f deg\n', rms(err));

% 8. POLE ZERO MAP
figure; pzmap(CL); grid on;
title('Closed-Loop Pole-Zero Map');


%%
% Quick scan — run this separately

best_rmse = inf; best_h = 0;
for h_try = 1.0:0.1:3.0
    m_try = 0.20;
    J_try = m_try * h_try^2;
    a_try = (m_try*9.81*h_try)/J_try;
    b_try = 1/J_try;
    s = tf('s');
    P = b_try/(s^2-a_try);
    C = 15 + 3/s + 3*s;
    CL_try = feedback(C*P,1);
    [A,B,Cm,D] = tf2ss(cell2mat(CL_try.Numerator), cell2mat(CL_try.Denominator));
    sys_t = ss(A,B,Cm,D);
    x0_t = pinv(Cm)*ang_exp(1);
    t_s = linspace(0,2.5,length(t_exp));
    [y_t,~] = lsim(sys_t, zeros(length(t_s),1), t_s, x0_t);
    r = rms(ang_exp - y_t);
    if r < best_rmse && any(imag(pole(CL_try))~=0)
        best_rmse = r; best_h = h_try;
    end
end
fprintf('Best h=%.2f RMSE=%.4f\n', best_h, best_rmse);


%%
clc; clear;

% Load data first to get ang_exp(1)
fid = fopen('yolo.txt', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
mask    = t_exp <= 2.5;
t_exp   = t_exp(mask);
ang_exp = ang_exp(mask);
ang_exp = ang_exp - (-6.0);

g = 9.81;
Kp = 15.0; Ki = 3.0; Kd = 3.0;

m_vals = [0.05, 0.08, 0.10, 0.12, 0.15, 0.20, 0.25, 0.30];
h_vals = [0.8, 1.0, 1.2, 1.5, 1.8, 2.0, 2.5, 3.0];

fprintf('%-6s %-6s %-8s %-20s %-8s %-8s\n', 'm','h','J','Poles','zeta','RMSE');
fprintf('%s\n', repmat('-',1,70));

best_rmse = inf;
best_m = 0; best_h = 0;

for m = m_vals
    for h = h_vals
        J = m * h^2;
        s = tf('s');
        Plant = (1/J)/(s^2-(m*g*h)/J);
        C_pid = Kp + Ki/s + Kd*s;
        CL = feedback(C_pid*Plant, 1);
        p = pole(CL);
        cp = p(imag(p) > 0);
        
        if isempty(cp)
            continue;  % skip overdamped
        end
        
        re = real(cp(1));
        im = imag(cp(1));
        wn = sqrt(re^2 + im^2);
        zeta = abs(re)/wn;
        
        % Only consider underdamped with zeta < 0.5
        if zeta > 0.5 || re > 0
            continue;
        end
        
        % Simulate with lsim
        try
            [A,B,C,D] = tf2ss(cell2mat(CL.Numerator), cell2mat(CL.Denominator));
            sys_ss = ss(A,B,C,D);
            theta0 = ang_exp(1);
            x0 = pinv(C) * theta0;
            t_sim = linspace(0, 2.5, length(t_exp));
            [y_sim,~] = lsim(sys_ss, zeros(length(t_sim),1), t_sim, x0);
            r = rms(ang_exp - y_sim);
            
            fprintf('m=%.2f h=%.2f J=%.4f | %.3f±%.3fi | zeta=%.3f | RMSE=%.3f\n', ...
                m, h, J, re, im, zeta, r);
            
            if r < best_rmse
                best_rmse = r;
                best_m = m; best_h = h;
            end
        catch
            continue;
        end
    end
end

fprintf('\n=== BEST ===\n');
fprintf('m=%.3f h=%.3f RMSE=%.4f\n', best_m, best_h, best_rmse);

%%
clc; clear; close all;

% 1. LOAD DATA
fid = fopen('data.txt', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
ang_exp = ang_exp - (-6.0);

% 2. USE ONLY FIRST 0.8s
mask    = t_exp <= 0.8;
t_fit   = t_exp(mask);
ang_fit = ang_exp(mask);

% Plot the portion we are fitting
figure;
plot(t_fit, ang_fit, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Angle (deg)');
title('First 0.8s — Used for Parameter Identification');
grid on;

% 3. FIT DAMPED SINE
ft   = fittype('A * exp(-zeta_wn * t) .* sin(wd * t + phi)', ...
    'independent','t', ...
    'coefficients',{'A','zeta_wn','wd','phi'});
opts = fitoptions(ft);
opts.StartPoint = [20, 3.0, 6.0, 1.5];
opts.Lower      = [1,  0.5, 1.0, 0];
opts.Upper      = [50, 15,  20,  pi];

fitted = fit(t_fit, ang_fit, ft, opts);

A      = fitted.A;
zwn    = fitted.zeta_wn;   % = zeta * wn
wd     = fitted.wd;         % damped frequency
phi    = fitted.phi;

% Calculate zeta and wn
wn   = sqrt(zwn^2 + wd^2);
zeta = zwn / wn;

fprintf('=== Identified Parameters ===\n');
fprintf('Amplitude     A    = %.4f deg\n', A);
fprintf('Decay rate    zwn  = %.4f rad/s\n', zwn);
fprintf('Damped freq   wd   = %.4f rad/s\n', wd);
fprintf('Natural freq  wn   = %.4f rad/s\n', wn);
fprintf('Damping ratio zeta = %.4f\n', zeta);
fprintf('Period        T    = %.4f s\n', 2*pi/wd);

%4. SIMULATE FULL 2.5s USING IDENTIFIED PARAMETERS
t_sim  = t_exp;
y_sim  = A * exp(-zwn * t_sim) .* sin(wd * t_sim + phi);

% 5. PLOT FULL COMPARISON
mask25   = t_exp <= 0.8;
t_plot   = t_exp(mask25);
ang_plot = ang_exp(mask25);
y_plot   = y_sim(mask25);

figure;
subplot(2,1,1);
plot(t_plot, ang_plot, 'b-',  'LineWidth', 1.5); hold on;
plot(t_plot, y_plot,   'r--', 'LineWidth', 2);
legend('Experimental','Simulated (fitted)');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | wn=%.2f rad/s, zeta=%.3f', wn, zeta));
grid on; xlim([0 0.8]);

subplot(2,1,2);
err = ang_plot - y_plot;
plot(t_plot, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 0.8]);

fprintf('RMSE (0.8s) = %.4f deg\n', rms(err));


% 6. BUILD TRANSFER FUNCTION FROM IDENTIFIED PARAMETERS
% Closed loop second order system: wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
num_cl = [wn^2];
den_cl = [1, 2*zeta*wn, wn^2];
CL_identified = tf(num_cl, den_cl);

fprintf('\n=== Identified Closed-Loop TF ===\n');
fprintf('Poles:\n'); disp(pole(CL_identified));

figure; pzmap(CL_identified); grid on;
title(sprintf('Pole-Zero Map | wn=%.2f, zeta=%.3f', wn, zeta));



%% FINAL CODE
clc; clear; close all;

% 1. LOAD DATA
fid = fopen('data.txt', 'r');
t_exp = []; ang_exp = [];
while ~feof(fid)
    line = fgetl(fid);
    parts = strsplit(strtrim(line), ',');
    if numel(parts) == 2
        t_val = str2double(parts{1});
        a_val = str2double(parts{2});
        if ~isnan(t_val) && ~isnan(a_val)
            t_exp(end+1) = t_val;
            ang_exp(end+1) = a_val;
        end
    end
end
fclose(fid);
t_exp   = t_exp(:);
ang_exp = ang_exp(:);
t_exp   = t_exp - t_exp(1);
ang_exp = ang_exp - (-6.0);

% 2. USE ONLY FIRST 0.8s
mask    = t_exp <= 0.8;
t_fit   = t_exp(mask);
ang_fit = ang_exp(mask);

% Plot the portion we are fitting
figure;
plot(t_fit, ang_fit, 'b-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Angle (deg)');
title('First 0.8s — Used for Parameter Identification');
grid on;

% 3. FIT DAMPED SINE
ft   = fittype('A * exp(-zeta_wn * t) .* sin(wd * t + phi)', ...
    'independent','t', ...
    'coefficients',{'A','zeta_wn','wd','phi'});
opts = fitoptions(ft);
opts.StartPoint = [20, 3.0, 6.0, 1.5];
opts.Lower      = [1,  0.5, 1.0, 0];
opts.Upper      = [50, 15,  20,  pi];

fitted = fit(t_fit, ang_fit, ft, opts);

A      = fitted.A;
zwn    = fitted.zeta_wn;   % = zeta * wn
wd     = fitted.wd;         % damped frequency
phi    = fitted.phi;

% Calculate zeta and wn
wn   = sqrt(zwn^2 + wd^2);
zeta = zwn / wn;

fprintf('=== Identified Parameters ===\n');
fprintf('Amplitude     A    = %.4f deg\n', A);
fprintf('Decay rate    zwn  = %.4f rad/s\n', zwn);
fprintf('Damped freq   wd   = %.4f rad/s\n', wd);
fprintf('Natural freq  wn   = %.4f rad/s\n', wn);
fprintf('Damping ratio zeta = %.4f\n', zeta);
fprintf('Period        T    = %.4f s\n', 2*pi/wd);

% 4. SIMULATE FULL 2.5s USING IDENTIFIED PARAMETERS
t_sim  = t_exp;
y_sim  = A * exp(-zwn * t_sim) .* sin(wd * t_sim + phi);

%5. PLOT FULL COMPARISON
mask25  = t_exp <= 3;
t_plot  = t_exp(mask25);
ang_plot = ang_exp(mask25);
y_plot  = y_sim(mask25);

figure;
subplot(2,1,1);
plot(t_plot, ang_plot, 'b-',  'LineWidth', 1.5); hold on;
plot(t_plot, y_plot,   'r--', 'LineWidth', 2);
xline(0.8, 'g--', 'Fit region', 'LineWidth', 1.5);
legend('Experimental','Simulated (fitted)','Fit boundary');
xlabel('Time (s)'); ylabel('Angle (deg)');
title(sprintf('Model Validation | wn=%.2f rad/s, zeta=%.3f', wn, zeta));
grid on; xlim([0 3]);

subplot(2,1,2);
err = ang_plot - y_plot;
plot(t_plot, err, 'k-', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('Error (deg)');
title(sprintf('Residual Error | RMSE = %.3f deg', rms(err)));
grid on; xlim([0 3]);

fprintf('RMSE (full 2.5s) = %.4f deg\n', rms(err));