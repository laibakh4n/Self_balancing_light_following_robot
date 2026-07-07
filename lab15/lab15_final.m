clc; clear; close all;

%% LAB 15 FINAL — Lead-Lag on Identified Model
% Key insight: Lab 14 gave us the ACTUAL closed-loop behaviour:
%   CL_id(s) = 19.10 / (s^2 + 1.735s + 19.10)
%   wn=4.371 rad/s, zeta=0.198 (underdamped, oscillatory)
%
% Treat this as our plant to improve upon with lead-lag.
% Goal: keep wn similar but increase zeta to 0.5-0.7

%% Identified model from Lab 14
wn   = 4.371;
zeta = 0.198;
s    = tf('s');

% This IS the plant we are redesigning the controller for
G_id = wn^2 / (s^2 + 2*zeta*wn*s + wn^2);
fprintf('=== Identified Plant (Lab 14 CL) ===\n');
fprintf('G_id(s) = %.3f / (s^2 + %.3f s + %.3f)\n\n', wn^2, 2*zeta*wn, wn^2);

%% Original "PID" on this model = unity (it IS the closed loop already)
% So our reference is the identified response itself
% We now design a new outer/series compensator to reshape it

%% Lead-Lag Design
% Target: improve zeta from 0.198 to ~0.5-0.6
% Phase margin of G_id:
[~, Pm_id, ~, Wcp] = margin(G_id);
fprintf('G_id Phase Margin = %.2f deg  at wc=%.3f rad/s\n\n', Pm_id, Wcp);

% Lead compensator: add phase boost at wn=4.371
% Centre lead at wn: sqrt(z*p) = 4.371 → z=2, p=9.5 → sqrt(2*9.5)=4.36 ✓
z_lead = 2.0;
p_lead = 9.5;
C_lead = (s + z_lead)/(s + p_lead);

% Lag: improve low-freq tracking, keep away from crossover
z_lag = 0.3;
p_lag = 0.03;
C_lag = (s + z_lag)/(s + p_lag);

% Gain K: sweep on identified plant
fprintf('=== Gain Sweep on Identified Model ===\n');
K_vals = 0.5:0.5:5;
results = [];
for K = K_vals
    C_ll  = K * C_lead * C_lag;
    CL_ll = feedback(C_ll * G_id, 1);
    p     = pole(CL_ll);
    if all(real(p)<0)
        cp = p(imag(p)>0);
        if ~isempty(cp)
            wn_v   = abs(cp(1));
            zeta_v = -real(cp(1))/wn_v;
            fprintf('K=%.1f  wn=%.3f  zeta=%.3f\n', K, wn_v, zeta_v);
            results(end+1,:) = [K, wn_v, zeta_v];
        else
            fprintf('K=%.1f  real poles only\n', K);
            p_real = sort(real(p));
            results(end+1,:) = [K, abs(p_real(1)), 1.0];
        end
    else
        fprintf('K=%.1f  UNSTABLE\n', K);
    end
end

% Pick best K (zeta closest to 0.55)
[~,idx] = min(abs(results(:,3) - 0.40));
K_best  = results(idx,1);
fprintf('\nSelected K=%.1f  (zeta closest to 0.40)\n\n', K_best);

%% Final controller
C_leadlag = K_best * C_lead * C_lag;
CL_ll = feedback(C_leadlag * G_id, 1);

% Fix steady-state error — normalize DC gain
dc_gain = dcgain(CL_ll);
CL_ll_norm = CL_ll / dc_gain;
p_ll      = pole(CL_ll);
fprintf('DC gain before normalization = %.4f\n', dc_gain);

fprintf('=== Lead-Lag Controller ===\n');
fprintf('C(s) = %.1f * (s+%.1f)/(s+%.1f) * (s+%.2f)/(s+%.2f)\n\n',...
    K_best, z_lead, p_lead, z_lag, p_lag);
fprintf('CL poles:\n'); disp(p_ll);

cp      = p_ll(imag(p_ll)>0);
wn_ll   = abs(cp(1));
zeta_ll = -real(cp(1))/wn_ll;
fprintf('wn=%.4f rad/s   zeta=%.4f\n\n', wn_ll, zeta_ll);

[~,Pm_ll]  = margin(C_leadlag*G_id);
fprintf('Phase Margin (Lead-Lag on G_id) = %.2f deg\n', Pm_ll);
fprintf('Phase Margin (Original G_id)    = %.2f deg\n\n', Pm_id);

%% Improvement summary
fprintf('=== Improvement ===\n');
fprintf('%-20s  %-12s  %-12s\n','','Original','Lead-Lag');
fprintf('%-20s  %-12.4f  %-12.4f\n','wn (rad/s)', wn, wn_ll);
fprintf('%-20s  %-12.4f  %-12.4f\n','zeta', zeta, zeta_ll);
fprintf('%-20s  %-12.4f  %-12.4f\n','Phase margin', Pm_id, Pm_ll);

%% Plots
t = 0:0.001:5;

% Step response
figure('Name','Step Response');
step(G_id,    t); hold on;
step(CL_ll_norm,   t);
legend('Original (Lab14 identified)','Lead-Lag');
grid on;
title(sprintf('Step Response | Lead-Lag: wn=%.2f zeta=%.3f', wn_ll, zeta_ll));
xlabel('Time (s)'); ylabel('Angle (normalised)');

info_orig = stepinfo(G_id);
info_ll   = stepinfo(CL_ll_norm);
fprintf('\n%-22s  %-12s  %-12s\n','Metric','Original','Lead-Lag');
fprintf('%-22s  %-12.3f  %-12.3f\n','Overshoot (%)',    info_orig.Overshoot, info_ll.Overshoot);
fprintf('%-22s  %-12.4f  %-12.4f\n','Settling time (s)',info_orig.SettlingTime, info_ll.SettlingTime);
fprintf('%-22s  %-12.4f  %-12.4f\n','Rise time (s)',    info_orig.RiseTime, info_ll.RiseTime);
% Add this after your existing step response figure
figure('Name','Step Response Extended');
step(G_id,   0:0.001:30); hold on;
step(CL_ll_norm,  0:0.001:30);
legend('Original','Lead-Lag');
grid on;
title('Step Response Extended to 30s — Shows Full Settling');
xlabel('Time (s)'); ylabel('Angle (normalised)');
% Impulse response
figure('Name','Impulse Response');
impulse(G_id,  t); hold on;
impulse(CL_ll_norm, t);
legend('Original (Lab14)','Lead-Lag');
grid on; title('Impulse Response: Original vs Lead-Lag');
xlabel('Time (s)');

% Bode
figure('Name','Bode');
subplot(1,2,1); margin(G_id);           grid on; title('Original G\_id');
subplot(1,2,2); margin(C_leadlag*G_id); grid on; title('Lead-Lag OL');

% Pole-zero
figure('Name','Pole-Zero Map');
subplot(1,2,1); pzmap(G_id);  grid on; title('Original');
subplot(1,2,2); pzmap(CL_ll_norm); grid on; title('Lead-Lag');

%% Discretize
Ts = 0.01;
Cd = c2d(C_leadlag, Ts, 'tustin');
[nd,dd] = tfdata(Cd,'v');

fprintf('\n=== Discrete Lead-Lag (Tustin Ts=0.01s) ===\n');
fprintf('b0=%.6f  b1=%.6f  b2=%.6f\n', nd(1), nd(2), nd(3));
fprintf('a1=%.6f  a2=%.6f\n\n', dd(2), dd(3));

fprintf('=== Arduino Code ===\n');
fprintf('float b0=%.6f, b1=%.6f, b2=%.6f;\n', nd(1), nd(2), nd(3));
fprintf('float a1=%.6f, a2=%.6f;\n', dd(2), dd(3));
fprintf('static float e1=0, e2=0, u1=0, u2=0;\n\n');
fprintf('// In loop (every 10ms):\n');
fprintf('float e0 = SETPOINT - angle;\n');
fprintf('float u  = b0*e0 + b1*e1 + b2*e2 - a1*u1 - a2*u2;\n');
fprintf('e2=e1; e1=e0; u2=u1; u1=u;\n');
fprintf('// then apply u to motors\n');

fprintf('\n=== LAB 15 COMPLETE ===\n');
