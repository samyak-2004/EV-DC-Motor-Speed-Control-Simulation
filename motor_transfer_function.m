%% Motor System Analysis — Transfer Function & Step Response
% =========================================================
% This script uses Control System Toolbox to analyze the
% DC motor mathematically — relevant to control systems theory
% =========================================================

clc; clear; close all;

%% Motor Parameters (same as main simulation)
R  = 0.5;
L  = 0.01;
Kb = 0.05;
Kt = 0.05;
J  = 0.02;
B  = 0.001;

%% Build Transfer Function: Omega(s) / Va(s)
% Derived from motor equations:
%   Electrical: (Ls + R)*Ia = Va - Kb*Omega
%   Mechanical: (Js + B)*Omega = Kt*Ia
%
%   => G(s) = Kt / [(Ls+R)(Js+B) + Kt*Kb]

num = Kt;
den = [L*J,  (L*B + R*J),  (R*B + Kt*Kb)];

G = tf(num, den);

fprintf('=== DC Motor Transfer Function G(s) = Omega/Va ===\n');
G

%% Open-loop Step Response (No controller)
figure('Name','Motor Analysis','NumberTitle','off','Position',[100 100 900 600]);

subplot(2,2,1);
step(G, 5);
title('Open-Loop Step Response (No Control)');
grid on;

%% PID Controller
Kp = 10; Ki = 5; Kd = 0.5;
C = pid(Kp, Ki, Kd);

%% Closed-loop System
T = feedback(C*G, 1);

subplot(2,2,2);
step(T, 5);
title('Closed-Loop Step Response (With PID)');
grid on;

%% Bode Plot (Frequency domain — useful for stability analysis)
subplot(2,2,3);
bode(G);
title('Open-Loop Bode Plot');
grid on;

%% Pole-Zero Map
subplot(2,2,4);
pzmap(T);
title('Pole-Zero Map (Closed Loop)');
grid on;

sgtitle('DC Motor — Control System Analysis', 'FontSize', 12, 'FontWeight', 'bold');

%% Print key performance metrics
info = stepinfo(T);
fprintf('\n=== Closed-Loop Performance Metrics ===\n');
fprintf('Rise Time    : %.3f s\n', info.RiseTime);
fprintf('Settling Time: %.3f s\n', info.SettlingTime);
fprintf('Overshoot    : %.2f %%\n', info.Overshoot);
fprintf('Peak Value   : %.4f\n', info.Peak);
fprintf('========================================\n');
