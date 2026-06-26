clear; clc; close all;

% 1. Load Telemetry Matrix Buffer File
exp_data = load('data.txt');          
fs = 100;                             
t_exp = (0:length(exp_data)-1) * (1/fs); 

% 2. Standard Experimental Architecture Conditions
Kp = 15.0; Ki = 0.01; Kd = 10.0; g  = 9.81;                            

% 3. Applied Physical Variable Parameters 
m  = 1.0;                             % Direct Measured Mass [kg]
h  = 0.5;                             % Distance from axis to CoM [m]
J  = m * h^2;                         % Inertia Approximation [kg*m^2]

% 4. Open-Loop Continuous State Architecture Form
s = tf('s');
num_plant = 1 / J;
den_plant = [1 0 -(m * g * h) / J];
P = tf(num_plant, den_plant);

% 5. Ideal Controller Feedback Matrix Blocks
C = Kp + Kd * s + Ki / s;

% 6. Interconnect Loop Model Configuration
sys_cl = feedback(P, C);

% 7. Run Damped Time Domain Simulation Trace
[y_sim, t_sim] = impulse(sys_cl, t_exp(end));
push_scale_factor = 3.5;              
y_sim = y_sim * push_scale_factor;

% 8. Plot Tracking Response Profiles
figure;
plot(t_exp, exp_data, 'b-', 'LineWidth', 1.5); hold on;
plot(t_sim, y_sim, 'r--', 'LineWidth', 1.5);
grid on;
legend('Experimental Telemetry (data.txt)', 'Simulated Model');
xlabel('Time (s)'); ylabel('Angle \theta (deg)');
title('System Model Overlays — Validation Run');