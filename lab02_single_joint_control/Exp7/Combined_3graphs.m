%% --------------------------------------------------------------
%  Plot Control Error for Experiments 4, 5, and 6
%  e(t) = q_d - q   (here q_d is the deviation signal from each experiment)
% --------------------------------------------------------------

clear; clc;

%% --- Load Experiment 7 ---
run('plot_54.m');     % loads q_d
e4 = q_d;             
clear q_d;

%% --- Load Experiment 8 ---
run('plot_70.m');     % loads q_d
e5 = q_d;
clear q_d;

%% --- Load Experiment 9 ---
run('plot_75.m');     % loads q_d
e6 = q_d;
clear q_d;

%% --- Time vectors (1 ms sampling) ---
Ts = 0.001;
t4 = (0:length(e4)-1) * Ts;
t5 = (0:length(e5)-1) * Ts;
t6 = (0:length(e6)-1) * Ts;

%% --- Plot all three experiments ---
figure;
plot(t4, e4, 'LineWidth', 1.4); hold on;
plot(t5, e5, 'LineWidth', 1.4);
plot(t6, e6, 'LineWidth', 1.4);

grid on;
xlabel('t / sec');
ylabel('Control error e / rad');
title('Control Error: Experiments 7, 8, and 9');
legend('Experiment 7','Experiment 8','Experiment 9');
