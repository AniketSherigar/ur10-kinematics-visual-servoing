% Control Deviation – Experiment 1 vs Experiment 2
% ------------------------------------------------

clear; clc;

%% Load Experiment 1 control deviation
run('plot_4.m');          % loads q_d
e_exp1 = q_d;             
clear q_d;

%% Load Experiment 2 control deviation
run('plot_12.m');         % loads q_d
e_exp2 = q_d;             
clear q_d;

%% Time vectors (cycle time = 1 ms)
Ts = 0.001;
t1 = (0:length(e_exp1)-1) * Ts;
t2 = (0:length(e_exp2)-1) * Ts;

%% Plot both curves
figure('Name','Control Deviation – Exp 1 vs Exp 2','NumberTitle','off');
plot(t1, e_exp1, 'LineWidth', 1.5); hold on;
plot(t2, e_exp2, 'LineWidth', 1.5);

grid on;
xlabel('t / sec');
ylabel('Control deviation e / rad');
title('Control Deviation: Experiment 1 vs Experiment 2');
legend('Experiment 1','Experiment 2');
