clear; clc;

%% --- Load Experiment 2 ---
run('plot_12_1.m');              % loads q_d
e_exp1 = q_d;
clearvars -except e_exp1;

%% --- Load Experiment 3 ---
run('plot_14.m');                % loads q_d
e_exp2 = q_d;
clearvars -except e_exp1 e_exp2;

%% --- Time axes ---
Ts = 0.001;
t1 = (0:length(e_exp1)-1) * Ts;
t2 = (0:length(e_exp2)-1) * Ts;

%% --- Plotting ---
figure;
plot(t1, e_exp1, 'LineWidth', 1.4); hold on;
plot(t2, e_exp2, 'LineWidth', 1.4);

grid on;
xlabel('t / sec');
ylabel('Control deviation e / rad');
title('Control Deviation: Experiment 2 vs Experiment 3');
legend('Experiment 2','Experiment 3');

