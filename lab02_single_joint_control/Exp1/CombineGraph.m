clear; clc;

%% --- Load Experiment 1 ---
run('plot_4.m');              % or your actual file
vars1 = whos;
name1 = vars1(1).name;        % first variable in workspace
e_exp1 = eval(name1);
clearvars -except e_exp1;

%% --- Load Experiment 2 ---
run('plot_12.m');             % or your actual file
vars2 = whos;
name2 = vars2(1).name;
e_exp2 = eval(name2);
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
ylabel('Control error e / rad');
title('Control Error: Experiment 1 vs Experiment 2');
legend('Experiment 1','Experiment 2');
