%% ---------------------------------------------------------
%  Experiment 1 – Combined Acceleration + Control Value Plot
%  Option 3: Run the original files to load acc_ref and U_s
% ----------------------------------------------------------

clear; clc;

%% --- Load the data by running your original scripts ---
run plot_11.m      % this creates acc_ref
run plot_13.m      % this creates U_s

%% --- Time axes (1 ms cycle time from GUI) ---
Ts = 0.001;   % 1 ms sampling time

t_acc = (0:length(acc_ref)-1) * Ts;
t_us  = (0:length(U_s)-1) * Ts;

%% --- Create combined figure ---
figure('Name','Acceleration + Control Value','NumberTitle','off');

% --- Subplot 1: Acceleration ---
subplot(2,1,1)
plot(t_acc, acc_ref, 'LineWidth', 1.2)
grid on
xlabel('t / sec')
ylabel('a / rad/s^2')
title('Position Control: Reference Acceleration')

% --- Subplot 2: Control Value ---
subplot(2,1,2)
plot(t_us, U_s, 'LineWidth', 1.2)
grid on
xlabel('t / sec')
ylabel('U_s / V')
title('Position Control: Control Value')

%% --- Link x-axes for synchronized zooming ---
linkaxes(findall(gcf,'Type','axes'),'x');
