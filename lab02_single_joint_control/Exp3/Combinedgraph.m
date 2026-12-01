%% Combined Position Control Results
clear; clc; close all;

%% Load Data
run('plot_11.m');   % Position -> pos
run('plot_12.m');   % Velocity -> vel
run('plot_13.m');   % Acceleration -> acc_ref
run('plot_14.m');   % Control Deviation -> q_d
run('plot_15.m');   % Control Value -> U_s

%% Determine common length
N = min([length(pos), length(vel), length(acc_ref), ...
         length(q_d), length(U_s)]);

%% Time vector
Ts = 0.01;      % Adjust according to your experiment
t = (0:N-1)*Ts;

%% Figure
figure('Color','w','Position',[100 50 1200 900]);

tiledlayout(5,1,'TileSpacing','compact','Padding','compact');

%% Position
nexttile
plot(t,pos(1:N),'LineWidth',1.8);
grid on
ylabel('Position (rad)')
title('Position Control Performance')
set(gca,'FontSize',11)

%% Velocity
nexttile
plot(t,vel(1:N),'LineWidth',1.8);
grid on
ylabel('Velocity (rad/s)')
set(gca,'FontSize',11)

%% Acceleration
nexttile
plot(t,acc_ref(1:N),'LineWidth',1.8);
grid on
ylabel('Acceleration (rad/s^2)')
set(gca,'FontSize',11)

%% Control Deviation
nexttile
plot(t,q_d(1:N),'LineWidth',1.8);
grid on
ylabel('Error q_d')
set(gca,'FontSize',11)

%% Control Value
nexttile
plot(t,U_s(1:N),'LineWidth',1.8);
grid on
ylabel('Control u_s')
xlabel('Time (s)')
set(gca,'FontSize',11)

%% Link x-axes
linkaxes(findall(gcf,'Type','axes'),'x');

%% Export Quality
set(gcf,'Renderer','painters');