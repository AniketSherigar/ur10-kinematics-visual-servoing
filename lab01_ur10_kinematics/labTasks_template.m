RobotName = "universalUR10";

%% Initialization
if (~exist('myRobot'))
    clear all
    close all
    clc

    load % load parameters from preparation tasks (T06, J, etc.)
    RobotName = "universalUR10";
    myRobot = loadrobot(RobotName);
    config = randomConfiguration(myRobot);
    myRobot.DataFormat = 'column';
    myRobot.Gravity = [0 0 -9.81];
    gripper = rigidBody("gripper");
    collGripper = collisionBox(0.02, 0.02, 0.10);
    collGripper.Pose = trvec2tform([0 0 -0.100/2]);
    addCollision(gripper, collGripper);
    addVisual(gripper, "Mesh", 'spitze.stl', trvec2tform([0 0 -0.100]));
    jntGripper = rigidBodyJoint("gripper_joint", "fixed");
    setFixedTransform(jntGripper, [EulerZYX(pi,0,0), [0; 0; 0.1]; 0, 0, 0, 1])
    gripper.Joint = jntGripper;
    addBody(myRobot, gripper, "tool0")
    setFixedTransform(myRobot.Bodies{1}.Joint, [EulerZYX(pi,0,0), [0; 0; 0]; 0, 0, 0, 1])
end

try close 1; end
figure(1); set(1, 'WindowStyle', 'docked'); pause(1);

syms q1 q2 q3 q4 q5 q6 real
qSym = [q1; q2; q3; q4; q5; q6];

%% Joint Configurations (defined globally for all tasks)
qA = deg2rad([180, -45,  45,  -20,  90, 30])';
qB = deg2rad([130, -30, -60,   30, -90,  0])';
qC = deg2rad([220, -120, 90,    0,  90,  0])';
qD = deg2rad([100, -120, 90,    0,  90,  0])';
qE = deg2rad([100,  -20, -90, -70,  90,  0])';

task = 2;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if (task == 1)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Task 6.1.2 — PTP Joint Motion
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    lab_PTP(myRobot, qA, qB, T06, 'r', 100)
    lab_PTP(myRobot, qB, qC, T06, 'g', 100)
    lab_PTP(myRobot, qC, qD, T06, 'b', 100)
    lab_PTP(myRobot, qD, qE, T06, 'c', 100)
    lab_PTP(myRobot, qE, qA, T06, 'm', 100)

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Task 6.1.3 — Forward Kinematics Evaluation
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    disp('FK positions (x,y,z) in meters:')
    disp('qA:'); disp(eval(subs(T06(1:3,4), qSym, qA))*1000)
    disp('qB:'); disp(eval(subs(T06(1:3,4), qSym, qB))*1000)
    disp('qC:'); disp(eval(subs(T06(1:3,4), qSym, qC))*1000)
    disp('qD:'); disp(eval(subs(T06(1:3,4), qSym, qD))*1000)
    disp('qE:'); disp(eval(subs(T06(1:3,4), qSym, qE))*1000)

    return;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
elseif (task == 2)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Task 6.2.2 — Linear Cartesian Motion
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    % Compute starting Cartesian position from qA
    pA = eval(subs(T06(1:3,4), qSym, qA));

    % --- Waypoints ---
    pU = [0.4; -0.6; 0.2];
    pV = [0.4;  0.7; 0.7];
    pW = [0.8; -0.15; 0.7];

    % --- Run linear segments with N = 50 ---
    [qU, qVec_U, ~] = lab_LIN(myRobot, qA, pU, 50, T06, J, 'g');
    disp('qU (deg):'); disp(rad2deg(qU)')

    [qV, qVec_V, ~] = lab_LIN(myRobot, qU, pV, 50, T06, J, 'r');
    disp('qV (deg):'); disp(rad2deg(qV)')

    [qW, qVec_W, ~] = lab_LIN(myRobot, qV, pW, 50, T06, J, 'b');
    disp('qW (deg):'); disp(rad2deg(qW)')

    [qX, qVec_A, ~] = lab_LIN(myRobot, qW, pA, 50, T06, J, 'm');
    disp('qX returned (deg):'); disp(rad2deg(qX)')
    disp('qA original  (deg):'); disp(rad2deg(qA)')

    % --- Plot Determinant of Jacobian along full path ---
    figure(2); set(2, 'WindowStyle', 'docked');
    hold on; grid on;
    offset = 0;
    offset = plotDetJ(qVec_U, J, 2, 'g', offset);
    offset = plotDetJ(qVec_V, J, 2, 'r', offset);
    offset = plotDetJ(qVec_W, J, 2, 'b', offset);
             plotDetJ(qVec_A, J, 2, 'm', offset);
    xlabel('Step'); ylabel('det(J_0)');
    title('Determinant of Jacobian along LIN path');
    legend('qA to pU','pU to pV','pV to pW','pW to pA');

    % --- Plot joint angles along full path ---
    qVec_all = [qVec_U, qVec_V, qVec_W, qVec_A];
    plotJoints(qVec_all, 3);

    % --- Plot joint velocities along full path ---
    plotJointVel(qVec_all, 4);

    % --- Optional: compare N values for path accuracy ---
    figure(5); set(5, 'WindowStyle', 'docked');
    hold on; grid on;
    lab_LIN(myRobot, qA, pU, 10,  T06, J, 'r');  % N=10  coarse
    lab_LIN(myRobot, qA, pU, 50,  T06, J, 'g');  % N=50  medium
    lab_LIN(myRobot, qA, pU, 100, T06, J, 'b');  % N=100 fine
    legend('N=10','N=50','N=100');
    title('Effect of step number N on path accuracy');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
elseif (task == 3)
    % reserved for future tasks
end

return

%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% lab_LIN: Linear Cartesian motion via Jacobian inverse kinematics
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [qAct, qVec, pVec] = lab_LIN(robot, qStart, pB, N, T06, J, lineColor)
    syms q1 q2 q3 q4 q5 q6 real
    qSym = [q1; q2; q3; q4; q5; q6];
    pA   = eval(subs(T06(1:3,4), qSym, qStart));
    qAct = qStart;
    pAct = pA;
    pVec(1:3, 1:N) = 0;
    qVec(1:6, 1:N) = 0;
    for i = 1:N
        pPath  = pA + (pB - pA) / (N-1) * (i-1);
        deltaX = [pPath - pAct; 0; 0; 0];
        Jval   = eval(subs(J, qSym, qAct));
        deltaQ = inv(Jval) * deltaX;
        qAct   = qAct + deltaQ;
        pAct   = eval(subs(T06(1:3,4), qSym, qAct));
        pVec(1:3, i) = pAct;
        qVec(1:6, i) = qAct;
        hold off;
        show(robot, qAct, 'Collisions', 'off', 'Frames', 'off', ...
             'FastUpdate', true, 'PreservePlot', false);
        hold on;
        try delete(hplot); end
        hplot = plot3(pVec(1,1:i), pVec(2,1:i), pVec(3,1:i), lineColor, 'LineWidth', 3);
        view(75, 8);
        axis([-1  1.35  -0.75  0.75  0  1.55]);
        pause(0.001)
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% lab_PTP: Joint-space PTP motion with DH + Toolbox comparison
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [qB, qVec] = lab_PTP(robot, qA, qB, T06, lineColor, N)
    if (nargin < 6); N = 100; end
    syms q1 q2 q3 q4 q5 q6 real
    qSym = [q1; q2; q3; q4; q5; q6];
    pVec(1:3,1:N)    = 0;
    pSimVec(1:3,1:N) = 0;
    qVec(1:6,1:N)    = 0;
    for i = 1:N
        q    = qA + (qB - qA) / (N-1) * (i-1);
        p06  = eval(subs(T06(1:3,4), qSym, q));
        pVec(1:3, i) = p06;
        qVec(1:6, i) = q;
        hold off;
        show(robot, q, 'Collisions', 'off', 'Frames', 'off', ...
             'FastUpdate', true, 'PreservePlot', false);
        simT06 = getTransform(robot, q, 'gripper', 'world');
        pSimVec(1:3, i) = simT06(1:3,4);
        hold on;
        try delete(hplot1); delete(hplot2); end
        hplot1 = plot3(pVec(1,1:i),    pVec(2,1:i),    pVec(3,1:i),    lineColor, 'LineWidth', 1);
        hplot2 = plot3(pSimVec(1,1:i), pSimVec(2,1:i), pSimVec(3,1:i), lineColor, 'LineWidth', 3, 'LineStyle', '--');
        view(75, 8);
        axis([-1  1.35  -0.75  0.75  0  1.55]);
        pause(0.001)
    end
    legend([hplot1 hplot2], 'Forward Kinematics (DH)', 'Matlab Toolbox Simulation', 'autoUpdate', 'off');
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% plotJoints: Plot all 6 joint angles over path steps
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [] = plotJoints(qVec, n)
    figure(n); set(n, 'WindowStyle', 'docked');
    hold off
    plot(rad2deg(qVec(1,:)), 'r'); hold on
    plot(rad2deg(qVec(2,:)), 'g');
    plot(rad2deg(qVec(3,:)), 'b');
    plot(rad2deg(qVec(4,:)), 'c');
    plot(rad2deg(qVec(5,:)), 'm');
    plot(rad2deg(qVec(6,:)), 'k');
    xlabel('Step'); ylabel('Joint Angle [°]');
    title('Joint Angles along LIN Path');
    legend('q1','q2','q3','q4','q5','q6');
    grid on;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% plotJointVel: Plot joint velocities (finite differences)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [] = plotJointVel(qVec, n)
    figure(n); set(n, 'WindowStyle', 'docked');
    hold off
    plot(rad2deg(diff(qVec(1,:))), 'r'); hold on
    plot(rad2deg(diff(qVec(2,:))), 'g');
    plot(rad2deg(diff(qVec(3,:))), 'b');
    plot(rad2deg(diff(qVec(4,:))), 'c');
    plot(rad2deg(diff(qVec(5,:))), 'm');
    plot(rad2deg(diff(qVec(6,:))), 'k');
    xlabel('Step'); ylabel('Joint Velocity [°/step]');
    title('Joint Velocities along LIN Path');
    legend('q1','q2','q3','q4','q5','q6');
    grid on;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% plotDetJ: Plot determinant of Jacobian along joint trajectory
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [offset] = plotDetJ(qVec, J, n, color, offset)
    syms q1 q2 q3 q4 q5 q6 real
    qSym = [q1; q2; q3; q4; q5; q6];
    d(1:length(qVec)) = 0;
    for i = 1:length(qVec)
        d(i) = det(eval(subs(J, qSym, qVec(:,i))));
    end
    figure(n); set(n, 'WindowStyle', 'docked');
    plot((1:i) + offset, d, color);
    offset = i - 1;
end