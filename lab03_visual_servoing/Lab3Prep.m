%% =======================================================================
% Preparation Tasks 4.1 & 4.2
% ========================================================================

clear;
clc;
close all;

%warning('off','symbolic:sym:eval:EvalWarning');

%% =======================================================================
% Symbolic Joint Variables
% ========================================================================

syms q1 q2 q3 q4 q5 q6 real

%% =======================================================================
% Task 4.1(a) - Denavit-Hartenberg Parameters
%
% Standard DH Convention
%
% -------------------------------------------------------------
% | Joint |   theta   |   d (mm) |   a (mm) | alpha (deg) |
% -------------------------------------------------------------
% |   1   |    q1     |     0    |     0    |    -90      |
% |   2   |    q2     |     0    |    237   |      0      |
% |   3   |    q3     |     0    |     0    |     90      |
% |   4   |    q4     |    297   |     0    |     90      |
% |   5   |    q5     |     0    |     0    |    -90      |
% |   6   |    q6     |    186   |     0    |      0      |
% -------------------------------------------------------------
%
% Note:
% d6 = 126 mm (robot flange) + 60 mm (tool length)
%     = 186 mm
% ========================================================================

DH = [
    q1     0     0      -pi/2;
    q2     0     237     0;
    q3     0     0       pi/2;
    q4     297   0       pi/2;
    q5     0     0      -pi/2;
    q6     186   0       0
];

%% =======================================================================
% Task 4.1(b) - Forward Kinematics
% ========================================================================

T01 = calcDH(DH(1,1),DH(1,2),DH(1,3),DH(1,4));
T12 = calcDH(DH(2,1),DH(2,2),DH(2,3),DH(2,4));
T23 = calcDH(DH(3,1),DH(3,2),DH(3,3),DH(3,4));
T34 = calcDH(DH(4,1),DH(4,2),DH(4,3),DH(4,4));
T45 = calcDH(DH(5,1),DH(5,2),DH(5,3),DH(5,4));
T56 = calcDH(DH(6,1),DH(6,2),DH(6,3),DH(6,4));

T06 = simplify(T01*T12*T23*T34*T45*T56);

disp('==============================================================')
disp('Homogeneous Transformation Matrix T06')
disp('==============================================================')
disp(T06)

%% =======================================================================
% Task 4.1(c,d) - Test Cases
% ========================================================================

testcases = [
     8.88   -127.32   171.91   167.63   46.09     8.65;
   -45.73   -107.44   161.60   -89.57   90.59   -54.16;
    50.06   -104.34   159.33    87.09   94.15    54.89;
    37.53   -104.47   183.48    50.94   91.77   125.39;
   -33.41   -107.24   185.63   -51.75   88.23  -127.44;
];

for k = 1:size(testcases,1)

    q = deg2rad(testcases(k,:));

    T = double(subs(T06,...
        [q1 q2 q3 q4 q5 q6],...
        q));
    % Position vector
    P = T(1:3, 4);

    % Euler angles
    [A, B, C] = inverseEulerZYX(T(1:3, 1:3));

    fprintf('\n===================== Test Case %d =====================\n',k);

    fprintf('Position (mm)\n');
    fprintf('Px = %8.3f\n',P(1));
    fprintf('Py = %8.3f\n',P(2));
    fprintf('Pz = %8.3f\n',P(3));

    fprintf('\nEuler Angles (deg)\n');
    fprintf('A = %8.3f\n',rad2deg(A));
    fprintf('B = %8.3f\n',rad2deg(B));
    fprintf('C = %8.3f\n',rad2deg(C));

end



%% =======================================================================
% Task 4.2(d) - Image Jacobian
% ========================================================================

syms cx cy cz real

Jv = imageJacobian(cx,cy,cz);

disp(' ')
disp('==============================================================')
disp('Image Jacobian')
disp('==============================================================')
disp(simplify(Jv))

%% =======================================================================
% FUNCTIONS
% ========================================================================

function T = calcDH(theta,d,a,alpha)

T = [ cos(theta)  -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)   a*cos(theta);
      sin(theta)   cos(theta)*cos(alpha)  -cos(theta)*sin(alpha)   a*sin(theta);
      0            sin(alpha)              cos(alpha)               d;
      0            0                       0                        1];

end

function [A,B,C] = inverseEulerZYX(R)

B = atan2(-R(3,1),sqrt(R(3,2)^2 + R(3,3)^2));
A = atan2(R(2,1),R(1,1));
C = atan2(R(3,2),R(3,3));

end

function Jv = imageJacobian(cx,cy,cz)

l = 6;

sx = l*cx/cz;
sy = l*cy/cz;

Jv = [diff(sx,cx), diff(sx,cy);
      diff(sy,cx), diff(sy,cy)];

end