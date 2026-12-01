clc
clear all
close all
syms q1 q2 q3 q4 q5 q6 real
syms qd1 qd2 qd3 qd4 qd5 qd6 real

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Denavit-Hartenberg Parameters


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Transformation Matrices from Frame i-1 to i
T01 = [-1 0 0 0;
        0 0 -1 0;
        0 -1 0 0.128;
        0  0 0 1];

T12 = [cos(q2) sin(q2) 0 0.6127*cos(q2);
       -sin(q2) cos(q2) 0 0.6127*sin(q2)
       0 0 1 0;
       0 0 0 1];

T23 = [cos(q3) -sin(q3) 0 0.5716*cos(q3);
       sin(q3)  cos(q3) 0 0.5716*sin(q3);
         0         0    0       1;
         0         0    0       1];

T34 = [1 0 0 0;
       0 0 1 0;
       0 -1 0 0.1639;
       0  0 0 1];

T45 = [0 0 1 0;
      1 0 0 0;
      0 1 0 0.1157;
      0 0 0 1];

T56 = [1 0 0 0;
       0 1 0 0;
       0 0 1 0;
       0 0 0 1]; 

%Take base rotation of real robot into account:
T01 = [-1 0 0 0; 0 -1 0 0; 0 0 1 0; 0 0 0 1] * T01;

T = T01*T12*T23*T34*T45*T56

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.3
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Rotation Matrices and their inverses
A10 = (T01(1:3,1:3))';
A21 = (T12(1:3,1:3))';
A32 = (T23(1:3,1:3))';
A43 = (T34(1:3,1:3))';
A54 = (T45(1:3,1:3))';
A65 = (T56(1:3,1:3))';

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.4
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
T06 = lab_roundMatrix(T01 * T12 * T23 * T34 * T45 * T56, 3);
A06 = T06(1:3,1:3);
A60 = A06';


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.5
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% p-Vectors point from Coordinate system i-1 to i
p1 = [0; -0.128; 0];
p2 = [0.6127; 0; 0];
p3 = [0.5716; 0; 0];
p4 = [-0.1639; 0; 0];
p5 = [0; 0.1157; 0];
p6 = [0; 0; 0.1922];


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.6 - Test
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
eval(subs(T06, [q1 q2 q3 q4 q5 q6], deg2rad([10 20 30 40 50 60])))


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.2.1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%    
% Angular velocities
w1 = A10*[0; 0; qd1];
w2 = A21*(w1 + [0; 0; qd2]);
w3 = A32*(w2 + [0; 0; qd3]);
w4 = A43*(w3 + [0; 0; qd4]);
w5 = A54*(w4 + [0; 0; qd5]);
w6 = A65*(w5 + [0; 0; qd6]);
    
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.2.2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Linear velocities
v1 = cross(w1,p1);
v2 = A21*v1 + cross(w2,p2);
v3 = A32*v2 + cross(w3,p3);
v4 = A43*v3 + cross(w4,p4);
v5 = A54*v4 + cross(w5,p5);
v6 = A65*v5 + cross(w6,p6);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.2.3
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Velocities with respect to base frame given in base-coordinates
v6_0 = lab_roundMatrix(A06 * v6,3);
w6_0 = lab_roundMatrix(A06 * w6,3);
xd = [v6_0; w6_0];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.3
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
J = lab_JacobianFromVelocity(xd)

save   %saves workspace to "matlab.mat". 

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Takes the velocity vector as an input and extracts 
% the Jacobian matrix out of it
% xd = J*qd
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function[J] = lab_JacobianFromVelocity(xd)
    syms qd1 qd2 qd3 qd4 qd5 qd6 real
    qd = [qd1; qd2; qd3; qd4; qd5; qd6];
    Jcol1 = simplify(subs(xd, qd, [1 0 0 0 0 0]'));
    Jcol2 = simplify(subs(xd, qd, [0 1 0 0 0 0]'));
    Jcol3 = simplify(subs(xd, qd, [0 0 1 0 0 0]'));
    Jcol4 = simplify(subs(xd, qd, [0 0 0 1 0 0]'));
    Jcol5 = simplify(subs(xd, qd, [0 0 0 0 1 0]'));
    Jcol6 = simplify(subs(xd, qd, [0 0 0 0 0 1]'));
    J = [Jcol1 Jcol2 Jcol3 Jcol4 Jcol5 Jcol6];
    J = vpa(lab_roundMatrix(J,4),4);
end


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Round a symbolic matrix to desired decimals, 
% to eliminate numerical effects
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function[T] = lab_roundMatrix(T, decimals)
    if (nargin < 2)
        decimals = 6;
    end

    for i = 1:numel(T)
        [c,t] = coeffs(T(i));
        if (numel(c) == 0) 
            continue;
        end
        c = round(eval(c), decimals);
        T(i) = simplify(c*t');
    end
end