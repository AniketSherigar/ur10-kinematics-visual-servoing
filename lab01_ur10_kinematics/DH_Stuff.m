%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.1
%%%%%%%%%%%%%%%p%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Denavit-Hartenberg Table
theta1 = q1;     d1 = 0.128;         a1 = 0;        alpha1 = -pi/2;  
theta2 = q2;     d2 = 0.0;           a2 = 0.6127;   alpha2 = 0.0;   
theta3 = q3;     d3 = 0.0;           a3 = 0.5716;   alpha3 = 0.0;   
theta4 = q4;     d4 = 0.1639;        a4 = 0.0;      alpha4 = -pi/2;  
theta5 = q5;     d5 = 0.1157;        a5 = 0.0;      alpha5 = pi/2; 
theta6 = q6;     d6 = 0.0922+0.1;    a6 = 0.0;      alpha6 = 0.0;   


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Task 5.1.2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Transformation Matrices from Frame i-1 to i
T01 = prep_calcDH(theta1,  d1, a1, alpha1);
T12 = prep_calcDH(theta2,  d2, a2, alpha2);
T23 = prep_calcDH(theta3,  d3, a3, alpha3);
T34 = prep_calcDH(theta4,  d4, a4, alpha4);
T45 = prep_calcDH(theta5,  d5, a5, alpha5);
T56 = prep_calcDH(theta6,  d6, a6, alpha6);



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% calc DH Matrix
% Values in radians!
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function[T] = prep_calcDH(theta, d, a, alpha)
    T(1,1) = cos(theta);
    T(1,2) = -sin(theta)*cos(alpha);
    T(1,3) = sin(theta)*sin(alpha);
    T(1,4) = a*cos(theta);
    T(2,1) = sin(theta);
    T(2,2) = cos(theta)*cos(alpha);
    T(2,3) = -cos(theta)*sin(alpha);
    T(2,4) = a*sin(theta);
    T(3,1) = 0;
    T(3,2) = sin(alpha);
    T(3,3) = cos(alpha);
    T(3,4) = d;
    T(4,4) = 1;
%     T = simplify(T);
end

