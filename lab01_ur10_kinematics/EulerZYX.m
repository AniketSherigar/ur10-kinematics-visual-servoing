%This function calculates the Euler ZYX Matrix
%The matrix is composed of:
% - rotation around Z-Axis by angle A           (A01)
% - rotation around (rotated) Y-Axis by angle B (A12)
% - rotation around (rotated) X-Axis by angle C (A23)
%The resulting matrix is A = A01*A12*A23
%All angles are in radians
function [A03] = EulerZYX(A,B,C)

%Rotation around z Axis
A01 = [cos(A) -sin(A) 0;
       sin(A) cos(A)  0;
       0      0       1];
   
%Rotation around new y Axis
A12 = [cos(B)   0  sin(B);
       0        1  0     ;
       -sin(B)  0  cos(B)];
   
   
%Rotation around new x Axis
A23 = [1 0      0;
       0 cos(C) -sin(C);
       0 sin(C) cos(C)];
   
%Composed rotation A03 = A01*A12*A23
A03 = roundMatrix(A01) * roundMatrix(A12) * roundMatrix(A23);

end