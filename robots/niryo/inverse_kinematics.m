function [solutions] = inverse_kinematics(x_e, y_e, z_e, psi, theta, phi)
% INVERSE_KINEMATICS Analytical inverse kinematics for Niryo 6-DOF robot arm
%
% Solves the inverse kinematics problem using wrist decoupling and analytical methods.
% Returns up to 8 possible joint configurations due to multiple joint solutions.
%
% Inputs:
%   x_e, y_e, z_e - Desired end-effector position (mm)
%   psi, theta, phi - Desired orientation as Euler angles Z-X-Z (radians)
%
% Outputs:
%   solutions - 8×7 matrix where each row is [theta1, theta2, theta3, theta4, theta5, theta6, valid]
%               valid = 1 if within joint limits, 0 otherwise
%
% Method:
%   1. Compute wrist center position from desired end-effector pose
%   2. Solve for first 3 joints (arm positioning)
%   3. Solve for last 3 joints (wrist orientation)
%   4. Validate against joint limits

syms theta1 theta2 theta3 theta4 theta5 theta6

% Niryo robot link lengths (mm)
L1 = 183;
L2 = 210;
L3 = 30;
L4 = 221.5;
L5 = 23.7;
L6 = 5.5;

% Build desired end-effector transformation matrix
T0E = zeros(4, 4);
T0E(1:3, 1:3) = euler_to_rotation(psi, theta, phi);
T0E(4, 4) = 1;
T0E(1, 4) = x_e;
T0E(2, 4) = y_e;
T0E(3, 4) = z_e;

% DH parameters for Niryo robot
DH = [0 pi/2 L1 theta1;
      L2 0 0 theta2+pi/2;
      L3 pi/2 0 theta3;
      0 0 L4 0;
      0 -pi/2 0 theta4;
      0 pi/2 0 theta5;
      0 0 0 theta6;
      0 pi/2 23.7 pi/2;
      0 0 -5.5 pi/2;
      50 0 0 0];

[T] = forward_kinematics(DH);
n = size(T, 3);

% Compute transformation from wrist to end-effector
T_w3_E = T(:,:,n-3) * T(:,:,n-2) * T(:,:,n-1);
T0_w3 = double(T0E * inv(T_w3_E));

% Solve for theta1 (base rotation) - 2 solutions
th11 = atan2(-T0_w3(2,4), T0_w3(1,4));
th12 = atan2(T0_w3(2,4), -T0_w3(1,4));

% Solve for theta3 (elbow) using geometric approach - 4 solutions
a = double(cos(th11) * T0_w3(1,4) + sin(th11) * T0_w3(2,4));
b = double(T0_w3(3,4) - L1);

% Cosine law discriminant
discriminant = sqrt((2*L3*L2)^2 + (2*L4*L2)^2 - (a^2 + b^2 - L4^2 - L3^2 - L2^2)^2);

th31 = atan2(a^2 + b^2 - L4^2 - L3^2 - L2^2, +discriminant) - atan2((2*L3*L2), (2*L4*L2));
th32 = atan2(a^2 + b^2 - L4^2 - L3^2 - L2^2, -discriminant) - atan2((2*L3*L2), (2*L4*L2));

% Recompute for second theta1 solution
a2 = cos(th12) * T0_w3(1,4) + sin(th12) * T0_w3(2,4);
b2 = T0_w3(3,4) - L1;

th33 = atan2(a2^2 + b2^2 - L4^2 - L3^2 - L2^2, +discriminant) - atan2((2*L3*L2), (2*L4*L2));
th34 = atan2(a2^2 + b2^2 - L4^2 - L3^2 - L2^2, -discriminant) - atan2((2*L3*L2), (2*L4*L2));

% Solve for theta2 (shoulder) for each theta1-theta3 combination
B1 = [L4*cos(th31)-L3*sin(th31), -L3*cos(th31)-L4*sin(th31)-L2;
      (L2 + L3*cos(th31) + L4*sin(th31)), (L4*cos(th31)-L3*sin(th31))];
C1 = inv(B1) * [a; b];
th21 = atan2(C1(2,1), C1(1,1));

B2 = [L4*cos(th32)-L3*sin(th32), -L3*cos(th32)-L4*sin(th32)-L2;
      (L2 + L3*cos(th32) + L4*sin(th32)), (L4*cos(th32)-L3*sin(th32))];
C2 = inv(B2) * [a; b];
th22 = atan2(C2(2,1), C2(1,1));

B3 = [L4*cos(th33)-L3*sin(th33), -L3*cos(th33)-L4*sin(th33)-L2;
      (L2 + L3*cos(th33) + L4*sin(th33)), (L4*cos(th33)-L3*sin(th33))];
C3 = inv(B3) * [a2; b2];
th23 = atan2(C3(2,1), C3(1,1));

B4 = [L4*cos(th34)-L3*sin(th34), -L3*cos(th34)-L4*sin(th34)-L2;
      (L2 + L3*cos(th34) + L4*sin(th34)), (L4*cos(th34)-L3*sin(th34))];
C4 = inv(B4) * [a2; b2];
th24 = atan2(C4(2,1), C4(1,1));

% Compute transformation to wrist point
T0_w0 = simplify(T(:,:,1) * T(:,:,2) * T(:,:,3) * T(:,:,4));
variables = {theta1, theta2, theta3};

% Solve for wrist orientation angles (theta4, theta5, theta6) - 2 solutions each
% Solution set 1
values = {th11, th21, th31};
T0_w0_n = double(subs(T0_w0, variables, values));
T_w0_w3 = double(inv(T0_w0_n) * T0_w3);

th51 = acos(T_w0_w3(3,3));
th52 = -acos(T_w0_w3(3,3));
th41 = atan2(T_w0_w3(2,3)/sin(th51), T_w0_w3(1,3)/sin(th51));
th42 = atan2(T_w0_w3(2,3)/sin(th52), T_w0_w3(1,3)/sin(th52));
th61 = atan2(T_w0_w3(3,2)/sin(th51), -T_w0_w3(3,1)/sin(th51));
th62 = atan2(T_w0_w3(3,2)/sin(th52), -T_w0_w3(3,1)/sin(th52));

% Solution set 2
values = {th11, th22, th32};
T0_w0_n = subs(T0_w0, variables, values);
T_w0_w3 = inv(T0_w0_n) * T0_w3;

th53 = acos(T_w0_w3(3,3));
th54 = -acos(T_w0_w3(3,3));
th43 = atan2(T_w0_w3(2,3)/sin(th53), T_w0_w3(1,3)/sin(th53));
th44 = atan2(T_w0_w3(2,3)/sin(th54), T_w0_w3(1,3)/sin(th54));
th63 = atan2(T_w0_w3(3,2)/sin(th53), -T_w0_w3(3,1)/sin(th53));
th64 = atan2(T_w0_w3(3,2)/sin(th54), -T_w0_w3(3,1)/sin(th54));

% Solution set 3
values = {th12, th23, th33};
T0_w0_n = subs(T0_w0, variables, values);
T_w0_w3 = inv(T0_w0_n) * T0_w3;

th55 = acos(T_w0_w3(3,3));
th56 = -acos(T_w0_w3(3,3));
th45 = atan2(T_w0_w3(2,3)/sin(th55), T_w0_w3(1,3)/sin(th55));
th46 = atan2(T_w0_w3(2,3)/sin(th56), T_w0_w3(1,3)/sin(th56));
th65 = atan2(T_w0_w3(3,2)/sin(th55), -T_w0_w3(3,1)/sin(th55));
th66 = atan2(T_w0_w3(3,2)/sin(th56), -T_w0_w3(3,1)/sin(th56));

% Solution set 4
values = {th12, th24, th34};
T0_w0_n = subs(T0_w0, variables, values);
T_w0_w3 = inv(T0_w0_n) * T0_w3;

th57 = acos(T_w0_w3(3,3));
th58 = -acos(T_w0_w3(3,3));
th47 = atan2(T_w0_w3(2,3)/sin(th57), T_w0_w3(1,3)/sin(th57));
th48 = atan2(T_w0_w3(2,3)/sin(th58), T_w0_w3(1,3)/sin(th58));
th67 = atan2(T_w0_w3(3,2)/sin(th57), -T_w0_w3(3,1)/sin(th57));
th68 = atan2(T_w0_w3(3,2)/sin(th58), -T_w0_w3(3,1)/sin(th58));

% Compile all 8 solutions
solutions = [th11 th21 th31 th41 th51 th61 0;
             th11 th21 th31 th42 th52 th62 0;
             th11 th22 th32 th43 th53 th63 0;
             th11 th22 th32 th44 th54 th64 0;
             th12 th23 th33 th45 th55 th65 0;
             th12 th23 th33 th46 th56 th66 0;
             th12 th24 th34 th47 th57 th67 0;
             th12 th24 th34 th48 th58 th68 0];

solutions = double(solutions);

% Check joint limits and mark valid solutions
[solutions] = check_joint_limits(solutions);

end
