function [J] = compute_jacobian(th1, th2, th3, th4, th5, th6)
% COMPUTE_JACOBIAN Computes 6×6 Jacobian matrix for Niryo robot
%
% The Jacobian relates joint velocities to end-effector velocities:
%   [v; w] = J * [theta1_dot; ...; theta6_dot]
% where v is linear velocity and w is angular velocity
%
% Inputs:
%   th1-th6 - Current joint angles (radians)
%
% Outputs:
%   J - 6×6 Jacobian matrix
%       Top 3 rows: linear velocity mapping
%       Bottom 3 rows: angular velocity mapping
%
% Note: Also checks for singularities (det(J) = 0)

syms theta1 theta2 theta3 theta4 theta5 theta6

% Niryo robot link lengths (mm)
L1 = 183;
L2 = 210;
L3 = 30;
L4 = 221.5;
L5 = 23.7;
L6 = 5.5;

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

variables = {theta1, theta2, theta3, theta4, theta5, theta6};
values = {th1, th2, th3, th4, th5, th6};

% Compute forward kinematics
[T] = forward_kinematics(DH);

% Substitute current joint angles
T01 = subs(T(:,:,1), variables, values);
T02 = subs(T01 * T(:,:,2), variables, values);
T03 = subs(T02 * T(:,:,3), variables, values);
T04 = subs(T03 * T(:,:,4) * T(:,:,5), variables, values);
T05 = subs(T04 * T(:,:,6), variables, values);
T06 = subs(T05 * T(:,:,7), variables, values);
T0E = subs(T(:,:,end), variables, values);

% Extract end-effector position
O_E = T0E(1:3, 4);

% Build Jacobian using geometric method
% For each joint: J_i = [z_{i-1} × (O_E - O_{i-1}); z_{i-1}]
% where z_{i-1} is the joint axis and O_{i-1} is the joint origin

z0 = [0; 0; 1];  % Base frame z-axis
O0 = [0; 0; 0];  % Base frame origin

J = [[cross(z0, O_E); z0], ...
     [cross(T01(1:3,3), (O_E - T01(1:3,4))); T01(1:3,3)], ...
     [cross(T02(1:3,3), (O_E - T02(1:3,4))); T02(1:3,3)], ...
     [cross(T03(1:3,3), (O_E - T03(1:3,4))); T03(1:3,3)], ...
     [cross(T04(1:3,3), (O_E - T04(1:3,4))); T04(1:3,3)], ...
     [cross(T05(1:3,3), (O_E - T05(1:3,4))); T05(1:3,3)]];

% Check for singularities
if det(J) == 0
    disp('Warning: Jacobian is singular at this configuration');
else
    disp('Jacobian is non-singular');
end

end
