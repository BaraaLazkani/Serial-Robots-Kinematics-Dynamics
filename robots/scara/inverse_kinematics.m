function [solutions] = inverse_kinematics(T, l1, l2, l3, le)
% INVERSE_KINEMATICS Analytical inverse kinematics for SCARA robot (RRPR)
%
% SCARA (Selective Compliance Assembly Robot Arm) configuration:
%   - 2 Revolute joints (horizontal plane motion)
%   - 1 Prismatic joint (vertical motion)
%   - 1 Revolute joint (end-effector rotation)
%
% Inputs:
%   T  - 4×4 desired end-effector transformation matrix
%   l1 - Length of first link
%   l2 - Length of second link
%   l3 - Fixed vertical offset
%   le - End-effector length
%
% Outputs:
%   solutions - 2×4 matrix [theta1, theta2, theta4, d3]
%               Two solutions due to elbow up/down configurations

% Extract desired position
x = T(1, 4);
y = T(2, 4);
z = T(3, 4);

% Extract orientation (Roll-Pitch-Yaw)
[~, ~, roll, pitch, yaw, ~, ~, ~] = extract_orientation(T);

% Solve for prismatic joint d3 (vertical position)
d3 = l1 - le - z;

% Solve for theta2 (elbow) using cosine law - 2 solutions
cos_theta2 = (x^2 + y^2 - l2^2 - l3^2) / (2 * l2 * l3);
theta21 = acos(cos_theta2);   % Elbow down
theta22 = -acos(cos_theta2);  % Elbow up

% Solve for theta1 (shoulder) for each theta2 solution
% Solution 1: elbow down
S1 = inv([l2 + l3*cos(theta21), -l3*sin(theta21);
          l3*sin(theta21), l2 + l3*cos(theta21)]) * [x; y];
theta11 = atan2(S1(2,1), S1(1,1));

% Solution 2: elbow up
S2 = inv([l2 + l3*cos(theta22), -l3*sin(theta22);
          l3*sin(theta22), l2 + l3*cos(theta22)]) * [x; y];
theta12 = atan2(S2(2,1), S2(1,1));

% Solve for theta4 (end-effector orientation)
% theta4 = pitch - theta1 - theta2
theta41 = pitch - theta11 - theta21;
theta42 = pitch - theta12 - theta22;

% Compile solutions
solutions = [theta11, theta21, theta41, d3;
             theta12, theta22, theta42, d3];

solutions = double(solutions);

end
