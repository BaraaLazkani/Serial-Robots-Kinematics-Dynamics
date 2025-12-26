function [T] = forward_kinematics(th1, d2, d3, th4, th5, th6)
% FORWARD_KINEMATICS Forward kinematics for RPPRRR robot configuration
%
% RPPRRR Configuration:
%   - 1 Revolute joint (base rotation)
%   - 2 Prismatic joints (linear motion)
%   - 3 Revolute joints (wrist orientation)
%
% Inputs:
%   th1 - Joint 1 angle (radians)
%   d2  - Joint 2 prismatic displacement
%   d3  - Joint 3 prismatic displacement
%   th4 - Joint 4 angle (radians)
%   th5 - Joint 5 angle (radians)
%   th6 - Joint 6 angle (radians)
%
% Outputs:
%   T - 4×4 homogeneous transformation matrix (base to end-effector)
%
% Robot Geometry:
%   L1 = 100 (base height)
%   L6 = 250 (end-effector length)

syms theta1 dis2 dis3 theta4 theta5 theta6

% Robot link lengths
L1 = 100;
L6 = 250;

% DH parameters: [a, alpha, d, theta]
DH = [0,  0,     L1,   theta1;   % Joint 1: Revolute
      0, -pi/2, dis2,  0;        % Joint 2: Prismatic
      0,  0,    dis3,  0;        % Joint 3: Prismatic
      0,  pi/2, 0,     theta4;   % Joint 4: Revolute
      0, -pi/2, 0,     theta5;   % Joint 5: Revolute
      0,  0,    0,     theta6;   % Joint 6: Revolute
      0,  0,    L6,    0];       % End-effector offset

% Compute forward kinematics using core function
addpath('../../core/kinematics');
[T_array] = forward_kinematics(DH);
T = T_array(:,:,end);

% Substitute actual values
variables = {theta1, dis2, dis3, theta4, theta5, theta6};
values = {th1, d2, d3, th4, th5, th6};
T = double(subs(T, variables, values));

end
