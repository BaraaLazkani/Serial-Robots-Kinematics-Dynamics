% FORWARD_KINEMATICS_EXAMPLE Example script for Mitsubishi robot forward kinematics
%
% This script demonstrates how to:
%   1. Define DH parameters for a 6-DOF Mitsubishi robot
%   2. Compute forward kinematics symbolically
%   3. Extract position and orientation from transformation matrix
%
% The script outputs the end-effector pose in both Euler and RPY angles.

clc
clear

syms theta1 theta2 theta3 theta4 theta5 theta6 d3

% Mitsubishi robot DH parameters
% Format: [a, alpha, d, theta]
DH = [0, -pi/2, 300, theta1;
      -250, 0, 0, theta2 + pi/2;
      -90, pi/2, 0, theta3 - pi/2;
      0, 0, 160, 0;
      0, -pi/2, 0, theta4;
      0, pi/2, d3, theta5;
      0, 0, 0, theta6;
      0, 0, 179, 0];

% Compute forward kinematics
[T] = forward_kinematics(DH);
T0E = T(:,:,end);

% Display symbolic end-effector transformation
disp('End-effector transformation matrix (symbolic):');
disp(T0E);

% Extract position
XE = T0E(1, 4);
YE = T0E(2, 4);
ZE = T0E(3, 4);

% Extract orientation
[Euler, RPY, R, P, Y, phi, theta, psi] = extract_orientation(T0E);

disp('Position:');
fprintf('X = %s\n', char(XE));
fprintf('Y = %s\n', char(YE));
fprintf('Z = %s\n', char(ZE));

disp('Orientation (Euler angles Z-X-Z):');
fprintf('Euler valid: %s\n', Euler);
fprintf('phi = %s\n', char(phi));
fprintf('theta = %s\n', char(theta));
fprintf('psi = %s\n', char(psi));

disp('Orientation (Roll-Pitch-Yaw):');
fprintf('RPY valid: %s\n', RPY);
fprintf('Roll = %s\n', char(R));
fprintf('Pitch = %s\n', char(P));
fprintf('Yaw = %s\n', char(Y));

% Example with specific joint angles (commented out - uncomment to use)
% th1 = pi/4;
% th2 = pi/3;
% th3 = pi/3;
% th4 = pi/6;
% th5 = pi/6;
% th6 = pi/6;
% variables = {theta1, theta2, theta3, theta4, theta5, theta6};
% values = {th1, th2, th3, th4, th5, th6};
% T0E_numeric = double(subs(T0E, variables, values));
% disp('Numeric end-effector pose:');
% disp(T0E_numeric);
