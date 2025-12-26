function [joint_velocities] = inverse_velocity_paul(desired_velocity, th1, th2, th3, th4, th5, th6)
% INVERSE_VELOCITY_PAUL Computes joint velocities using Paul's decoupling method
%
% This method decouples the manipulator at the wrist point, solving arm and wrist
% velocities independently using 3×3 Jacobian matrices instead of a full 6×6 matrix.
%
% Inputs:
%   desired_velocity - 6×1 desired end-effector velocity [vx; vy; vz; wx; wy; wz]
%   th1-th6         - Current joint angles (radians)
%
% Outputs:
%   joint_velocities - 6×1 joint velocity vector [theta1_dot; ...; theta6_dot]
%
% Note: This implementation is specific to Niryo robot configuration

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

% Compute transformations to each joint
T01 = T(:,:,1);
T01 = subs(T01, variables, values);

T02 = T01 * T(:,:,2);
T02 = subs(T02, variables, values);

T03 = T02 * T(:,:,3);
T03 = subs(T03, variables, values);

T04 = T03 * T(:,:,4) * T(:,:,5);
T04 = subs(T04, variables, values);

T05 = T04 * T(:,:,6);
T05 = subs(T05, variables, values);

T06 = T05 * T(:,:,7);
T06 = subs(T06, variables, values);

T0E = T06 * T(:,:,8) * T(:,:,9) * T(:,:,10);
T0E = subs(T0E, variables, values);

% Extract positions
OE = T0E(1:3, 4);  % End-effector position
Ow = T04(1:3, 4);  % Wrist center position (joint 4)

% Decouple wrist velocity from arm velocity
Ww = desired_velocity(4:6, 1);  % Angular velocity
Vw = desired_velocity(1:3, 1) - cross(Ww, OE - Ow);  % Linear velocity at wrist

% Build Jacobian for wrist point
J_wrist = [[cross([0;0;1], Ow); 0; 0; 1], ...
           [cross(T01(1:3,3), (Ow - T01(1:3,4))); T01(1:3,3)], ...
           [cross(T02(1:3,3), (Ow - T02(1:3,4))); T02(1:3,3)], ...
           [cross(T03(1:3,3), (Ow - T03(1:3,4))); T03(1:3,3)], ...
           [cross(T04(1:3,3), (Ow - T04(1:3,4))); T04(1:3,3)], ...
           [cross(T05(1:3,3), (Ow - T05(1:3,4))); T05(1:3,3)]];

% Solve for arm joint velocities (joints 1-3)
theta_dot_123 = inv(J_wrist(1:3, 1:3)) * Vw;

% Solve for wrist joint velocities (joints 4-6)
theta_dot_456 = inv(J_wrist(4:6, 4:6)) * (Ww - J_wrist(4:6, 1:3) * theta_dot_123);

% Combine results
joint_velocities = [theta_dot_123; theta_dot_456];

end
